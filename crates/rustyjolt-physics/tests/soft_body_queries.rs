// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Queries against soft bodies, for what C++ does not have: they use a snapshot, and no lock is held while code of the
//! user runs. `golden.rs` compares their results with C++.

use rustyjolt_core::{JobSystem, JobSystemSingleThreaded};
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::soft_body::{Face as SoftFace, SoftBodyCreationSettings, SoftBodySharedSettings};
use rustyjolt_physics::*;
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {}
impl ObjectLayerPairFilter for Layers {}

/// Three times the same flat triangle in the XZ plane.
fn creation(position: RVec3) -> SoftBodyCreationSettings {
    let mut settings = SoftBodySharedSettings::default();
    // The last vertex is in no face: it gives the bounds a height
    for (x, y, z) in [(-1.0, 0.0, -1.0), (0.0, 0.0, 2.0), (1.0, 0.0, -1.0), (0.0, 1.0, 0.0)] {
        let position = Float3::new(x, y, z);
        settings.vertices.push(rustyjolt_physics::soft_body::SoftBodySharedSettingsVertex {
            position,
            velocity: Float3::default(),
            inv_mass: 1.0,
        });
    }
    (0..3).for_each(|_| settings.add_face(SoftFace::new(0, 1, 2, 0)));
    settings.optimize().unwrap();
    SoftBodyCreationSettings::new(Arc::new(settings), position, Quat::identity(), ObjectLayer(0))
}

fn body() -> Body {
    Body::new_soft(&creation(RVec3::zero()), &Layers).unwrap()
}

fn move_up(body: &mut Body) {
    let mut body = body.as_mut();
    let mut motion = body.get_soft_body_mut().unwrap();
    motion.get_vertices_mut().iter_mut().for_each(|v| v.position += Vec3::new(0.0, 5.0, 0.0));
}

fn height(body: &Body) -> f32 {
    body.as_ref().get_soft_body().unwrap().get_vertex(0).position.get_y()
}

const DOWN: RayCast = RayCast { origin: Vec3::new(0.0, 1.0, 0.0), direction: Vec3::new(0.0, -2.0, 0.0) };

/// Changes the body in each hit, which would wait forever if the query held a lock.
struct Writer<'a, R> {
    body: &'a mut Body,
    hits: Vec<R>,
}

impl<R: Clone, T: CollisionCollectorTraits> CollisionCollector<R, T> for Writer<'_, R> {
    fn get_early_out_fraction(&self) -> f32 {
        T::INITIAL_EARLY_OUT_FRACTION
    }

    fn reset_early_out_fraction(&mut self, _: f32) {}

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, result: &R) {
        move_up(self.body);
        self.hits.push(result.clone());
    }
}

/// A query gives the faces of its start, also when the collector moves them.
#[test]
fn queries_use_one_snapshot_without_a_lock() {
    let mut body = body();
    let shape = body.as_ref().get_shape().clone();
    let id = SubShapeIDCreator::default();

    let mut rays = Writer { body: &mut body, hits: Vec::<RayCastResult>::new() };
    shape.cast_ray_all(&DOWN, &RayCastSettings::default(), id, &mut rays, ShapeFilterArg::default());
    assert_eq!(rays.hits.iter().map(|hit| hit.fraction).collect::<Vec<_>>(), [0.5; 3]);
    assert_eq!(height(&body), 15.0);

    let sphere = Shape::from(SphereShape::new(0.5, None).unwrap());
    let at = Mat44::translation(Vec3::new(0.0, 15.0, 0.0));
    let (scale, filter) = (Vec3::one(), ShapeFilterArg::default());
    let mut collisions = Writer { body: &mut body, hits: Vec::<CollideShapeResult>::new() };
    let settings = CollideShapeSettings::default();
    CollisionDispatch::collide_shape_vs_shape(
        &sphere,
        &shape,
        scale,
        scale,
        &at,
        &Mat44::identity(),
        id,
        id,
        &settings,
        &mut collisions,
        filter,
    );
    assert_eq!(collisions.hits.len(), 3);
    assert!(collisions.hits.iter().all(|hit| hit.contact_point_on2.get_y() == 15.0));

    let start = Mat44::translation(Vec3::new(0.0, 31.0, 0.0));
    let cast = ShapeCast::new(&sphere, scale, start, Vec3::new(0.0, -2.0, 0.0));
    let mut casts = Writer { body: &mut body, hits: Vec::<ShapeCastResult>::new() };
    CollisionDispatch::cast_shape_vs_shape_local_space(
        &cast,
        &ShapeCastSettings::default(),
        &shape,
        scale,
        filter,
        &Mat44::identity(),
        id,
        id,
        &mut casts,
    );
    assert_eq!(casts.hits.len(), 3);
    assert!(casts.hits.iter().all(|hit| hit.fraction == 0.25));
}

/// The triangles are those of the start, also after the body is changed and destroyed.
#[test]
fn get_triangles_keeps_the_snapshot() {
    let mut body = body();
    let shape = body.as_ref().get_shape().clone();
    let bounds = AABox::new(-Vec3::one(), Vec3::one());
    let mut context = shape.get_triangles_start(&bounds, Vec3::zero(), Quat::identity(), Vec3::one());
    move_up(&mut body);
    drop(body);
    let mut vertices = [Float3::default(); 3 * 32];
    assert_eq!(context.get_triangles_next(32, &mut vertices, None), 3);
    assert_eq!(vertices[0], Float3::new(-1.0, 0.0, -1.0));
    assert_eq!(context.get_triangles_next(32, &mut vertices, None), 0);
}

/// An ID with the number of no face gives the defaults. C++ reads past the faces.
#[test]
fn an_id_of_no_face() {
    let mut settings = creation(RVec3::zero());
    let shared = Arc::make_mut(settings.settings.as_mut().unwrap());
    // Not the default material, so that the material of face 0 differs from it
    shared.materials = vec![Some(Arc::new(PhysicsMaterialSimple::default()) as PhysicsMaterialRef)];
    let body = Body::new_soft(&settings, &Layers).unwrap();
    let shape = body.as_ref().get_shape();
    let Shape::SoftBody(soft) = shape else { panic!("not a soft body") };
    let id = SubShapeIDCreator::default().push_id(3, 2).get_id();
    assert_eq!(soft.get_face_index(id), 3);
    let first = SubShapeIDCreator::default().push_id(0, 2).get_id();
    assert!(!Arc::ptr_eq(&shape.get_material(first), default_physics_material()));
    assert!(Arc::ptr_eq(&shape.get_material(id), default_physics_material()));
    assert_eq!(shape.get_surface_normal(id, Vec3::zero()), Vec3::axis_y());
    let mut face = Face::default();
    shape.get_supporting_face(id, Vec3::axis_y(), Vec3::one(), Mat44::identity(), &mut face);
    assert!(face.is_empty());
}

/// The queries see the back of a face only when the faces of the body are double sided, also when their settings ignore
/// back faces.
#[test]
fn double_sided_faces_have_no_back() {
    let sphere = Shape::from(SphereShape::new(0.5, None).unwrap());
    let cube = Shape::from(BoxShape::new(Vec3::replicate(0.5), 0.05, None).unwrap());
    for (double_sided, num_hits) in [(false, 0), (true, 3)] {
        let mut settings = creation(RVec3::zero());
        settings.faces_double_sided = double_sided;
        let body = Body::new_soft(&settings, &Layers).unwrap();
        let soft = body.as_ref().get_shape();
        // The front is up, so this is behind the faces
        let below = Mat44::translation(Vec3::new(0.0, -0.3, 0.0));
        let (id, one, identity) = (SubShapeIDCreator::default(), Vec3::one(), Mat44::identity());
        for shape in [&sphere, &cube] {
            let mut hits = AllHitCollisionCollector::default();
            let (settings, filter) = (CollideShapeSettings::default(), ShapeFilterArg::default());
            CollisionDispatch::collide_shape_vs_shape(
                shape, soft, one, one, &below, &identity, id, id, &settings, &mut hits, filter,
            );
            assert_eq!(hits.hits.len(), num_hits);

            let start = Mat44::translation(Vec3::new(0.0, -2.0, 0.0));
            let cast = ShapeCast::new(shape, one, start, Vec3::new(0.0, 4.0, 0.0));
            let mut hits = AllHitCollisionCollector::default();
            let settings = ShapeCastSettings::default();
            CollisionDispatch::cast_shape_vs_shape_local_space(
                &cast, &settings, soft, one, filter, &identity, id, id, &mut hits,
            );
            assert_eq!(hits.hits.len(), num_hits);
        }
    }
}

/// The back face test takes the normal as C++ does, `(x2 - x1) x (x3 - x1)`. This ray is in the plane of the face, where
/// the rounding decides: with this order the dot product is 0, so the face is hit, with another first corner it is above 0.
#[test]
fn a_ray_in_the_plane_of_a_face() {
    let corners =
        [Vec3::new(-0.3, 0.59999996, -0.5), Vec3::new(0.8, 0.19999999, 0.100000024), Vec3::new(-0.5, -0.8, 0.19999999)];
    let [x1, x2, x3] = corners;
    let direction = 0.5 * (x2 - x1) + 0.25 * (x3 - x1);
    let ray = RayCast { origin: (x1 + x2 + x3) / 3.0 - 0.5 * direction, direction };
    assert_eq!((x2 - x1).cross(x3 - x1).dot(direction), 0.0);
    assert!((x3 - x2).cross(x1 - x2).dot(direction) > 0.0 && (x1 - x3).cross(x2 - x3).dot(direction) > 0.0);

    let mut settings = SoftBodySharedSettings::default();
    for v in corners {
        settings.vertices.push(rustyjolt_physics::soft_body::SoftBodySharedSettingsVertex {
            position: v.store_float3(),
            velocity: Float3::default(),
            inv_mass: 1.0,
        });
    }
    settings.add_face(SoftFace::new(0, 1, 2, 0));
    settings.optimize().unwrap();
    let mut creation =
        SoftBodyCreationSettings::new(Arc::new(settings), RVec3::zero(), Quat::identity(), ObjectLayer(0));
    // The vertices keep their bits
    creation.make_rotation_identity = false;
    let body = Body::new_soft(&creation, &Layers).unwrap();
    let mut hits = AllHitCollisionCollector::default();
    let (id, filter) = (SubShapeIDCreator::default(), ShapeFilterArg::default());
    body.as_ref().get_shape().cast_ray_all(&ray, &RayCastSettings::default(), id, &mut hits, filter);
    assert_eq!(hits.hits.len(), 1);
}

/// Faces at the same place give one hit to a collector that wants only closer ones, as in C++.
#[test]
fn a_hit_at_the_early_out_fraction_is_not_passed_on() {
    struct Closer(f32, u32);
    impl CollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> for Closer {
        fn get_early_out_fraction(&self) -> f32 {
            self.0
        }
        fn reset_early_out_fraction(&mut self, fraction: f32) {
            self.0 = fraction;
        }
        fn set_context(&mut self, _: Option<&TransformedShape>) {}
        fn get_context(&self) -> Option<&TransformedShape> {
            None
        }
        fn add_hit(&mut self, result: &RayCastResult) {
            self.0 = result.fraction;
            self.1 += 1;
        }
    }
    let body = body();
    let shape = body.as_ref().get_shape();
    let mut collector = Closer(1.0, 0);
    let settings = RayCastSettings::default();
    shape.cast_ray_all(&DOWN, &settings, SubShapeIDCreator::default(), &mut collector, ShapeFilterArg::default());
    assert_eq!(collector.1, 1);
}

/// The bounds are those of the creation until the body is simulated. As C++, a point outside of them is not inside, also
/// when a ray from it has an odd number of hits.
#[test]
fn a_point_outside_of_the_bounds() {
    let body = body();
    let shape = body.as_ref().get_shape();
    let mut hits = AllHitCollisionCollector::default();
    let (id, filter) = (SubShapeIDCreator::default(), ShapeFilterArg::default());
    shape.collide_point(Vec3::new(0.0, -1.0, 0.0), id, &mut hits, filter);
    assert!(hits.hits.is_empty());
    // On the faces, so in the bounds
    shape.collide_point(Vec3::zero(), id, &mut hits, filter);
    assert_eq!(hits.hits.len(), 1);
}

/// Asks for the report of each contact that it gets.
struct Report;

impl ContactListener for Report {
    fn on_contact_added(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        settings.report_contact_solved = true;
    }
}

/// A rigid body with continuous collision detection can hit a soft body now. The response to the hit is not ported yet,
/// but the step must work.
#[test]
fn a_step_with_a_fast_body_that_hits_a_soft_body() {
    for activation in [EActivation::Activate, EActivation::DontActivate] {
        step_with_a_fast_body(activation);
    }
}

fn step_with_a_fast_body(activation: EActivation) {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 4,
        num_body_mutexes: 0,
        max_body_pairs: 4,
        max_contact_constraints: 4,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap();
    system.set_contact_listener(Some(Arc::new(Report)));
    let bodies = system.get_body_interface();
    bodies.create_and_add_soft_body(&creation(RVec3::zero()), activation).unwrap();
    let mut settings = BodyCreationSettings::new(
        SphereShape::new(0.1, None).unwrap(),
        RVec3::new(0.0, 1.0, 0.0),
        Quat::identity(),
        EMotionType::Dynamic,
        ObjectLayer(0),
    );
    settings.motion_quality = EMotionQuality::LinearCast;
    settings.linear_velocity = Vec3::new(0.0, -200.0, 0.0);
    let id = bodies.create_and_add_body(&settings, EActivation::Activate).unwrap();
    let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
    assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    // It stopped at the soft body
    assert!(bodies.get_position(id).get_y() > 0.0, "{:?}", bodies.get_position(id));
    for _ in 0..4 {
        assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    }
}
