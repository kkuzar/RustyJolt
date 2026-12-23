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

/// Three times the same flat triangle in the XZ plane, with its front up.
fn creation(position: RVec3) -> SoftBodyCreationSettings {
    let mut settings = SoftBodySharedSettings::default();
    for (x, z) in [(-1.0, -1.0), (0.0, 2.0), (1.0, -1.0)] {
        let position = Float3::new(x, 0.0, z);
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

/// An ID of no face, for example of a body whose settings changed, gives the defaults. C++ reads past the faces.
#[test]
fn an_id_of_no_face() {
    let body = body();
    let shape = body.as_ref().get_shape();
    let Shape::SoftBody(soft) = shape else { panic!("not a soft body") };
    let id = SubShapeIDCreator::default().push_id(3, 2).get_id();
    assert_eq!(soft.get_face_index(id), 3);
    assert!(Arc::ptr_eq(&shape.get_material(id), default_physics_material()));
    assert_eq!(shape.get_surface_normal(id, Vec3::zero()), Vec3::axis_y());
    let mut face = Face::default();
    shape.get_supporting_face(id, Vec3::axis_y(), Vec3::one(), Mat44::identity(), &mut face);
    assert!(face.is_empty());
}

/// A rigid body with continuous collision detection can hit a soft body now. The response to the hit is not ported yet,
/// but the step must work.
#[test]
fn a_step_with_a_fast_body_that_hits_a_soft_body() {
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
    let bodies = system.get_body_interface();
    bodies.create_and_add_soft_body(&creation(RVec3::zero()), EActivation::Activate).unwrap();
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
