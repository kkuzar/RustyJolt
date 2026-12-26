// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysShapes.cpp`.

use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_physics::scale_helpers::scale_convex_radius;
use rustyjolt_physics::{Face, *};
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::sync::Arc;

/// `PointsShape` of the oracle.
pub(super) struct PointsShape {
    pub(super) base: ConvexShape,
    pub(super) points: Vec<Vec3>,
    pub(super) convex_radius: f32,
}

/// The support function with the radius.
impl CustomSupport for PointsShape {
    fn get_support(&self, _: ESupportMode, scale: Vec3, direction: Vec3) -> Vec3 {
        let mut buffer = SupportBuffer::default();
        let support = self.get_support_function(ESupportMode::Default, &mut buffer, scale).unwrap();
        AddConvexRadius { object: support, radius: support.get_convex_radius() }.get_support(direction)
    }

    fn get_convex_radius(&self, _: ESupportMode, _: Vec3) -> f32 {
        0.0
    }
}

impl CustomShape for PointsShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::UserConvex1
    }

    fn base(&self) -> &ShapeBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base.base
    }

    fn get_local_bounds(&self) -> AABox {
        let mut bounds = AABox::default();
        self.points.iter().for_each(|&p| bounds.encapsulate(p));
        bounds.expand_by(Vec3::replicate(self.convex_radius));
        bounds
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        Some(if mode == ESupportMode::IncludeConvexRadius {
            ConvexSupport::Custom { shape: self, mode, scale }
        } else {
            ConvexSupport::Points {
                points: buffer.fill(self.points.iter().map(|&p| scale * p)),
                convex_radius: scale_convex_radius(self.convex_radius, scale),
            }
        })
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        ConvexShape::cast_ray(self, ray, id, hit)
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        ConvexShape::cast_ray_all(this, ray, settings, id, collector, filter);
    }

    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        ConvexShape::collide_point(this, point, id, collector, filter);
    }

    fn get_submerged_volume(&self, center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume {
        ConvexShape::get_submerged_volume(&self.get_local_bounds(), center_of_mass_transform, scale, surface)
    }

    fn get_triangles_start<'a>(
        &'a self,
        _: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        ConvexShape::get_triangles_start(self, position_com, rotation, scale)
    }

    fn get_material(&self, _: SubShapeID) -> PhysicsMaterialRef {
        self.base.get_material().clone()
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        self.convex_radius
    }

    fn get_volume(&self) -> f32 {
        0.0
    }

    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_stats(&self) -> Stats {
        Stats::default()
    }

    fn get_surface_normal(&self, _: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        local_surface_position
    }

    fn collide_soft_body_vertices(&self, _: Mat44, _: Vec3, _: &mut [CollideSoftBodyVertex], _: i32) {}
}

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Vec4::new(x, y, z, w).into()
}

fn mat44(i: &mut In) -> Mat44 {
    let [x, y, z, w] = from_fn(|_| {
        let [x, y, z, w] = i.f32s();
        Vec4::new(x, y, z, w)
    });
    Mat44::new(x, y, z, w)
}

/// A value of `sRecord`.
fn recorded<'a, T>(i: &mut In<'a>, read: fn(&mut In<'a>) -> T) -> T {
    i.u32();
    read(i)
}

fn put(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

fn put_box(o: &mut Out, b: AABox) {
    put(o, b.min);
    put(o, b.max);
}

fn put_face(o: &mut Out, face: &Face) {
    o.u32(face.len() as u32);
    face.iter().for_each(|&v| put(o, v));
}

/// `ShapeAndScale` of the oracle.
fn shape_and_scale(i: &mut In) -> (Shape, Vec3) {
    i.u32();
    let (kind, density) = (i.u32(), i.f32());
    let shape = if kind == 0 {
        let mut sphere = SphereShape::new(i.f32(), None).unwrap();
        sphere.base.density = density;
        sphere.into()
    } else if kind == 1 {
        let radius = i.f32();
        let mut cube = BoxShape::new(vec3(i), radius, None).unwrap();
        cube.base.density = density;
        cube.into()
    } else {
        let convex_radius = i.f32();
        let points = (0..i.u32()).map(|_| vec3(i)).collect();
        Shape::custom(Arc::new(PointsShape { base: ConvexShape::default(), points, convex_radius })).unwrap()
    };
    (shape, vec3(i))
}

fn id(i: &mut In) -> SubShapeIDCreator {
    SubShapeIDCreator::default().push_id(i.u32(), 4)
}

fn back_face_mode(ignore: bool) -> EBackFaceMode {
    if ignore { EBackFaceMode::IgnoreBackFaces } else { EBackFaceMode::CollideWithBackFaces }
}

/// `sSetCollector` of the oracle.
fn set_collector<R, T: CollisionCollectorTraits>(
    i: &mut In,
    collector: &mut dyn CollisionCollector<R, T>,
    early_out: [f32; 4],
) {
    let context = TransformedShape { body_id: BodyID::new(i.u32()), ..Default::default() };
    collector.set_context((i.u32() == 0).then_some(&context));
    if let Some(&fraction) = early_out.get(i.u32() as usize) {
        collector.reset_early_out_fraction(fraction);
    }
}

struct Filter;

impl ShapeFilter for Filter {
    fn should_collide(&self, _: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        id2 != SubShapeIDCreator::default().push_id(0, 4).get_id()
    }
}

const FRACTIONS: [f32; 4] = [0.0, 0.25, 0.5, -0.1];

fn queries(i: &mut In, o: &mut Out) {
    let (shape, scale) = shape_and_scale(i);
    put_box(o, shape.get_local_bounds());
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.f32(shape.get_inner_radius());
    o.f32(shape.get_volume());
    o.u32(shape.get_stats().num_triangles);
    let mass = shape.get_mass_properties();
    o.f32(mass.mass);
    (0..4).map(|c| mass.inertia.get_column4(c)).for_each(|c| o.f32s(&[c[0], c[1], c[2], c[3]]));

    let transform = recorded(i, mat44);
    put_box(o, shape.get_world_space_bounds(transform, scale));
    let mut transform_d = DMat44::from(transform);
    transform_d.set_translation(DVec3::from(transform.get_translation()) * 1.0e5);
    put_box(o, shape.get_world_space_bounds_d(transform_d, scale));

    let any_scale = recorded(i, vec3);
    o.bool(shape.is_valid_scale(scale));
    o.bool(shape.is_valid_scale(any_scale));
    put(o, shape.make_scale_valid(any_scale));

    for _ in 0..4 {
        put(o, shape.get_surface_normal(SubShapeID::default(), recorded(i, vec3)));
    }
    for _ in 0..3 {
        let mut face = Face::default();
        shape.get_supporting_face(SubShapeID::default(), recorded(i, vec3), scale, transform, &mut face);
        put_face(o, &face);
    }
    for mode in [ESupportMode::ExcludeConvexRadius, ESupportMode::IncludeConvexRadius, ESupportMode::Default] {
        let mut buffer = SupportBuffer::default();
        let support = shape.get_support_function(mode, &mut buffer, scale).unwrap();
        o.f32(support.get_convex_radius());
        (0..3).for_each(|_| put(o, support.get_support(recorded(i, vec3))));
    }
}

fn rays(i: &mut In, o: &mut Out) {
    let (shape, _) = shape_and_scale(i);
    for _ in 0..6 {
        i.u32();
        let (origin, end) = (vec3(i), vec3(i));
        let (ray, id) = (RayCast { origin, direction: end - origin }, id(i));
        let mut hit = RayCastResult { fraction: recorded(i, In::f32), ..Default::default() };
        o.bool(shape.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let settings = RayCastSettings {
            back_face_mode_convex: back_face_mode(i.u32() == 0),
            treat_convex_as_solid: i.u32() != 0,
            ..Default::default()
        };
        let mut all = AllHitCollisionCollector::default();
        set_collector(i, &mut all, FRACTIONS);
        shape.cast_ray_all(&ray, &settings, id, &mut all, ShapeFilterArg::new(&Filter));
        o.u32(all.hits.len() as u32);
        for hit in all.hits {
            o.u32(hit.body_id.get_index_and_sequence_number());
            o.f32(hit.fraction);
            o.u32(hit.sub_shape_id2.get_value());
        }

        let mut closest = ClosestHitCollisionCollector::default();
        shape.cast_ray_all(&ray, &settings, id, &mut closest, ShapeFilterArg::default());
        o.bool(closest.had_hit());
        o.f32(closest.hit.unwrap_or_default().fraction);

        let mut points = AllHitCollisionCollector::default();
        set_collector(i, &mut points, FRACTIONS);
        shape.collide_point(end, id, &mut points, ShapeFilterArg::new(&Filter));
        o.u32(points.hits.len() as u32);
        for hit in points.hits {
            o.u32(hit.body_id.get_index_and_sequence_number());
            o.u32(hit.sub_shape_id2.get_value());
        }
    }
}

fn triangles(i: &mut In, o: &mut Out) {
    let (shape, scale) = shape_and_scale(i);
    let (rotation, position) = (quat(i), vec3(i));
    let mut context = shape.get_triangles_start(&AABox::biggest(), position, rotation, scale);
    let mut hash = 0_u32;
    loop {
        let mut vertices = [Float3::new(0.0, 0.0, 0.0); 300];
        let mut materials: [PhysicsMaterialRef; 100] = from_fn(|_| Arc::new(PhysicsMaterialBase) as _);
        let count = context.get_triangles_next(100, &mut vertices, Some(&mut materials));
        assert_eq!(materials.iter().filter(|m| Arc::ptr_eq(m, default_physics_material())).count(), count);
        o.u32(count as u32);
        if count == 0 {
            break;
        }
        vertices[..3].iter().for_each(|&v| put(o, v.into()));
        let floats = vertices[..3 * count].iter().flat_map(|v| [v.x, v.y, v.z]);
        hash = floats.fold(hash, |hash, f| hash.wrapping_mul(31).wrapping_add(f.to_bits()));
    }
    o.u32(hash);
}

fn submerged_volume(i: &mut In, o: &mut Out) {
    let (shape, scale) = shape_and_scale(i);
    for _ in 0..4 {
        let (transform, constant) = (recorded(i, mat44), recorded(i, In::f32));
        let volume = shape.get_submerged_volume(transform, scale, &Plane::new(vec3(i), constant));
        o.f32(volume.total_volume);
        o.f32(volume.submerged_volume);
        put(o, volume.center_of_buoyancy);
    }
}

fn soft_body(i: &mut In, o: &mut Out) {
    let (shape, scale) = shape_and_scale(i);
    let transform = recorded(i, mat44);
    let mut vertices: [_; 8] = from_fn(|v| CollideSoftBodyVertex {
        position: recorded(i, vec3),
        inv_mass: i.u32() as f32,
        largest_penetration: recorded(i, In::f32),
        collision_plane: Plane::new(Vec3::axis_x(), v as f32),
        colliding_shape_index: -1,
    });
    shape.collide_soft_body_vertices(transform, scale, &mut vertices, 7);
    for v in vertices {
        put(o, v.collision_plane.get_normal());
        o.f32(v.collision_plane.get_constant());
        o.f32(v.largest_penetration);
        o.u32(v.colliding_shape_index as u32);
    }
}

fn create(i: &mut In, o: &mut Out) {
    let mut write = |settings: &dyn ShapeSettings| {
        let result = settings.create();
        o.bool(result.is_ok());
        let bytes = match result {
            Ok(shape) => {
                let mut bytes = Vec::new();
                shape.save_binary_state(&mut bytes).unwrap();
                bytes
            }
            Err(e) => e.0.as_bytes().to_vec(),
        };
        o.u32(bytes.len() as u32);
        bytes.iter().for_each(|&b| o.u32(b.into()));
    };
    let mut sphere = SphereShapeSettings::new(recorded(i, In::f32), None);
    sphere.base.base.user_data = i.u32().into();
    sphere.base.density = i.f32();
    write(&sphere);
    let [x, y, z, convex_radius] = from_fn(|_| recorded(i, In::f32));
    let mut cube = BoxShapeSettings::new(Vec3::new(x, y, z), convex_radius, None);
    cube.base.base.user_data = i.u32().into();
    cube.base.density = i.f32();
    write(&cube);
}

#[test]
fn shapes() {
    let g = Golden::load("phys.shape");
    g.check("queries", queries);
    g.check("rays", rays);
    g.check("triangles", triangles);
    g.check("submerged_volume", submerged_volume);
    g.check("soft_body", soft_body);
    g.check("create", create);
}

fn put_hit(o: &mut Out, hit: &CollideShapeResult) {
    put(o, hit.contact_point_on1);
    put(o, hit.contact_point_on2);
    put(o, hit.penetration_axis);
    o.f32(hit.penetration_depth);
    o.u32(hit.sub_shape_id1.get_value());
    o.u32(hit.sub_shape_id2.get_value());
    o.u32(hit.body_id2.get_index_and_sequence_number());
    put_face(o, &hit.shape1_face);
    put_face(o, &hit.shape2_face);
}

fn put_cast_hit(o: &mut Out, hit: &ShapeCastResult) {
    put_hit(o, &hit.base);
    o.f32(hit.fraction);
    o.bool(hit.is_back_face_hit);
}

fn collide_settings(i: &mut In) -> CollideSettingsBase {
    let mut settings = CollideSettingsBase {
        active_edge_mode: [EActiveEdgeMode::CollideOnlyWithActive, EActiveEdgeMode::CollideWithAll][i.u32() as usize],
        collect_faces_mode: [ECollectFacesMode::CollectFaces, ECollectFacesMode::NoFaces][i.u32() as usize],
        active_edge_movement_direction: vec3(i),
        ..Default::default()
    };
    if i.u32() == 0 {
        settings.collision_tolerance = 0.05;
        settings.penetration_tolerance = 1.0e-2;
    }
    settings
}

const NUM_CASES: usize = 4;

#[test]
fn collide_convex() {
    Golden::load("phys.collide_convex").check("all", |i, o| {
        let (mut all, mut closest) =
            (AllHitCollisionCollector::default(), ClosestHitCollisionCollector::<CollideShapeResult, _>::default());
        for _ in 0..NUM_CASES {
            let ((shape1, scale1), (shape2, scale2)) = (shape_and_scale(i), shape_and_scale(i));
            let transform1 = recorded(i, mat44);
            let transform2 = transform1 * recorded(i, mat44);
            let settings = CollideShapeSettings {
                base: collide_settings(i),
                back_face_mode: back_face_mode(i.u32() == 0),
                max_separation_distance: recorded(i, In::f32),
                ..Default::default()
            };
            let (id1, id2) = (id(i), id(i));
            let collide: CollideShape = if i.u32() == 0 {
                CollisionDispatch::reversed_collide_shape
            } else {
                CollisionDispatch::collide_shape_vs_shape
            };
            all.reset();
            set_collector(i, &mut all, [-0.25, 0.0, 0.1, -1.0]);
            for collector in [&mut all as &mut CollideShapeCollector, &mut closest] {
                collide(
                    &shape1,
                    &shape2,
                    scale1,
                    scale2,
                    &transform1,
                    &transform2,
                    id1,
                    id2,
                    &settings,
                    collector,
                    ShapeFilterArg::default(),
                );
            }
            o.u32(all.hits.len() as u32);
            all.hits.iter().for_each(|hit| put_hit(o, hit));
        }
        o.bool(closest.had_hit());
        o.f32(closest.get_early_out_fraction());
        closest.hit.iter().for_each(|hit| put_hit(o, hit));
    });
}

#[test]
fn cast_convex() {
    Golden::load("phys.cast_convex").check("all", |i, o| {
        let (mut all, mut closest) =
            (AllHitCollisionCollector::default(), ClosestHitCollisionCollector::<ShapeCastResult, _>::default());
        for _ in 0..NUM_CASES {
            let ((shape1, scale1), (shape2, scale2)) = (shape_and_scale(i), shape_and_scale(i));
            let (transform2, mut start) = (recorded(i, mat44), recorded(i, mat44));
            let direction = 2.0 * recorded(i, vec3);
            if i.u32() != 0 {
                start.set_translation(start.get_translation() - direction);
            }
            let settings = ShapeCastSettings {
                base: collide_settings(i),
                back_face_mode_triangles: back_face_mode(i.u32() == 0),
                back_face_mode_convex: back_face_mode(i.u32() == 0),
                use_shrunken_shape_and_convex_radius: i.u32() != 0,
                return_deepest_point: i.u32() != 0,
                extra_convex_radius: recorded(i, In::f32),
                ..Default::default()
            };
            let (id1, id2) = (id(i), id(i));
            let local = ShapeCast::new(&shape1, scale1, start, direction);
            let world = ShapeCast::new(&shape1, scale1, transform2 * start, transform2.multiply_3x3(direction));
            let (cast, cast_shape): (_, CastShape) = match i.u32() {
                0 => (world, CollisionDispatch::cast_shape_vs_shape_world_space),
                1 => (local, CollisionDispatch::reversed_cast_shape),
                _ => (local, CollisionDispatch::cast_shape_vs_shape_local_space),
            };
            all.reset();
            set_collector(i, &mut all, FRACTIONS);
            for collector in [&mut all as &mut CastShapeCollector, &mut closest] {
                let filter = ShapeFilterArg::default();
                cast_shape(&cast, &settings, &shape2, scale2, filter, &transform2, id1, id2, collector);
            }
            o.u32(all.hits.len() as u32);
            all.hits.iter().for_each(|hit| put_cast_hit(o, hit));
        }
        o.bool(closest.had_hit());
        o.f32(closest.get_early_out_fraction());
        closest.hit.iter().for_each(|hit| put_cast_hit(o, hit));
    });
}
