// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysRoundShapes.cpp`.

use super::{put, put_result, vec3};
use rustyjolt_geometry::{AABox, Plane, Support};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::cell::RefCell;
use std::sync::{Arc, LazyLock};

static MATERIAL: LazyLock<PhysicsMaterialRef> = LazyLock::new(|| Arc::new(PhysicsMaterialBase));

/// `sRecord` of the oracle with a `Vec3`.
fn recorded(i: &mut In) -> Vec3 {
    i.u32();
    vec3(i)
}

fn transform(i: &mut In) -> Mat44 {
    i.u32();
    let [c1, c2, c3, c4] = from_fn(|_| {
        let [x, y, z, w] = i.f32s();
        Vec4::new(x, y, z, w)
    });
    Mat44::new(c1, c2, c3, c4)
}

fn create_shape(i: &mut In, kind: u32, material: Option<PhysicsMaterialRef>) -> ShapeResult {
    fn finish<T: ShapeSettings>(
        i: &mut In,
        mut settings: T,
        base: fn(&mut T) -> &mut ConvexShapeSettings,
    ) -> ShapeResult {
        base(&mut settings).density = i.f32();
        base(&mut settings).base.user_data = i.u32().into();
        settings.create()
    }
    i.u32();
    let [h, r1, r2, c] = i.f32s();
    match kind {
        0 => finish(i, CapsuleShapeSettings::new(h, r1, material), |s| &mut s.base),
        1 => finish(i, TaperedCapsuleShapeSettings::new(h, r1, r2, material), |s| &mut s.base),
        2 => finish(i, CylinderShapeSettings::new(h, r1, c, material), |s| &mut s.base),
        3 => finish(i, TaperedCylinderShapeSettings::new(h, r1, r2, c, material), |s| &mut s.base),
        4 => finish(i, SphereShapeSettings::new(r1, material), |s| &mut s.base),
        _ => finish(i, BoxShapeSettings::new(Vec3::new(h, r1, r2), c, material), |s| &mut s.base),
    }
}

fn shape(i: &mut In, kind: u32) -> Shape {
    let shape = create_shape(i, kind, Some(MATERIAL.clone())).unwrap();
    assert!(Arc::ptr_eq(&shape.get_material(SubShapeID::default()), &MATERIAL));
    shape
}

fn id(i: &mut In) -> SubShapeIDCreator {
    SubShapeIDCreator::default().push_id(i.u32(), 4)
}

/// Remembers for which shapes it was called.
struct Filter {
    calls: RefCell<Vec<u32>>,
    accept: bool,
}

impl ShapeFilter for Filter {
    fn should_collide(&self, shape2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        self.calls.borrow_mut().extend([shape2.get_sub_type() as u32, id2.get_value()]);
        self.accept
    }
}

/// Calls `f` with a filter and writes for which shapes it was called.
fn filtered(i: &mut In, o: &mut Out, f: impl FnOnce(ShapeFilterArg)) {
    let filter = Filter { calls: RefCell::default(), accept: i.u32() != 0 };
    f(ShapeFilterArg::new(&filter));
    o.u32s(&filter.calls.borrow());
}

fn context() -> TransformedShape {
    TransformedShape { body_id: BodyID::new(7), ..Default::default() }
}

fn save(shape: &Shape) -> Vec<u8> {
    let mut bytes = Vec::new();
    shape.save_with_children(&mut bytes, &mut ShapeToIDMap::new(), &mut MaterialToIDMap::new()).unwrap();
    bytes
}

/// The error, or the bytes of the shape. A restored shape has the same.
fn put_shape(o: &mut Out, result: ShapeResult) {
    o.bool(result.is_ok());
    let mut bytes = result.map_or_else(
        |e| e.0.as_bytes().to_vec(),
        |shape| {
            let bytes = save(&shape);
            let mut data = &bytes[..];
            let mut stream = StreamIn::without_factory(&mut data);
            let restored = Shape::restore_with_children(&mut stream, &mut Vec::new(), &mut Vec::new());
            assert_eq!(save(&restored.unwrap().unwrap()), bytes);
            bytes
        },
    );
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks().0.iter().for_each(|&word| o.u32(u32::from_le_bytes(word)));
}

fn create(i: &mut In, o: &mut Out) {
    (0..4).for_each(|kind| put_shape(o, create_shape(i, kind, None)));
}

fn queries(i: &mut In, o: &mut Out) {
    for kind in 0..4 {
        let shape = shape(i, kind);
        let (local, mass, id) = (shape.get_local_bounds(), shape.get_mass_properties(), SubShapeID::default());
        o.u32(shape.get_sub_type() as u32);
        [shape.get_center_of_mass(), local.min, local.max].into_iter().for_each(|v| put(o, v));
        o.f32s(&[shape.get_inner_radius(), shape.get_volume(), mass.mass]);
        put(o, mass.inertia.get_diagonal3());
        o.u32s(&[shape.get_sub_shape_id_bits_recursive(), shape.get_stats().num_triangles]);
        o.u64(shape.get_user_data());

        let (scale, any_scale, transform) = (recorded(i), vec3(i), transform(i));
        let world = shape.get_world_space_bounds(transform, scale);
        put(o, world.min);
        put(o, world.max);
        o.bool(shape.is_valid_scale(scale));
        o.bool(shape.is_valid_scale(any_scale));
        put(o, shape.make_scale_valid(any_scale));
        o.bool(shape.is_valid_scale(Vec3::axis_y()));

        (0..3).for_each(|_| put(o, shape.get_surface_normal(id, recorded(i))));
        for _ in 0..2 {
            let mut face = Face::default();
            shape.get_supporting_face(id, recorded(i), scale, transform, &mut face);
            o.u32(face.len() as u32);
            face.iter().for_each(|&v| put(o, v));
        }
        for mode in [ESupportMode::ExcludeConvexRadius, ESupportMode::IncludeConvexRadius, ESupportMode::Default] {
            let mut buffer = SupportBuffer::default();
            let support = shape.get_support_function(mode, &mut buffer, scale).unwrap();
            o.f32(support.get_convex_radius());
            (0..2).for_each(|_| put(o, support.get_support(recorded(i))));
        }
    }
}

fn rays(i: &mut In, o: &mut Out) {
    for kind in 0..4 {
        let shape = shape(i, kind);
        for _ in 0..2 {
            let origin = recorded(i);
            let (ray, id) = (RayCast { origin, direction: 2.0 * (recorded(i) - origin) }, id(i));
            let mut hit = RayCastResult { fraction: i.f32(), ..Default::default() };
            o.bool(shape.cast_ray(&ray, id, &mut hit));
            o.f32(hit.fraction);
            o.u32(hit.sub_shape_id2.get_value());

            let settings = RayCastSettings {
                back_face_mode_convex: EBackFaceMode::CollideWithBackFaces,
                treat_convex_as_solid: i.u32() != 0,
                ..Default::default()
            };
            let mut all = AllHitCollisionCollector::default();
            all.set_context(Some(&context()));
            filtered(i, o, |filter| shape.cast_ray_all(&ray, &settings, id, &mut all, filter));
            o.u32(all.hits.len() as u32);
            for hit in all.hits {
                o.u32(hit.body_id.get_index_and_sequence_number());
                o.f32(hit.fraction);
                o.u32(hit.sub_shape_id2.get_value());
            }

            for _ in 0..2 {
                let mut points = AllHitCollisionCollector::default();
                points.set_context(Some(&context()));
                let point = recorded(i);
                filtered(i, o, |filter| shape.collide_point(point, id, &mut points, filter));
                o.u32(points.hits.len() as u32);
                for hit in points.hits {
                    o.u32s(&[hit.body_id.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]);
                }
            }
        }
    }
}

fn volumes(i: &mut In, o: &mut Out) {
    for kind in 0..4 {
        let (shape, scale, transform) = (shape(i, kind), recorded(i), transform(i));
        let mut vertices: [_; 6] = from_fn(|v| CollideSoftBodyVertex {
            position: recorded(i),
            inv_mass: i.u32() as f32,
            largest_penetration: if i.u32() == 0 { 0.0 } else { -10.0 },
            collision_plane: Plane::new(Vec3::axis_x(), v as f32),
            colliding_shape_index: -1,
        });
        shape.collide_soft_body_vertices(transform, scale, &mut vertices, 7);
        for v in vertices {
            put(o, v.collision_plane.get_normal());
            o.f32s(&[v.collision_plane.get_constant(), v.largest_penetration]);
            o.u32(v.colliding_shape_index as u32);
        }

        let surface = Plane::new(vec3(i), i.f32());
        let volume = shape.get_submerged_volume(transform, scale, &surface);
        o.f32s(&[volume.total_volume, volume.submerged_volume]);
        put(o, volume.center_of_buoyancy);
    }
}

fn triangles(i: &mut In, o: &mut Out) {
    for kind in 0..4 {
        let (shape, scale, transform, max) = (shape(i, kind), recorded(i), transform(i), i.u32() as usize);
        let (position, rotation) = (transform.get_translation(), transform.get_quaternion());
        let mut context = shape.get_triangles_start(&AABox::biggest(), position, rotation, scale);
        let mut vertices = [Float3::default(); 3 * 70];
        loop {
            let mut materials: [_; 70] = from_fn(|_| default_physics_material().clone());
            let count = context.get_triangles_next(max, &mut vertices, Some(&mut materials));
            assert_eq!(materials.iter().filter(|m| Arc::ptr_eq(m, &MATERIAL)).count(), count);
            o.u32(count as u32);
            if count == 0 {
                break;
            }
            put(o, vertices[0].into());
            let numbers = vertices[..3 * count].iter().flat_map(|v| [v.x, v.y, v.z]);
            o.u32(numbers.fold(0_u32, |hash, v| hash.wrapping_mul(31).wrapping_add(v.to_bits())));
        }
    }
}

fn edges(i: &mut In, o: &mut Out) {
    if i.u32() == 0 {
        return;
    }
    let kind = i.u32();
    let (shape, id) = (create_shape(i, kind, None).unwrap(), SubShapeID::default());
    put_shape(o, Ok(shape.clone()));
    for _ in 0..2 {
        let scale = vec3(i);
        o.bool(shape.is_valid_scale(scale));
        put(o, shape.make_scale_valid(scale));
        if shape.is_valid_scale(scale) {
            let bounds = shape.get_world_space_bounds(Mat44::identity(), scale);
            put(o, bounds.min);
            put(o, bounds.max);
        }
    }
    for _ in 0..10 {
        let direction = vec3(i);
        let mut face = Face::default();
        shape.get_supporting_face(id, direction, Vec3::one(), Mat44::identity(), &mut face);
        o.u32(face.len() as u32);
        put(o, face.first().copied().unwrap_or(Vec3::zero()));
        for mode in [ESupportMode::ExcludeConvexRadius, ESupportMode::IncludeConvexRadius] {
            let mut buffer = SupportBuffer::default();
            put(o, shape.get_support_function(mode, &mut buffer, Vec3::one()).unwrap().get_support(direction));
        }
    }
    for _ in 0..12 {
        let mut v = CollideSoftBodyVertex { position: vec3(i), inv_mass: 1.0, ..Default::default() };
        v.largest_penetration = -10.0;
        v.collision_plane = Plane::new(Vec3::axis_x(), 0.0);
        let position = v.position;
        let mut vertices = [v];
        shape.collide_soft_body_vertices(Mat44::identity(), Vec3::one(), &mut vertices, 7);
        put(o, vertices[0].collision_plane.get_normal());
        o.f32s(&[vertices[0].collision_plane.get_constant(), vertices[0].largest_penetration]);
        put(o, shape.get_surface_normal(id, position));
    }
    let mut context = shape.get_triangles_start(&AABox::biggest(), Vec3::zero(), Quat::identity(), Vec3::one());
    o.u32(context.get_triangles_next(32, &mut [Float3::default(); 3 * 32], None) as u32);
}

fn pair(i: &mut In) -> [Shape; 2] {
    let (kind1, kind2) = (i.u32(), i.u32());
    [shape(i, kind1), shape(i, kind2)]
}

fn collide(i: &mut In, o: &mut Out) {
    let [shape1, shape2] = pair(i);
    let (scale1, scale2, transform1, transform2) = (recorded(i), recorded(i), transform(i), transform(i));
    let mut settings = CollideShapeSettings::default();
    settings.base.collect_faces_mode = ECollectFacesMode::CollectFaces;
    settings.max_separation_distance = i.f32();
    let (id1, id2) = (id(i), id(i));
    let mut all = AllHitCollisionCollector::default();
    all.set_context(Some(&context()));
    CollisionDispatch::collide_shape_vs_shape(
        &shape1,
        &shape2,
        scale1,
        scale2,
        &transform1,
        &transform2,
        id1,
        id2,
        &settings,
        &mut all,
        ShapeFilterArg::default(),
    );
    o.u32(all.hits.len() as u32);
    all.hits.iter().for_each(|hit| put_result(o, hit));
}

fn cast(i: &mut In, o: &mut Out) {
    let [shape1, shape2] = pair(i);
    let (scale1, scale2, transform2, start) = (recorded(i), recorded(i), transform(i), transform(i));
    let direction = vec3(i) - 1.5 * start.get_translation();
    let mut settings = ShapeCastSettings::default();
    settings.base.collect_faces_mode = ECollectFacesMode::CollectFaces;
    settings.back_face_mode_convex = EBackFaceMode::CollideWithBackFaces;
    settings.use_shrunken_shape_and_convex_radius = i.u32() != 0;
    settings.return_deepest_point = i.u32() != 0;
    let (id1, id2) = (id(i), id(i));
    let mut all = AllHitCollisionCollector::default();
    all.set_context(Some(&context()));
    CollisionDispatch::cast_shape_vs_shape_local_space(
        &ShapeCast::new(&shape1, scale1, start, direction),
        &settings,
        &shape2,
        scale2,
        ShapeFilterArg::default(),
        &transform2,
        id1,
        id2,
        &mut all,
    );
    o.u32(all.hits.len() as u32);
    for hit in &all.hits {
        put_result(o, &hit.base);
        o.f32(hit.fraction);
        o.bool(hit.is_back_face_hit);
    }
}

#[test]
fn round_shapes() {
    let g = Golden::load("phys.round_shapes");
    g.check("create", create);
    g.check("queries", queries);
    g.check("rays", rays);
    g.check("volumes", volumes);
    g.check("triangles", triangles);
    g.check("edges", edges);
    g.check("collide", collide);
    g.check("cast", cast);
}
