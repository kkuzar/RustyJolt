// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysHull.cpp`.

use super::{put, vec3};
use rustyjolt_geometry::{AABox, Plane, Support};
use rustyjolt_math::*;
use rustyjolt_physics::{Face, *};
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::sync::OnceLock;

/// The point clouds of the samples of Jolt.
fn assets() -> &'static [Vec<Vec3>] {
    static ASSETS: OnceLock<Vec<Vec<Vec3>>> = OnceLock::new();
    ASSETS.get_or_init(|| {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../third_party/JoltPhysics/Assets/convex_hulls.bin");
        let bytes = std::fs::read(path).unwrap();
        let mut words = bytes.as_chunks::<4>().0.iter().map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
        let mut clouds = Vec::new();
        while let Some(length) = words.next() {
            let mut float = || f32::from_bits(words.next().unwrap());
            clouds.push((0..length).map(|_| Vec3::new(float(), float(), float())).collect());
        }
        clouds
    })
}

/// A value of `sRecord`.
fn recorded<'a, T>(i: &mut In<'a>, read: fn(&mut In<'a>) -> T) -> T {
    i.u32();
    read(i)
}

fn points(i: &mut In) -> Vec<Vec3> {
    i.u32();
    let is_asset = i.u32() == 0;
    let number = i.u32();
    if is_asset { assets()[number as usize].clone() } else { (0..number).map(|_| vec3(i)).collect() }
}

fn settings(i: &mut In) -> ConvexHullShapeSettings {
    let mut settings = ConvexHullShapeSettings::new(points(i), recorded(i, In::f32), None);
    settings.max_error_convex_radius = recorded(i, In::f32);
    settings.hull_tolerance = recorded(i, In::f32);
    settings.base.base.user_data = i.u32().into();
    settings.base.density = i.f32();
    settings
}

/// `HullAndScale` of the oracle, after the number of its kind.
fn hull_and_scale(i: &mut In) -> (Shape, Vec3) {
    (settings(i).create().unwrap(), recorded(i, vec3))
}

/// `HullAndScale` of any kind.
fn any_hull(i: &mut In) -> (Shape, Vec3) {
    i.u32();
    hull_and_scale(i)
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Vec4::new(x, y, z, w).into()
}

fn transform(i: &mut In) -> Mat44 {
    Mat44::rotation_translation(quat(i), vec3(i))
}

fn put_box(o: &mut Out, b: AABox) {
    put(o, b.min);
    put(o, b.max);
}

fn put_face(o: &mut Out, face: &Face) {
    o.u32(face.len() as u32);
    face.iter().for_each(|&v| put(o, v));
}

fn hash(bytes: &[u8]) -> u32 {
    bytes.iter().fold(0x811c_9dc5, |hash, &b| (hash ^ u32::from(b)).wrapping_mul(0x0100_0193))
}

fn create(i: &mut In, o: &mut Out) {
    let settings = if i.u32() < 6 {
        settings(i)
    } else {
        let error = i.u32();
        let count = if error == 1 { 2 } else { 5 };
        let points = (0..count).map(|p| if error == 2 { Vec3::new(p as f32, 0.0, 0.0) } else { vec3(i) }).collect();
        let mut settings = ConvexHullShapeSettings::new(points, if error == 0 { -0.1 } else { 0.1 }, None);
        if error == 3 {
            settings.hull_tolerance = 1.0e-6;
        }
        settings
    };
    put_result(o, &settings.create());
}

fn put_bytes(o: &mut Out, shape: &Shape) {
    let mut bytes = Vec::new();
    shape.save_binary_state(&mut bytes).unwrap();
    o.u32s(&[bytes.len() as u32, hash(&bytes)]);
}

/// The bytes of the shape, or the error.
fn put_result(o: &mut Out, result: &ShapeResult) {
    o.bool(result.is_ok());
    match result {
        Ok(shape) => put_bytes(o, shape),
        Err(e) => o.u32(hash(e.0.as_bytes())),
    }
}

/// Support points without the convex radius.
fn put_shrunk(i: &mut In, o: &mut Out, shape: &Shape, scale: Vec3) {
    let mut buffer = SupportBuffer::default();
    let support = shape.get_support_function(ESupportMode::ExcludeConvexRadius, &mut buffer, scale).unwrap();
    o.f32(support.get_convex_radius());
    (0..4).for_each(|_| put(o, support.get_support(vec3(i))));
}

fn limits(i: &mut In, o: &mut Out) {
    i.u32();
    for _ in 0..4 {
        let points = (0..i.u32()).map(|_| vec3(i)).collect();
        let mut settings = ConvexHullShapeSettings::new(points, 0.05, None);
        settings.hull_tolerance = i.f32();
        let result = settings.create();
        put_result(o, &result);
        if let Ok(shape) = result {
            put_shrunk(i, o, &shape, Vec3::one());
        }
    }
}

fn restore(i: &mut In, o: &mut Out) {
    i.u32();
    let length = i.u32() as usize;
    let bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    let shape = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &bytes[..length])).unwrap();
    put_bytes(o, &shape);
    put_shrunk(i, o, &shape, Vec3::one());
    put_shrunk(i, o, &shape, Vec3::new(1.0, -1.5, 0.5));
}

fn queries(i: &mut In, o: &mut Out) {
    let (shape, scale) = any_hull(i);
    let hull = shape.as_convex_hull().unwrap();
    put(o, shape.get_center_of_mass());
    put_box(o, shape.get_local_bounds());
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.f32s(&[shape.get_inner_radius(), shape.get_volume(), hull.get_convex_radius()]);
    o.u32s(&[shape.get_stats().num_triangles, hull.get_num_points() as u32, hull.get_num_faces() as u32]);
    let mass = shape.get_mass_properties();
    o.f32(mass.mass);
    (0..4).map(|c| mass.inertia.get_column4(c)).for_each(|c| o.f32s(&[c[0], c[1], c[2], c[3]]));

    let transform = transform(i);
    put_box(o, shape.get_world_space_bounds(transform, scale));

    let any_scale = recorded(i, vec3);
    o.bool(shape.is_valid_scale(scale));
    o.bool(shape.is_valid_scale(any_scale));
    put(o, shape.make_scale_valid(any_scale));

    for _ in 0..4 {
        put(o, shape.get_surface_normal(SubShapeID::default(), recorded(i, vec3)));
    }
    for _ in 0..3 {
        let mut face = Face::default();
        shape.get_supporting_face(SubShapeID::default(), vec3(i), scale, transform, &mut face);
        put_face(o, &face);
    }
    for mode in [ESupportMode::ExcludeConvexRadius, ESupportMode::IncludeConvexRadius, ESupportMode::Default] {
        let mut buffer = SupportBuffer::default();
        let support = shape.get_support_function(mode, &mut buffer, scale).unwrap();
        o.f32(support.get_convex_radius());
        (0..8).for_each(|_| put(o, support.get_support(vec3(i))));
    }
}

struct Filter;

impl ShapeFilter for Filter {
    fn should_collide(&self, _: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        id2 != SubShapeIDCreator::default().push_id(0, 4).get_id()
    }
}

fn rays(i: &mut In, o: &mut Out, shape: &Shape) {
    for _ in 0..8 {
        let origin = recorded(i, vec3);
        let direction = if i.u32() == 0 { Vec3::zero() } else { recorded(i, vec3) - origin };
        let [before, length] = i.f32s();
        let ray = RayCast { origin: origin - before * direction, direction: length * direction };
        let id = SubShapeIDCreator::default().push_id(i.u32(), 4);
        let mut hit = RayCastResult { fraction: recorded(i, In::f32), ..Default::default() };
        o.bool(shape.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let back_faces = [EBackFaceMode::IgnoreBackFaces, EBackFaceMode::CollideWithBackFaces];
        let settings = RayCastSettings {
            back_face_mode_convex: back_faces[i.u32().min(1) as usize],
            treat_convex_as_solid: i.u32() != 0,
            ..Default::default()
        };
        let mut all = AllHitCollisionCollector::default();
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
        shape.collide_point(origin, id, &mut points, ShapeFilterArg::new(&Filter));
        o.u32(points.hits.len() as u32);
    }
}

fn triangles(i: &mut In, o: &mut Out) {
    let (shape, scale) = any_hull(i);
    let (rotation, position, max_triangles) = (quat(i), vec3(i), i.u32() as usize);
    let mut context = shape.get_triangles_start(&AABox::biggest(), position, rotation, scale);
    let mut hash = 0_u32;
    loop {
        let mut vertices = [Float3::default(); 120];
        let count = context.get_triangles_next(max_triangles, &mut vertices, None);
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
    let (shape, scale) = any_hull(i);
    for _ in 0..6 {
        let (transform, normal) = (transform(i), vec3(i));
        let point = transform * (scale * recorded(i, vec3));
        let volume = shape.get_submerged_volume(transform, scale, &Plane::from_point_and_normal(point, normal));
        o.f32s(&[volume.total_volume, volume.submerged_volume]);
        put(o, volume.center_of_buoyancy);
    }
}

fn soft_body(i: &mut In, o: &mut Out) {
    let (shape, scale) = if i.u32() == 0 { hull_and_scale(i) } else { any_hull(i) };
    let transform = transform(i);
    let mut vertices: [_; 8] = from_fn(|v| CollideSoftBodyVertex {
        position: transform * (scale * recorded(i, vec3)),
        inv_mass: i.u32() as f32,
        largest_penetration: recorded(i, In::f32),
        collision_plane: Plane::new(Vec3::axis_x(), v as f32),
        colliding_shape_index: -1,
    });
    shape.collide_soft_body_vertices(transform, scale, &mut vertices, 7);
    for v in vertices {
        put(o, v.collision_plane.get_normal());
        o.f32s(&[v.collision_plane.get_constant(), v.largest_penetration]);
        o.u32(v.colliding_shape_index as u32);
    }
}

fn put_hit(o: &mut Out, hit: &CollideShapeResult) {
    put(o, hit.contact_point_on1);
    put(o, hit.contact_point_on2);
    put(o, hit.penetration_axis);
    o.f32(hit.penetration_depth);
    put_face(o, &hit.shape1_face);
    put_face(o, &hit.shape2_face);
}

fn collide(i: &mut In, o: &mut Out) {
    let ((shape1, scale1), (shape2, scale2)) = (any_hull(i), any_hull(i));
    let (transform1, relative) = (transform(i), transform(i));
    let transform2 = transform1 * relative;
    let id = SubShapeIDCreator::default();

    let base = CollideSettingsBase { collect_faces_mode: ECollectFacesMode::CollectFaces, ..Default::default() };
    let max_separation_distance = recorded(i, In::f32);
    let settings = CollideShapeSettings { base, max_separation_distance, ..Default::default() };
    let mut hits = AllHitCollisionCollector::default();
    CollisionDispatch::collide_shape_vs_shape(
        &shape1,
        &shape2,
        scale1,
        scale2,
        &transform1,
        &transform2,
        id,
        id,
        &settings,
        &mut hits,
        ShapeFilterArg::default(),
    );
    o.u32(hits.hits.len() as u32);
    hits.hits.iter().for_each(|hit| put_hit(o, hit));

    let settings = ShapeCastSettings {
        base,
        use_shrunken_shape_and_convex_radius: i.u32() != 0,
        return_deepest_point: i.u32() != 0,
        ..Default::default()
    };
    let direction = vec3(i);
    let cast = ShapeCast::new(&shape1, scale1, relative.post_translated(-direction), direction);
    let mut hits = AllHitCollisionCollector::default();
    let filter = ShapeFilterArg::default();
    CollisionDispatch::cast_shape_vs_shape_local_space(
        &cast,
        &settings,
        &shape2,
        scale2,
        filter,
        &transform2,
        id,
        id,
        &mut hits,
    );
    o.u32(hits.hits.len() as u32);
    for hit in hits.hits {
        put_hit(o, &hit.base);
        o.f32(hit.fraction);
    }
}

#[test]
fn hulls() {
    let g = Golden::load("phys.hull");
    g.check("create", create);
    g.check("limits", limits);
    g.check("restore", restore);
    g.check("queries", queries);
    g.check("rays", |i, o| {
        let (shape, _) = any_hull(i);
        rays(i, o, &shape);
    });
    g.check("flat_rays", |i, o| {
        let (shape, _) = hull_and_scale(i);
        rays(i, o, &shape);
    });
    g.check("triangles", triangles);
    g.check("submerged_volume", submerged_volume);
    g.check("soft_body", soft_body);
    g.check("collide", collide);
}
