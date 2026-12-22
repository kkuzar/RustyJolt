// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `TransformedShape` and saved shapes.

#[path = "../common/test_shape.rs"]
mod test_shape;

use super::{put, put_result, rvec3, vec3};
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, HasRTTI, StreamIn};
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;
use test_shape::TestShape;

pub(super) fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

pub(super) fn put4(o: &mut Out, v: Vec4) {
    o.f32s(&[v[0], v[1], v[2], v[3]]);
}

#[cfg(not(feature = "double-precision"))]
pub(super) fn put_r(o: &mut Out, v: RVec3) {
    put(o, v);
}

#[cfg(feature = "double-precision")]
pub(super) fn put_r(o: &mut Out, v: RVec3) {
    o.f64s(&[v[0], v[1], v[2]]);
}

#[cfg(not(feature = "double-precision"))]
pub(super) fn put_transform(o: &mut Out, m: RMat44) {
    (0..4).for_each(|column| put4(o, m.get_column4(column)));
}

#[cfg(feature = "double-precision")]
pub(super) fn put_transform(o: &mut Out, m: RMat44) {
    (0..3).for_each(|column| put4(o, m.get_column4(column)));
    put_r(o, m.get_translation());
}

fn put_shape(o: &mut Out, s: &TransformedShape) {
    put_r(o, s.shape_position_com);
    put4(o, s.shape_rotation.get_xyzw());
    put(o, s.get_shape_scale());
    o.u32s(&[s.body_id.get_index_and_sequence_number(), s.sub_shape_id_creator.get_id().get_value()]);
}

/// Writes what the shape got since the last call.
fn put_log(o: &mut Out, shape: &TestShape) {
    shape.log.lock().unwrap().drain(..).for_each(|v| o.u32(v.to_bits()));
}

fn scale(i: &mut In, uniform: bool) -> Vec3 {
    let mut scale = vec3(i);
    if uniform {
        scale = Vec3::replicate(scale[0]);
    }
    let signs = i.u32();
    let sign = |bit| if signs & bit != 0 { -1.0 } else { 1.0 };
    scale * Vec3::new(sign(1), sign(2), sign(4))
}

pub(super) fn position(i: &mut In) -> RVec3 {
    i.u32();
    rvec3(i)
}

fn place(i: &mut In, shape: Shape, uniform: bool) -> TransformedShape {
    let (position, rotation, scale) = (position(i), quat(i), scale(i, uniform));
    let mut id = SubShapeIDCreator::default();
    if i.u32() != 0 {
        id = id.push_id(i.u32(), 3);
    }
    let mut s = TransformedShape::new(position, rotation, Some(shape), BodyID::new(i.u32()), id);
    s.set_shape_scale(scale);
    s
}

pub(super) fn probe(center_of_mass: Vec3) -> (Arc<TestShape>, Shape) {
    let probe = TestShape { base: ShapeBase::new(7), center_of_mass, ..Default::default() };
    let probe = Arc::new(probe);
    (probe.clone(), Shape::custom(probe).unwrap())
}

/// A sphere (then the second value is true) or a box.
pub(super) fn shape(i: &mut In) -> (Shape, bool) {
    if i.u32() != 0 {
        return (SphereShape::new(i.f32(), None).unwrap().into(), true);
    }
    let half_extent = vec3(i);
    (BoxShape::new(half_extent, i.f32(), None).unwrap().into(), false)
}

struct Pair {
    shape1: Shape,
    shape2: TransformedShape,
    scale1: Vec3,
    transform1: RMat44,
    base_offset: RVec3,
    settings: CollideSettingsBase,
}

fn pair(i: &mut In) -> Pair {
    let ((shape1, is_sphere1), (shape2, is_sphere2)) = (shape(i), shape(i));
    let shape2 = place(i, shape2, is_sphere2);
    let (scale1, rotation) = (scale(i, is_sphere1), quat(i));
    let transform1 = RMat44::rotation_translation(rotation, shape2.shape_position_com + vec3(i));
    let mut base_offset = shape2.shape_position_com;
    if i.u32() != 0 {
        base_offset += vec3(i);
    }
    let collect_faces_mode = if i.u32() != 0 { ECollectFacesMode::CollectFaces } else { ECollectFacesMode::NoFaces };
    let settings = CollideSettingsBase { collect_faces_mode, ..Default::default() };
    Pair { shape1, shape2, scale1, transform1, base_offset, settings }
}

#[test]
fn transformed_shape() {
    let g = Golden::load("phys.transformed_shape");
    g.check("transforms", |i, o| {
        let shape = probe(vec3(i)).1;
        let mut s = place(i, shape, false);
        let (world, bounds) = (s.get_world_transform(), s.get_world_space_bounds());
        [s.get_center_of_mass_transform(), s.get_inverse_center_of_mass_transform(), world]
            .into_iter()
            .for_each(|m| put_transform(o, m));
        put(o, bounds.min);
        put(o, bounds.max);
        s.set_world_transform_matrix(world);
        put_shape(o, &s);
        s.set_world_transform(position(i), quat(i), scale(i, false));
        put_shape(o, &s);
    });
    g.check("queries", |i, o| {
        let (probe, shape) = probe(Vec3::zero());
        let s = place(i, shape, false);
        let point = s.shape_position_com + vec3(i);
        let direction = vec3(i);

        let mut hit = RayCastResult::default();
        let ray = RRayCast { origin: point, direction };
        for _ in 0..2 {
            let is_hit = s.cast_ray(&ray, &mut hit);
            put_log(o, &probe);
            o.bool(is_hit);
            o.f32(hit.fraction);
            o.u32s(&[hit.body_id.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]);
        }
        let mut rays = AllHitCollisionCollector::default();
        s.cast_ray_all(&ray, &RayCastSettings::default(), &mut rays, ShapeFilterArg::default());
        put_log(o, &probe);
        let hit = rays.hits[0];
        o.f32(hit.fraction);
        o.u32s(&[hit.body_id.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]);
        let mut points = AllHitCollisionCollector::default();
        s.collide_point(point, &mut points, ShapeFilterArg::default());
        put_log(o, &probe);
        let hit = points.hits[0];
        o.u32s(&[hit.body_id.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]);

        #[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))]
        let bounds = AABox::from_center_and_radius(point.into(), 1.5);
        let mut shapes = AllHitCollisionCollector::default();
        s.collect_transformed_shapes(&bounds, &mut shapes, ShapeFilterArg::default());
        put_log(o, &probe);
        put_shape(o, &shapes.hits[0]);
        s.get_triangles_start(&bounds, point);
        put_log(o, &probe);

        let id = s.sub_shape_id_creator.push_id(5, 4).get_id();
        let normal = s.get_world_space_surface_normal(id, point);
        put_log(o, &probe);
        put(o, normal);
        let mut face = Face::default();
        s.get_supporting_face(id, direction, point, &mut face);
        put_log(o, &probe);
        put(o, face[0]);
        o.u64(s.get_sub_shape_user_data(id));
        let (child, remainder) = s.get_sub_shape_transformed_shape(id);
        put_shape(o, &child);
        o.u32(remainder.get_value());
    });
    g.check("shape_casts", |i, o| {
        let shape = probe(vec3(i)).1;
        let (scale, position, rotation) = (scale(i, false), position(i), quat(i));
        let (direction, fraction) = (vec3(i), i.f32());
        let transform = RMat44::rotation_translation(rotation, position);
        let cast = RShapeCast::from_world_transform(&shape, scale, transform, direction);
        put_transform(o, cast.center_of_mass_start);
        put_r(o, cast.get_point_on_ray(fraction));
        put(o, cast.shape_world_bounds.min);
        put(o, cast.shape_world_bounds.max);
        let transform = Mat44::rotation_translation(quat(i), vec3(i));
        let cast = ShapeCast::from_world_transform(&shape, scale, transform, direction);
        for cast in [cast, cast.post_transformed(transform)] {
            (0..4).for_each(|column| put4(o, cast.center_of_mass_start.get_column4(column)));
            put(o, cast.direction);
            put(o, cast.get_point_on_ray(fraction));
            put(o, cast.shape_world_bounds.min);
            put(o, cast.shape_world_bounds.max);
        }
    });
    g.check("collide_shape", |i, o| {
        let p = pair(i);
        let settings =
            CollideShapeSettings { base: p.settings, max_separation_distance: i.f32(), ..Default::default() };
        let mut hits = AllHitCollisionCollector::default();
        let filter = ShapeFilterArg::default();
        p.shape2.collide_shape(&p.shape1, p.scale1, p.transform1, &settings, p.base_offset, &mut hits, filter);
        o.u32(hits.hits.len() as u32);
        hits.hits.iter().for_each(|hit| put_result(o, hit));
    });
    g.check("cast_shape", |i, o| {
        let p = pair(i);
        let offset = vec3(i);
        let settings = ShapeCastSettings { base: p.settings, return_deepest_point: i.u32() != 0, ..Default::default() };
        let cast = RShapeCast::new(&p.shape1, p.scale1, p.transform1.post_translated(-offset), 2.0 * offset);
        let mut hits = AllHitCollisionCollector::default();
        p.shape2.cast_shape(&cast, &settings, p.base_offset, &mut hits, ShapeFilterArg::default());
        o.u32(hits.hits.len() as u32);
        for hit in &hits.hits {
            o.f32(hit.fraction);
            o.bool(hit.is_back_face_hit);
            put_result(o, &hit.base);
        }
    });
}

#[test]
fn shape_stream() {
    Golden::load("phys.shape_stream").check("shapes", |i, o| {
        let [r, g, b, a] = i.u32().to_le_bytes();
        let debug_color = Color { r, g, b, a };
        let material: Option<PhysicsMaterialRef> =
            Some(Arc::new(PhysicsMaterialSimple { debug_name: "Material".into(), debug_color }));
        let mut sphere = SphereShape::new(i.f32(), material.clone()).unwrap();
        sphere.base.base.set_user_data(i.u32().into());
        sphere.base.density = i.f32();
        let half_extent = vec3(i);
        let (convex_radius, has_material) = (i.f32(), i.u32() != 0);
        let cube = BoxShape::new(half_extent, convex_radius, material.clone().filter(|_| has_material)).unwrap();
        let (sphere, cube) = (Shape::from(sphere), Shape::from(cube));
        let options = [None, Some(sphere.clone()), Some(cube.clone())];
        let children = (0..i.u32()).map(|_| options[i.u32() as usize].clone()).collect();
        let parent = TestShape { base: ShapeBase::new(7), material, children, ..Default::default() }.shape();

        let save = |shapes: &[Shape]| {
            let (mut bytes, mut shape_map, mut materials) = (Vec::new(), ShapeToIDMap::new(), MaterialToIDMap::new());
            for shape in shapes {
                shape.save_with_children(&mut bytes, &mut shape_map, &mut materials).unwrap();
            }
            bytes
        };
        let bytes = save(&[parent.clone(), sphere, cube, parent]);
        o.u32(bytes.len() as u32);
        bytes.iter().for_each(|&byte| o.u32(byte.into()));

        let mut factory = Factory::default();
        assert!(factory.register(PhysicsMaterialSimple::RTTI));
        assert!(factory.register_sub_type(EShapeSubType::UserConvex1 as u8, TestShape::RTTI));
        let (mut data, mut shapes, mut materials) = (&bytes[..], Vec::new(), Vec::new());
        let mut stream = StreamIn::new(&mut data, &factory);
        let restored =
            [(); 4].map(|()| Shape::restore_with_children(&mut stream, &mut shapes, &mut materials).unwrap().unwrap());
        assert!(data.is_empty() && restored[0].ptr_eq(&restored[3]));
        assert_eq!(save(&restored), bytes);
    });
}
