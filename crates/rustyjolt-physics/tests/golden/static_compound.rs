// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysStaticCompound.cpp`.

use super::{put, put_result, vec3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_geometry::{AABox, IndexedTriangle, OrientedBox, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::sync::Arc;

fn put4(o: &mut Out, v: Vec4) {
    o.f32s(&[v[0], v[1], v[2], v[3]]);
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

pub(super) fn transform(i: &mut In) -> Mat44 {
    let rotation = quat(i);
    Mat44::rotation_translation(rotation, vec3(i))
}

/// `sScale` and `sPosition` of the oracle.
pub(super) fn raw_vec3(i: &mut In) -> Vec3 {
    i.u32();
    vec3(i)
}

/// `sRotation` of the oracle.
pub(super) fn rotation(i: &mut In) -> Quat {
    i.u32();
    quat(i)
}

fn shape(i: &mut In, depth: u32) -> Shape {
    let mut shape: Shape = match i.u32() {
        u32::MAX => {
            let vertex = |v: u8| Float3::new(1.5 * (f32::from(v % 3) - 1.0), i.f32(), 1.5 * (f32::from(v / 3) - 1.0));
            let vertices = (0..9).map(vertex).collect();
            let triangle = |a, b, c| IndexedTriangle::new(a, b, c, 0, 0);
            let square = |v| [triangle(v, v + 3, v + 4), triangle(v, v + 4, v + 1)];
            let triangles = [0, 1, 3, 4].into_iter().flat_map(square).collect();
            MeshShapeSettings::from_indexed(vertices, triangles, Vec::new()).create().unwrap()
        }
        0 => PlaneShape::new(Plane::new(vec3(i), i.f32()), None, i.f32()).unwrap().into(),
        1..=3 => BoxShape::new(vec3(i), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
        4 | 5 => SphereShape::new(i.f32(), None).unwrap().into(),
        6 => {
            let points = (0..6).map(|n| {
                let mut point = Vec3::zero();
                point.set_component(n / 2, [-1.0, 1.0][n % 2]);
                point + vec3(i)
            });
            ConvexHullShapeSettings::new(points.collect(), DEFAULT_CONVEX_RADIUS, None).create().unwrap()
        }
        7 => EmptyShape::new(vec3(i)).unwrap().into(),
        8 => CapsuleShape::new(i.f32(), i.f32(), None).unwrap().into(),
        _ => compound(i, depth - 1),
    };
    match i.u32() {
        0 => shape = ScaledShape::new(shape, raw_vec3(i)).unwrap().into(),
        1 => shape = RotatedTranslatedShape::new(vec3(i), rotation(i), shape).unwrap().into(),
        2 => shape = OffsetCenterOfMassShape::new(shape, vec3(i)).unwrap().into(),
        _ => {}
    }
    shape.set_user_data(i.u32().into());
    shape
}

fn compound(i: &mut In, depth: u32) -> Shape {
    let mut count = i.u32();
    if depth > 0 && i.u32() == 0 {
        count += 6;
    }
    let mut settings = StaticCompoundShapeSettings::default();
    for _ in 0..count {
        let (position, rotation, shape) = (raw_vec3(i), rotation(i), shape(i, depth));
        settings.base.add_shape(position, rotation, shape, i.u32());
    }
    settings.base.base.user_data = i.u32().into();
    settings.create().unwrap()
}

fn as_compound(shape: &Shape) -> &StaticCompoundShape {
    let Shape::StaticCompound(compound) = shape else { panic!("not a compound") };
    compound
}

pub(super) fn id(i: &mut In) -> SubShapeIDCreator {
    SubShapeIDCreator::default().push_id(i.u32(), 4)
}

pub(super) fn back_face_mode(i: &mut In) -> EBackFaceMode {
    [EBackFaceMode::IgnoreBackFaces, EBackFaceMode::CollideWithBackFaces][i.u32() as usize]
}

/// Remembers for which shapes it was called.
#[derive(Default)]
pub(super) struct Filter(pub(super) RefCell<Vec<u32>>);

impl ShapeFilter for Filter {
    fn should_collide(&self, shape2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        self.0.borrow_mut().extend([shape2.get_sub_type() as u32, id2.get_value()]);
        true
    }

    fn should_collide_pair(&self, s1: &Shape, id1: SubShapeID, s2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        let words = [s1.get_sub_type() as u32, id1.get_value(), s2.get_sub_type() as u32, id2.get_value()];
        self.0.borrow_mut().extend(words);
        true
    }
}

/// Calls `f` with a filter and writes for which shapes it was called.
fn filtered(o: &mut Out, f: impl FnOnce(ShapeFilterArg)) {
    let filter = Filter::default();
    f(ShapeFilterArg::new(&filter));
    o.u32s(&filter.0.borrow());
}

fn context() -> TransformedShape {
    TransformedShape { body_id: BodyID::new(7), ..Default::default() }
}

fn put_transformed(o: &mut Out, ts: &TransformedShape) {
    let p = ts.shape_position_com;
    o.u32(ts.shape.as_ref().unwrap().get_sub_type() as u32);
    #[cfg(not(feature = "double-precision"))]
    put(o, p);
    #[cfg(feature = "double-precision")]
    o.f64s(&[p[0], p[1], p[2]]);
    put4(o, ts.shape_rotation.get_xyzw());
    put(o, ts.get_shape_scale());
    o.u32(ts.body_id.get_index_and_sequence_number());
    o.u32(ts.sub_shape_id_creator.get_id().get_value());
}

/// `sLeaf` of the oracle.
fn leaf(i: &mut In, shape: &Shape) -> SubShapeID {
    let (mut all, id, filter) =
        (AllHitCollisionCollector::default(), SubShapeIDCreator::default(), ShapeFilterArg::default());
    let bounds = AABox::biggest();
    shape.collect_transformed_shapes(&bounds, Vec3::zero(), Quat::identity(), Vec3::one(), id, &mut all, filter);
    let bits = i.u32() as usize;
    let index = bits.checked_rem(all.hits.len());
    index.map_or(SubShapeID::default(), |index| all.hits[index].sub_shape_id_creator.get_id())
}

pub(super) fn put_indices(o: &mut Out, indices: &[u32]) {
    o.u32(indices.len() as u32);
    o.u32s(indices);
}

fn queries(i: &mut In, o: &mut Out) {
    let shape = compound(i, 1);
    let compound = as_compound(&shape);
    let local = shape.get_local_bounds();
    [shape.get_center_of_mass(), local.min, local.max].into_iter().for_each(|v| put(o, v));
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.f32s(&[shape.get_inner_radius(), shape.get_volume()]);
    o.bool(shape.must_be_static());
    let mass = shape.get_mass_properties();
    o.f32(mass.mass);
    (0..4).for_each(|c| put4(o, mass.inertia.get_column4(c)));
    o.u32(shape.get_stats_recursive(&mut BTreeMap::new()).num_triangles);
    o.u64(shape.get_user_data());

    let (scale, any_scale, transform) = (raw_vec3(i), vec3(i), transform(i));
    let world = shape.get_world_space_bounds(transform, scale);
    put(o, world.min);
    put(o, world.max);
    o.bool(shape.is_valid_scale(scale));
    o.bool(shape.is_valid_scale(any_scale));
    put(o, shape.make_scale_valid(any_scale));
    put(o, shape.make_scale_valid(any_scale * Vec3::new(1.0, 0.0, 1.0)));
    o.bool(shape.is_valid_scale(Vec3::new(1.0, 0.0, 1.0)));

    let (position, rotation) = (transform.get_translation(), transform.get_quaternion());
    for _ in 0..3 {
        let id = leaf(i, &shape);
        let (index, remainder) = compound.get_sub_shape_index_from_id(id).unwrap();
        o.u32s(&[index as u32, remainder.get_value(), compound.get_sub_shapes()[index].get_user_data()]);
        let parent = SubShapeIDCreator::default().push_id(5, 3);
        o.u32(compound.get_sub_shape_id_from_index(index, parent).get_id().get_value());
        let (leaf, remainder) = shape.get_leaf_shape(id).unwrap();
        o.u32s(&[leaf.get_sub_type() as u32, remainder.get_value()]);
        o.u64(shape.get_sub_shape_user_data(id));
        put(o, shape.get_surface_normal(id, vec3(i)));
        let mut face = Face::default();
        shape.get_supporting_face(id, vec3(i), scale, transform, &mut face);
        o.u32(face.len() as u32);
        face.iter().for_each(|&v| put(o, v));
        let (child, remainder) = shape.get_sub_shape_transformed_shape(id, position, rotation, scale);
        put_transformed(o, &child);
        o.u32(remainder.get_value());
    }

    let (center, extent) = (vec3(i), vec3(i));
    let mut indices = vec![0; i.u32() as usize];
    let count = compound.get_intersecting_sub_shapes(&AABox::new(center - extent, center + extent), &mut indices);
    put_indices(o, &indices[..count]);
    let oriented_box = OrientedBox { orientation: self::transform(i), half_extents: extent };
    let count = compound.get_intersecting_sub_shapes_oriented(&oriented_box, &mut indices);
    put_indices(o, &indices[..count]);

    let mut collector = AllHitCollisionCollector::default();
    collector.set_context(Some(&context()));
    let (bounds, id) = (AABox::new(position + center - extent, position + center + extent), id(i));
    filtered(o, |filter| {
        shape.collect_transformed_shapes(&bounds, position, rotation, scale, id, &mut collector, filter);
    });
    o.u32(collector.hits.len() as u32);
    shape.transform_shape(transform.pre_scaled(scale), &mut collector);
    o.u32(collector.hits.len() as u32);
    collector.hits.iter().for_each(|ts| put_transformed(o, ts));
}

fn rays(i: &mut In, o: &mut Out) {
    let shape = compound(i, 1);
    for _ in 0..4 {
        let origin = vec3(i);
        let (ray, id) = (RayCast { origin, direction: vec3(i) - 1.5 * origin }, id(i));
        let mut hit = RayCastResult { fraction: i.f32(), ..Default::default() };
        o.bool(shape.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let settings = RayCastSettings {
            back_face_mode_convex: back_face_mode(i),
            treat_convex_as_solid: i.u32() != 0,
            ..Default::default()
        };
        let (mut all, mut one) = (AllHitCollisionCollector::default(), ClosestHitCollisionCollector::default());
        let collector: &mut CastRayCollector = if i.u32() != 0 { &mut one } else { &mut all };
        collector.set_context(Some(&context()));
        if i.u32() == 0 {
            collector.reset_early_out_fraction(0.0);
        }
        filtered(o, |filter| shape.cast_ray_all(&ray, &settings, id, collector, filter));
        all.hits.extend(one.hit);
        o.u32(all.hits.len() as u32);
        for hit in all.hits {
            o.u32(hit.body_id.get_index_and_sequence_number());
            o.f32(hit.fraction);
            o.u32(hit.sub_shape_id2.get_value());
        }

        let mut points = AllHitCollisionCollector::default();
        points.set_context(Some(&context()));
        let point = vec3(i);
        filtered(o, |filter| shape.collide_point(point, id, &mut points, filter));
        o.u32(points.hits.len() as u32);
        for hit in points.hits {
            o.u32s(&[hit.body_id.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]);
        }
    }
}

fn volumes(i: &mut In, o: &mut Out) {
    let (shape, scale, transform) = (compound(i, 1), raw_vec3(i), transform(i));
    let mut vertices: [_; 8] = from_fn(|v| CollideSoftBodyVertex {
        position: vec3(i),
        inv_mass: i.u32() as f32,
        largest_penetration: i.f32(),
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
    // A plane does not support it
    if !shape.must_be_static() {
        let volume = shape.get_submerged_volume(transform, scale, &surface);
        o.f32s(&[volume.total_volume, volume.submerged_volume]);
        put(o, volume.center_of_buoyancy);
    }
}

pub(super) fn save(shape: &Shape) -> Vec<u8> {
    let mut bytes = Vec::new();
    shape.save_with_children(&mut bytes, &mut ShapeToIDMap::new(), &mut MaterialToIDMap::new()).unwrap();
    bytes
}

/// `sWrite` of the oracle.
fn put_shape(o: &mut Out, result: ShapeResult) {
    let is_valid = result.is_ok();
    let bytes = match result {
        Ok(shape) => {
            let bytes = save(&shape);
            let (mut data, mut shapes, mut materials) = (&bytes[..], Vec::new(), Vec::new());
            let mut stream = StreamIn::without_factory(&mut data);
            let restored = Shape::restore_with_children(&mut stream, &mut shapes, &mut materials);
            o.bool(save(&restored.unwrap().unwrap()) == bytes);
            bytes
        }
        Err(error) => error.0.as_bytes().to_vec(),
    };
    o.bool(is_valid);
    o.u32(bytes.len() as u32);
    o.u64(hash_bytes(&bytes, HASH_SEED));
}

fn create(i: &mut In, o: &mut Out) {
    let sphere = |radius| Arc::new(SphereShapeSettings::new(radius, None)) as Arc<dyn ShapeSettings>;
    let mut children = [
        sphere(i.f32()),
        Arc::new(BoxShapeSettings::new(vec3(i), DEFAULT_CONVEX_RADIUS, None)),
        Arc::new(EmptyShapeSettings::new(vec3(i))),
    ];
    for level in 0..2 {
        let mut settings = StaticCompoundShapeSettings::default();
        let count = i.u32();
        for _ in 0..count {
            let shape = match i.u32() {
                0 if count == 1 => ShapeSource::default(),
                30 => sphere(-1.0).into(),
                child => children[child as usize % 3].clone().into(),
            };
            let is_origin = i.u32() == 0;
            let (position, rotation) = (raw_vec3(i), rotation(i));
            let position = if is_origin { Vec3::zero() } else { position };
            settings.base.add_shape(position, rotation, shape, i.u32());
        }
        settings.base.base.user_data = i.u32().into();
        put_shape(o, settings.create());
        if level == 0 {
            children[0] = Arc::new(settings);
        }
    }
}

fn tree(i: &mut In, o: &mut Out) {
    let sphere = Shape::from(SphereShape::new(i.f32(), None).unwrap());
    let (count, same) = (i.u32(), i.u32() == 0);
    let (mut settings, mut position) = (StaticCompoundShapeSettings::default(), Vec3::zero());
    for n in 0..count {
        if n == 0 || !same {
            position = raw_vec3(i);
        }
        settings.base.add_shape(position, Quat::identity(), sphere.clone(), 0);
    }
    let shape = settings.create().unwrap();
    put_shape(o, Ok(shape.clone()));
    let (bounds, mut indices) = (AABox::new(Vec3::replicate(-2.0), Vec3::replicate(3.0)), [0; 40]);
    let count = as_compound(&shape).get_intersecting_sub_shapes(&bounds, &mut indices);
    put_indices(o, &indices[..count]);
}

fn scale_shape(i: &mut In, o: &mut Out) {
    let shape = if i.u32() == 0 { shape(i, 1) } else { compound(i, 1) };
    for _ in 0..3 {
        let mut scale = vec3(i);
        scale = scale.get_sign() * Vec3::max(scale.abs(), Vec3::replicate(0.1));
        match i.u32() {
            0 => scale = raw_vec3(i),
            1 => scale = Vec3::zero(),
            2 => scale = Vec3::one(),
            _ => {}
        }
        put_shape(o, shape.scale_shape(scale));
    }
}

fn pair(i: &mut In) -> [Shape; 2] {
    i.u32();
    let compounds = i.u32();
    let shape1 = if compounds == 0 { shape(i, 0) } else { compound(i, (compounds == 1).into()) };
    let shape2 = if compounds == 1 { shape(i, 0) } else { compound(i, (compounds == 0).into()) };
    [shape1, shape2]
}

pub(super) fn collect_faces_mode(i: &mut In) -> ECollectFacesMode {
    if i.u32() == 0 { ECollectFacesMode::NoFaces } else { ECollectFacesMode::CollectFaces }
}

fn collide(i: &mut In, o: &mut Out) {
    let [shape1, shape2] = pair(i);
    let (scale1, scale2, transform1, transform2) = (raw_vec3(i), raw_vec3(i), transform(i), transform(i));
    let mut settings = CollideShapeSettings::default();
    settings.base.collect_faces_mode = collect_faces_mode(i);
    settings.max_separation_distance = i.f32();
    let (id1, id2) = (id(i), id(i));
    let mut all = AllHitCollisionCollector::default();
    all.set_context(Some(&context()));
    filtered(o, |filter| {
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
            filter,
        );
    });
    o.u32(all.hits.len() as u32);
    all.hits.iter().for_each(|hit| put_result(o, hit));
}

fn per_leaf(i: &mut In, o: &mut Out) {
    let [shape1, shape2] = pair(i);
    let (scale1, scale2, transform1, transform2) = (raw_vec3(i), raw_vec3(i), transform(i), transform(i));
    let settings = CollideShapeSettings { max_separation_distance: i.f32(), ..Default::default() };
    let (id1, id2) = (id(i), id(i));
    let any = i.u32() != 0;
    let (mut all, mut one) = (AllHitCollisionCollector::default(), ClosestHitCollisionCollector::default());
    let collector: &mut CollideShapeCollector = if i.u32() != 0 { &mut one } else { &mut all };
    collector.set_context(Some(&context()));
    let collide = if any {
        collide_shape_vs_shape_per_leaf::<AnyHitCollisionCollector<_, _>>
    } else {
        collide_shape_vs_shape_per_leaf::<ClosestHitCollisionCollector<_, _>>
    };
    filtered(o, |filter| {
        collide(&shape1, &shape2, scale1, scale2, &transform1, &transform2, id1, id2, &settings, collector, filter);
    });
    all.hits.extend(one.hit);
    o.u32(all.hits.len() as u32);
    all.hits.iter().for_each(|hit| put_result(o, hit));
}

fn cast(i: &mut In, o: &mut Out) {
    let [shape1, shape2] = pair(i);
    let (scale1, scale2, transform2, start) = (raw_vec3(i), raw_vec3(i), transform(i), transform(i));
    let direction = vec3(i) - 1.5 * start.get_translation();
    let mut settings = ShapeCastSettings::default();
    settings.base.collect_faces_mode = collect_faces_mode(i);
    settings.back_face_mode_convex = back_face_mode(i);
    settings.use_shrunken_shape_and_convex_radius = i.u32() != 0;
    settings.return_deepest_point = i.u32() != 0;
    settings.extra_convex_radius = 0.1 * i.u32() as f32;
    let (id1, id2) = (id(i), id(i));
    let (mut all, mut one) = (AllHitCollisionCollector::default(), ClosestHitCollisionCollector::default());
    let collector: &mut CastShapeCollector = if i.u32() != 0 { &mut one } else { &mut all };
    collector.set_context(Some(&context()));
    if let Some(&fraction) = [0.3, -4.0].get(i.u32() as usize) {
        collector.reset_early_out_fraction(fraction);
    }
    let cast = ShapeCast::new(&shape1, scale1, start, direction);
    filtered(o, |filter| {
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &cast,
            &settings,
            &shape2,
            scale2,
            filter,
            &transform2,
            id1,
            id2,
            collector,
        );
    });
    all.hits.extend(one.hit);
    o.u32(all.hits.len() as u32);
    for hit in &all.hits {
        put_result(o, &hit.base);
        o.f32(hit.fraction);
        o.bool(hit.is_back_face_hit);
    }
}

#[test]
fn static_compound() {
    let g = Golden::load("phys.static_compound");
    g.check("queries", queries);
    g.check("rays", rays);
    g.check("volumes", volumes);
    g.check("create", create);
    g.check("tree", tree);
    g.check("scale_shape", scale_shape);
    g.check("collide", collide);
    g.check("per_leaf", per_leaf);
    g.check("cast", cast);
}
