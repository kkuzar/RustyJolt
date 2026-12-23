// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysMutableCompound.cpp`.

use super::static_compound::{
    Filter, back_face_mode, collect_faces_mode, id, put_indices, raw_vec3, rotation, save, transform,
};
use super::{put, put_result, vec3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Golden, In, Out};

fn shape(i: &mut In) -> Shape {
    let mut shape: Shape = match i.u32() {
        0 => BoxShape::new(vec3(i), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
        1 => SphereShape::new(i.f32(), None).unwrap().into(),
        2 | 3 => {
            let points = (0..6).map(|n| {
                let mut point = Vec3::zero();
                point.set_component(n / 2, [-1.0, 1.0][n % 2]);
                point + vec3(i)
            });
            ConvexHullShapeSettings::new(points.collect(), DEFAULT_CONVEX_RADIUS, None).create().unwrap()
        }
        _ => {
            let is_static = i.u32() == 0;
            let mut base = CompoundShapeSettings::default();
            for n in 0..i.u32() {
                let (position, rotation) = (raw_vec3(i), rotation(i));
                base.add_shape(position, rotation, shape(i), n);
            }
            if is_static {
                StaticCompoundShapeSettings { base }.create().unwrap()
            } else {
                MutableCompoundShapeSettings { base }.create().unwrap()
            }
        }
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

fn state(i: &mut In, o: &mut Out, shape: &Shape) {
    let compound = shape.as_mutable_compound().unwrap();
    let local = shape.get_local_bounds();
    [shape.get_center_of_mass(), local.min, local.max].into_iter().for_each(|v| put(o, v));
    o.f32(shape.get_inner_radius());
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.u32(compound.get_sub_shapes().len() as u32);

    let bytes = save(shape);
    o.u32(bytes.len() as u32);
    o.u64(hash_bytes(&bytes, HASH_SEED));
    let mut data = &bytes[..];
    let mut stream = StreamIn::without_factory(&mut data);
    let restored = Shape::restore_with_children(&mut stream, &mut Vec::new(), &mut Vec::new());
    o.bool(save(&restored.unwrap().unwrap()) == bytes);

    let transform = transform(i);
    let world = shape.get_world_space_bounds(transform, raw_vec3(i));
    put(o, world.min);
    put(o, world.max);
}

fn edited(i: &mut In, o: &mut Out, states: bool) -> Shape {
    let mut settings = MutableCompoundShapeSettings::default();
    for _ in 0..i.u32() + if i.u32() == 0 { 7 } else { 0 } {
        let (position, rotation, child) = (raw_vec3(i), rotation(i), shape(i));
        settings.base.add_shape(position, rotation, child, i.u32());
    }
    settings.base.base.user_data = i.u32().into();
    let mut result = settings.create().unwrap();
    if states {
        state(i, o, &result);
    }

    for _ in 0..i.u32() {
        let compound = result.as_mutable_compound().unwrap().clone();
        let n = compound.get_sub_shapes().len();
        match if n == 0 { 0 } else { i.u32() } {
            0 | 1 => {
                let (position, rotation, child) = (raw_vec3(i), rotation(i), shape(i));
                let user_data = i.u32();
                let index = compound.add_shape(position, rotation, child, user_data, i.u32() as usize);
                o.u32(index.unwrap() as u32);
            }
            2 => compound.remove_shape(i.u32() as usize).unwrap(),
            3 => {
                let (index, position, rotation) = (i.u32() as usize, raw_vec3(i), rotation(i));
                let child = (i.u32() != 0).then(|| shape(i));
                compound.modify_shape(index, position, rotation, child).unwrap();
            }
            4 => {
                let (start, number) = (i.u32() as usize, i.u32());
                let with_shapes = i.u32() == 0;
                let (mut transforms, mut shapes) = (Vec::new(), Vec::new());
                for _ in 0..number {
                    transforms.push((raw_vec3(i), rotation(i)));
                    if with_shapes {
                        shapes.push(shape(i));
                    }
                }
                compound.modify_shapes(start, &transforms, with_shapes.then_some(&shapes[..])).unwrap();
            }
            5 | 6 => compound.adjust_center_of_mass().unwrap(),
            7 => compound.set_compound_user_data(i.u32() as usize, i.u32()).unwrap(),
            _ => result = Shape::from(compound.clone_shape()),
        }
        if states {
            state(i, o, &result);
        }
    }
    result
}

/// Keeps all hits, but asks to stop at each one.
struct Stop<R, T> {
    hits: Vec<R>,
    early_out_fraction: f32,
    traits: std::marker::PhantomData<T>,
}

impl<R: Clone, T: CollisionCollectorTraits> CollisionCollector<R, T> for Stop<R, T> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, result: &R) {
        self.hits.push(result.clone());
        self.force_early_out();
    }
}

/// All hits, the closest one or all hits with a wish to stop.
struct Collectors<R, T> {
    all: AllHitCollisionCollector<R, T>,
    one: ClosestHitCollisionCollector<R, T>,
    stop: Stop<R, T>,
}

impl<R: Clone + CollisionResult, T: CollisionCollectorTraits> Collectors<R, T> {
    fn new() -> Self {
        let stop =
            Stop { hits: Vec::new(), early_out_fraction: T::INITIAL_EARLY_OUT_FRACTION, traits: Default::default() };
        Self { all: Default::default(), one: Default::default(), stop }
    }

    fn get(&mut self, i: &mut In) -> &mut (dyn CollisionCollector<R, T> + 'static)
    where
        R: 'static,
        T: 'static,
    {
        match i.u32() {
            0 => &mut self.all,
            1 => &mut self.one,
            _ => &mut self.stop,
        }
    }

    fn hits(mut self) -> Vec<R> {
        self.all.hits.extend(self.one.hit);
        self.all.hits.append(&mut self.stop.hits);
        self.all.hits
    }
}

/// Calls `f` with a filter and writes for which shapes it was called.
fn filtered(o: &mut Out, f: impl FnOnce(ShapeFilterArg)) {
    let filter = Filter::default();
    f(ShapeFilterArg::new(&filter));
    o.u32s(&filter.0.borrow());
}

fn put_transformed(o: &mut Out, ts: &TransformedShape) {
    let p = ts.shape_position_com;
    o.u32(ts.shape.as_ref().unwrap().get_sub_type() as u32);
    #[cfg(not(feature = "double-precision"))]
    put(o, p);
    #[cfg(feature = "double-precision")]
    o.f64s(&[p[0], p[1], p[2]]);
    let q = ts.shape_rotation.get_xyzw();
    o.f32s(&[q[0], q[1], q[2], q[3]]);
    put(o, ts.get_shape_scale());
    o.u32(ts.sub_shape_id_creator.get_id().get_value());
}

fn put_face(o: &mut Out, face: &Face) {
    o.u32(face.len() as u32);
    face.iter().for_each(|&v| put(o, v));
}

fn queries(i: &mut In, o: &mut Out) {
    let shape = edited(i, o, false);
    let compound = shape.as_mutable_compound().unwrap();
    let mass = shape.get_mass_properties();
    let any_scale = vec3(i);
    o.f32(mass.mass);
    for c in 0..4 {
        let column = mass.inertia.get_column4(c);
        o.f32s(&[column[0], column[1], column[2], column[3]]);
    }
    o.f32(shape.get_volume());
    o.bool(shape.is_valid_scale(any_scale));
    put(o, shape.make_scale_valid(any_scale));

    let (center, extent) = (vec3(i), vec3(i));
    let mut indices = vec![0; i.u32() as usize];
    let count = compound.get_intersecting_sub_shapes(&AABox::new(center - extent, center + extent), &mut indices);
    put_indices(o, &indices[..count]);
    let oriented_box = OrientedBox { orientation: transform(i), half_extents: extent };
    let count = compound.get_intersecting_sub_shapes_oriented(&oriented_box, &mut indices);
    put_indices(o, &indices[..count]);

    let (scale, transform) = (raw_vec3(i), transform(i));
    let (position, rotation) = (transform.get_translation(), transform.get_quaternion());
    let mut leaves = AllHitCollisionCollector::default();
    let (bounds, parent) = (AABox::new(position + center - extent, position + center + extent), id(i));
    filtered(o, |filter| {
        shape.collect_transformed_shapes(&bounds, position, rotation, scale, parent, &mut leaves, filter);
    });
    o.u32(leaves.hits.len() as u32);
    leaves.hits.iter().for_each(|ts| put_transformed(o, ts));

    let mut all = AllHitCollisionCollector::default();
    let (bounds, root, filter) = (AABox::biggest(), SubShapeIDCreator::default(), ShapeFilterArg::default());
    shape.collect_transformed_shapes(&bounds, Vec3::zero(), Quat::identity(), Vec3::one(), root, &mut all, filter);
    for _ in 0..2 {
        if all.hits.is_empty() {
            break;
        }
        let id = all.hits[i.u32() as usize % all.hits.len()].sub_shape_id_creator.get_id();
        let (index, remainder) = compound.get_sub_shape_index_from_id(id).unwrap();
        o.u32s(&[index as u32, remainder.get_value(), compound.get_sub_shape(index).unwrap().get_user_data()]);
        let five = SubShapeIDCreator::default().push_id(5, 3);
        o.u32(compound.get_sub_shape_id_from_index(index, five).get_id().get_value());
        let (leaf, remainder) = shape.get_leaf_shape(id).unwrap();
        o.u32s(&[leaf.get_sub_type() as u32, remainder.get_value()]);
        o.u64(shape.get_sub_shape_user_data(id));
        put(o, shape.get_surface_normal(id, vec3(i)));
        let mut face = Face::default();
        shape.get_supporting_face(id, vec3(i), scale, transform, &mut face);
        put_face(o, &face);
        put_transformed(o, &shape.get_sub_shape_transformed_shape(id, position, rotation, scale).0);
    }

    for _ in 0..3 {
        let origin = vec3(i);
        let (ray, id) = (RayCast { origin, direction: vec3(i) - 1.5 * origin }, self::id(i));
        let mut hit = RayCastResult { fraction: i.f32(), ..Default::default() };
        o.bool(shape.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let settings = RayCastSettings { treat_convex_as_solid: i.u32() != 0, ..Default::default() };
        let mut rays = Collectors::new();
        let collector = rays.get(i);
        if i.u32() == 0 {
            collector.reset_early_out_fraction(0.0);
        }
        filtered(o, |filter| shape.cast_ray_all(&ray, &settings, id, collector, filter));
        let hits = rays.hits();
        o.u32(hits.len() as u32);
        for hit in hits {
            o.f32(hit.fraction);
            o.u32(hit.sub_shape_id2.get_value());
        }

        let mut points = Collectors::new();
        let collector = points.get(i);
        let point = vec3(i);
        filtered(o, |filter| shape.collide_point(point, id, collector, filter));
        let hits = points.hits();
        o.u32(hits.len() as u32);
        hits.iter().for_each(|hit| o.u32(hit.sub_shape_id2.get_value()));
    }

    for order in 0..2 {
        let other = self::shape(i);
        let (shape1, shape2) = if order == 0 { (&shape, &other) } else { (&other, &shape) };
        let (scale1, scale2) = (raw_vec3(i), raw_vec3(i));
        let (transform1, transform2) = (self::transform(i), self::transform(i));
        let mut settings = CollideShapeSettings::default();
        settings.base.collect_faces_mode = collect_faces_mode(i);
        settings.max_separation_distance = i.f32();
        let (id1, id2) = (id(i), id(i));
        let mut collisions = Collectors::new();
        let collector = collisions.get(i);
        filtered(o, |filter| {
            CollisionDispatch::collide_shape_vs_shape(
                shape1,
                shape2,
                scale1,
                scale2,
                &transform1,
                &transform2,
                id1,
                id2,
                &settings,
                collector,
                filter,
            );
        });
        let hits = collisions.hits();
        o.u32(hits.len() as u32);
        hits.iter().for_each(|hit| put_result(o, hit));

        let start = self::transform(i);
        let direction = vec3(i) - 1.5 * start.get_translation();
        let settings = ShapeCastSettings {
            back_face_mode_convex: back_face_mode(i),
            return_deepest_point: i.u32() != 0,
            extra_convex_radius: 0.1 * i.u32() as f32,
            ..Default::default()
        };
        let mut casts = Collectors::new();
        let collector = casts.get(i);
        let cast = ShapeCast::new(shape1, scale1, start, direction);
        filtered(o, |filter| {
            CollisionDispatch::cast_shape_vs_shape_local_space(
                &cast,
                &settings,
                shape2,
                scale2,
                filter,
                &transform2,
                id1,
                id2,
                collector,
            );
        });
        let hits = casts.hits();
        o.u32(hits.len() as u32);
        for hit in &hits {
            put_result(o, &hit.base);
            o.f32(hit.fraction);
            o.bool(hit.is_back_face_hit);
        }
    }
}

#[test]
fn mutable_compound() {
    let g = Golden::load("phys.mutable_compound");
    g.check("edits", |i, o| {
        edited(i, o, true);
    });
    g.check("queries", queries);
}
