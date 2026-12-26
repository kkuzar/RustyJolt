// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysHeightFieldQuery.cpp`.

use super::mesh::{
    Filter, back_face_mode, base_settings, bits, cast_words, convex, hash, id, mat44, put_box, recorded, result_words,
    set_collector,
};
use super::transformed_shape::quat;
use super::{put, vec3};
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_physics::{Face, *};
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::sync::Arc;

/// `Field` of the oracle.
struct Field {
    offset: Vec3,
    scale: Vec3,
    materials: Vec<Option<PhysicsMaterialRef>>,
    shape: Shape,
}

impl Field {
    fn read(i: &mut In) -> Self {
        let block_size = match i.u32() {
            0 => 2,
            1 => 8,
            _ => i.u32(),
        };
        let count = i.u32();
        let _kind_and_holes = [i.u32(), i.u32()];
        let bits_per_sample = if i.u32() == 0 { i.u32() } else { 8 };
        let angle = recorded(i, In::f32);
        let scale = recorded(i, vec3);
        let half = 0.5 * (count - 1) as f32;
        let offset = recorded(i, vec3) - scale * Vec3::new(half, 0.0, half);
        i.u32();
        let samples = (0..count * count).map(|_| i.f32()).collect();
        let num_materials = i.u32();
        let materials: Vec<Option<PhysicsMaterialRef>> =
            (0..num_materials).map(|m| (m != 1).then(|| Arc::new(PhysicsMaterialSimple::default()) as _)).collect();
        let squares = if num_materials > 1 { (count - 1) * (count - 1) } else { 0 };
        let indices = (0..squares).map(|s| (s % num_materials) as u8).collect();
        let settings = HeightFieldShapeSettings {
            block_size,
            bits_per_sample,
            active_edge_cos_threshold_angle: angle,
            ..HeightFieldShapeSettings::new(samples, offset, scale, count, indices, materials.clone())
        };
        Self { offset, scale, materials, shape: settings.create().unwrap() }
    }

    /// `Field::Point` of the oracle.
    fn point(&self, i: &mut In) -> Vec3 {
        self.offset + self.scale * recorded(i, vec3)
    }

    /// `Field::GetMaterial` of the oracle.
    fn material_index(&self, material: &PhysicsMaterialRef) -> u32 {
        let index = self.materials.iter().position(|m| m.as_ref().is_some_and(|m| Arc::ptr_eq(m, material)));
        index.map_or_else(
            || {
                assert!(Arc::ptr_eq(material, default_physics_material()));
                u32::MAX
            },
            |m| m as u32,
        )
    }
}

fn queries(i: &mut In, o: &mut Out) {
    let field = Field::read(i);
    let shape = &field.shape;
    put_box(o, shape.get_local_bounds());
    o.u32(shape.get_stats().num_triangles);

    let (transform, scale) = (recorded(i, mat44), recorded(i, vec3));
    for _ in 0..3 {
        let (origin, direction) = (field.point(i), vec3(i));
        let ray = RayCast { origin: origin + Vec3::new(0.0, 8.0, 0.0), direction: Vec3::new(0.0, -16.0, 0.0) };
        let mut hit = RayCastResult::default();
        let is_hit = shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit);
        o.bool(is_hit);
        o.f32(hit.fraction);
        if !is_hit {
            continue;
        }
        let id = hit.sub_shape_id2;
        o.u32(id.get_value());
        put(o, shape.get_surface_normal(id, origin));
        o.u32(field.material_index(&shape.get_material(id)));
        let mut face = Face::default();
        shape.get_supporting_face(id, direction, scale, transform, &mut face);
        face.iter().for_each(|&v| put(o, v));
    }

    let (rotation, position) = (quat(i), vec3(i));
    field.point(i);
    let (center, extent) = (vec3(i), recorded(i, vec3));
    let bounds = AABox::new(center - extent, center + extent);
    let mut context = shape.get_triangles_start(&bounds, position, rotation, scale);
    let max_triangles = i.u32() as usize;
    loop {
        let mut vertices = [Float3::default(); 3 * 40];
        let mut materials: [PhysicsMaterialRef; 40] = from_fn(|_| default_physics_material().clone());
        let count = context.get_triangles_next(max_triangles, &mut vertices, Some(&mut materials));
        let mut words: Vec<_> = vertices[..3 * count].iter().flat_map(|&v| bits(v.into())).collect();
        words.extend(materials[..count].iter().map(|m| field.material_index(m)));
        o.u32(count as u32);
        o.u64(hash(&words));
        if count == 0 {
            break;
        }
        put(o, vertices[0].into());
    }
}

/// `AbortCollector` of the oracle: stops the query after a number of hits.
struct Abort<R> {
    hits: Vec<R>,
    left: u32,
    fraction: f32,
    context: Option<TransformedShape>,
}

impl<R> Abort<R> {
    fn new<T: CollisionCollectorTraits>(left: u32) -> Self {
        Self { hits: Vec::new(), left, fraction: T::INITIAL_EARLY_OUT_FRACTION, context: None }
    }
}

impl<R: Clone, T: CollisionCollectorTraits> CollisionCollector<R, T> for Abort<R> {
    fn get_early_out_fraction(&self) -> f32 {
        self.fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn add_hit(&mut self, result: &R) {
        self.hits.push(result.clone());
        self.left -= 1;
        if self.left == 0 {
            CollisionCollector::<R, T>::force_early_out(self);
        }
    }
}

fn put_ray_hits(o: &mut Out, hits: &[RayCastResult]) {
    o.u32(hits.len() as u32);
    for hit in hits {
        o.u32(hit.body_id.get_index_and_sequence_number());
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());
    }
}

fn rays(i: &mut In, o: &mut Out) {
    let field = Field::read(i);
    let shape = &field.shape;
    let filter = ShapeFilterArg::new(&Filter);
    for _ in 0..6 {
        let (origin, target) = (field.point(i), field.point(i));
        let mut direction = 2.0 * (target - origin);
        let kind = i.u32();
        if kind < 2 {
            let height = origin.get_y() - field.offset.get_y();
            direction = Vec3::new(0.0, if kind == 0 { -2.0 } else { -3.0 } * height, 0.0);
        }
        let (ray, id) = (RayCast { origin, direction }, id(i));
        let mut hit = RayCastResult { fraction: recorded(i, In::f32), ..Default::default() };
        o.bool(shape.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let settings = RayCastSettings {
            back_face_mode_triangles: back_face_mode(i),
            back_face_mode_convex: back_face_mode(i),
            ..Default::default()
        };
        let mut all = AllHitCollisionCollector::default();
        set_collector(i, &mut all);
        shape.cast_ray_all(&ray, &settings, id, &mut all, filter);
        let mut abort = Abort::new::<CollisionCollectorTraitsCastRay>(i.u32());
        shape.cast_ray_all(&ray, &settings, id, &mut abort, ShapeFilterArg::default());
        put_ray_hits(o, &all.hits);
        put_ray_hits(o, &abort.hits);
        let mut closest = ClosestHitCollisionCollector::default();
        shape.cast_ray_all(&ray, &settings, id, &mut closest, ShapeFilterArg::default());
        o.bool(closest.had_hit());
        let hit = closest.hit.unwrap_or_default();
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let mut points = AllHitCollisionCollector::default();
        shape.collide_point(origin, id, &mut points, filter);
        o.u32(points.hits.len() as u32);
    }
}

fn soft_body(i: &mut In, o: &mut Out) {
    let field = Field::read(i);
    let (transform, scale) = (recorded(i, mat44), recorded(i, vec3));
    let mut vertices: [_; 6] = from_fn(|v| {
        field.point(i);
        CollideSoftBodyVertex {
            position: vec3(i),
            inv_mass: i.u32() as f32,
            largest_penetration: recorded(i, In::f32),
            collision_plane: Plane::new(Vec3::axis_x(), v as f32),
            colliding_shape_index: -1,
        }
    });
    field.shape.collide_soft_body_vertices(transform, scale, &mut vertices, 7);
    for v in vertices {
        put(o, v.collision_plane.get_normal());
        o.f32s(&[v.collision_plane.get_constant(), v.largest_penetration]);
        o.u32(v.colliding_shape_index as u32);
    }
}

/// `sWithCollectors` of the oracle.
fn with_collectors<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
    i: &mut In,
    o: &mut Out,
    words: fn(&R) -> Vec<u32>,
    mut function: impl FnMut(&mut dyn CollisionCollector<R, T>),
) {
    let mut all = AllHitCollisionCollector::default();
    set_collector(i, &mut all);
    function(&mut all);
    o.u32(all.hits.len() as u32);
    o.u64(hash(&all.hits.iter().flat_map(words).collect::<Vec<_>>()));
    all.hits.iter().for_each(|hit| o.f32(hit.get_early_out_fraction()));

    let mut closest = ClosestHitCollisionCollector::default();
    function(&mut closest);
    o.bool(closest.had_hit());
    o.f32(closest.get_early_out_fraction());
    closest.hit.iter().for_each(|hit| o.u32s(&words(hit)));

    let mut abort = Abort::new::<T>(i.u32());
    function(&mut abort);
    o.u32(abort.hits.len() as u32);
    o.u64(hash(&abort.hits.iter().flat_map(words).collect::<Vec<_>>()));
}

fn collide(i: &mut In, o: &mut Out, is_sphere: bool) {
    let field = Field::read(i);
    let (mut shape2, mut scale2) = (field.shape.clone(), recorded(i, vec3));
    let (mut shape1, mut scale1) = convex(i, is_sphere);
    let mut transform2 = recorded(i, mat44);
    recorded(i, mat44);
    field.point(i);
    let mut transform1 = mat44(i);
    if i.u32() == 0 {
        std::mem::swap(&mut shape1, &mut shape2);
        std::mem::swap(&mut scale1, &mut scale2);
        std::mem::swap(&mut transform1, &mut transform2);
    }
    let settings = CollideShapeSettings {
        base: base_settings(i),
        back_face_mode: back_face_mode(i),
        max_separation_distance: recorded(i, In::f32),
        ..Default::default()
    };
    let (id1, id2, filter) = (id(i), id(i), ShapeFilterArg::default());
    with_collectors(i, o, result_words, |collector| {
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
            collector,
            filter,
        );
    });
}

fn cast(i: &mut In, o: &mut Out, is_sphere: bool) {
    let field = Field::read(i);
    let (mut shape2, mut scale2) = (field.shape.clone(), recorded(i, vec3));
    let (mut shape1, mut scale1) = convex(i, is_sphere);
    let transform2 = recorded(i, mat44);
    recorded(i, mat44);
    field.point(i);
    field.point(i);
    if i.u32() == 0 {
    } else {
        recorded(i, In::f32);
    }
    i.u32();
    i.u32();
    let (start, direction) = (mat44(i), vec3(i));
    if i.u32() == 0 {
        std::mem::swap(&mut shape1, &mut shape2);
        std::mem::swap(&mut scale1, &mut scale2);
    }
    let settings = ShapeCastSettings {
        base: base_settings(i),
        back_face_mode_triangles: back_face_mode(i),
        back_face_mode_convex: back_face_mode(i),
        use_shrunken_shape_and_convex_radius: i.u32() != 0,
        return_deepest_point: i.u32() != 0,
        extra_convex_radius: recorded(i, In::f32),
        ..Default::default()
    };
    let (id1, id2, filter) = (id(i), id(i), ShapeFilterArg::default());
    let cast = ShapeCast::new(&shape1, scale1, start, direction);
    with_collectors(i, o, cast_words, |collector| {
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
}

/// `sReplay` of the oracle.
fn replay(i: &mut In, o: &mut Out, cases: u32, run: impl Fn(&mut In, &mut Out)) {
    if i.u32() < cases {
        run(i, o);
    }
}

#[test]
fn height_field_query() {
    let g = Golden::load("phys.height_field_query");
    g.check("queries", queries);
    g.check("rays", rays);
    g.check("soft_body", soft_body);
    g.check("collide_convex", |i, o| collide(i, o, false));
    g.check("collide_sphere", |i, o| collide(i, o, true));
    g.check("cast_convex", |i, o| cast(i, o, false));
    g.check("cast_sphere", |i, o| cast(i, o, true));
    g.check("rays_order", |i, o| replay(i, o, 1, rays));
    g.check("cast_convex_order", |i, o| replay(i, o, 2, |i, o| cast(i, o, false)));
    g.check("cast_sphere_order", |i, o| replay(i, o, 2, |i, o| cast(i, o, true)));
}
