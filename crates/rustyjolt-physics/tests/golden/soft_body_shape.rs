// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysSoftBodyShape.cpp`.

use super::{put, vec3};
use rustyjolt_core::hash_bytes;
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_physics::soft_body::{
    Face as SoftFace, SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodySharedSettingsVertex,
};
use rustyjolt_physics::{Face, *};
use rustyjolt_testkit::{Golden, In, Out};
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

fn hash(words: &[u32]) -> u64 {
    let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    hash_bytes(&bytes, 0xcbf2_9ce4_8422_2325)
}

fn bits(v: Vec3) -> [u32; 3] {
    [0, 1, 2].map(|i| if v[i].is_nan() { 0x7fc0_0000 } else { v[i].to_bits() })
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn point(i: &mut In) -> Vec3 {
    if i.u32() == 0 {
        return vec3(i);
    }
    let [x, y, z] = [(); 3].map(|()| i.i32() as f32);
    0.5 * Vec3::new(x, y, z)
}

fn scale(i: &mut In, uniform: bool) -> Vec3 {
    let kind = i.u32();
    if kind == 0 {
        return Vec3::one();
    }
    let [x, y, z] = [(); 3].map(|()| if i.u32() == 0 { 1.0 } else { -1.0 });
    if kind == 1 || uniform {
        return i.f32() * Vec3::new(x, y, z);
    }
    vec3(i) * Vec3::new(x, y, z)
}

fn transform(i: &mut In) -> Mat44 {
    let kind = i.u32();
    if kind == 0 {
        return Mat44::identity();
    }
    let rotation = if kind == 1 { Quat::identity() } else { quat(i) };
    Mat44::rotation_translation(rotation, vec3(i))
}

/// `Soft` of the oracle.
struct Soft {
    materials: Vec<Option<PhysicsMaterialRef>>,
    num_faces: u32,
    body: Body,
}

impl Soft {
    fn new(i: &mut In) -> Self {
        let mut s = SoftBodySharedSettings::default();
        let kind = i.u32();
        let closed = kind == 3 || kind == 4;
        let num_vertices = if closed { 6 } else { i.u32() };
        for v in 0..num_vertices {
            let p = if closed {
                let mut p = Vec3::zero();
                p.set_component((v / 2) as usize, if v % 2 == 0 { 1.0 } else { -1.0 });
                if i.u32() == 0 { p + vec3(i) } else { p }
            } else {
                point(i)
            };
            let inv_mass = if i.u32() == 0 { 0.0 } else { 1.0 };
            s.vertices.push(SoftBodySharedSettingsVertex {
                position: p.store_float3(),
                velocity: Float3::default(),
                inv_mass,
            });
        }
        let num_materials = i.u32();
        s.materials =
            (0..num_materials).map(|m| (m != 1).then(|| Arc::new(PhysicsMaterialSimple::default()) as _)).collect();
        if closed {
            for f in 0..8_u32 {
                let (x, mut y, mut z) = (f & 1, 2 + ((f >> 1) & 1), 4 + ((f >> 2) & 1));
                if (f ^ (f >> 1) ^ (f >> 2)) & 1 != 0 {
                    std::mem::swap(&mut y, &mut z);
                }
                s.faces.push(SoftFace::new(x, y, z, i.u32()));
            }
        } else {
            let num_faces = match kind {
                0..3 => kind,
                _ => i.u32(),
            };
            for _ in 0..num_faces {
                let [a, b, c, material] = i.u32s();
                s.faces.push(SoftFace::new(a, b, c, material));
            }
        }
        s.optimize().unwrap();
        let (materials, num_faces) = (s.materials.clone(), s.faces.len() as u32);

        let mut creation = SoftBodyCreationSettings::new(Arc::new(s), RVec3::zero(), Quat::identity(), ObjectLayer(0));
        creation.faces_double_sided = i.u32() == 0;
        let mut body = Body::new_soft(&creation, &Layers).unwrap();
        for _ in 0..i.u32() {
            let v = i.u32();
            let position = point(i);
            body.as_mut().get_soft_body_mut().unwrap().get_vertex_mut(v).position = position;
        }
        Self { materials, num_faces, body }
    }

    fn shape(&self) -> &Shape {
        self.body.as_ref().get_shape()
    }

    /// -1 for the default.
    fn material(&self, material: &PhysicsMaterialRef) -> u32 {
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

fn id(i: &mut In) -> SubShapeIDCreator {
    let bits = i.u32();
    let value = i.u32() & ((1 << bits) - 1);
    SubShapeIDCreator::default().push_id(value, bits)
}

struct Filter(u32);

impl ShapeFilter for Filter {
    fn should_collide(&self, _: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        id2.get_value() != self.0
    }
}

fn filter(i: &mut In, id: SubShapeIDCreator, bits: u32) -> Filter {
    Filter(match i.u32() {
        0 => id.get_id().get_value(),
        1 if bits < 16 => id.push_id(0, bits).get_id().get_value(),
        _ => 0x1234_5678,
    })
}

/// `StopCollector` of the oracle.
struct Stop<R> {
    early_out_fraction: f32,
    context: Option<TransformedShape>,
    hits: Vec<R>,
    max: usize,
}

impl<R: Clone, T: CollisionCollectorTraits> CollisionCollector<R, T> for Stop<R> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn add_hit(&mut self, result: &R) {
        self.hits.push(result.clone());
        if self.hits.len() == self.max {
            CollisionCollector::<R, T>::force_early_out(self);
        }
    }
}

/// `sCollect` of the oracle.
fn collect<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
    i: &mut In,
    o: &mut Out,
    words: fn(&R) -> Vec<u32>,
    mut function: impl FnMut(&mut dyn CollisionCollector<R, T>),
) {
    let context = TransformedShape { body_id: BodyID::new(i.u32()), ..Default::default() };
    let put = |o: &mut Out, hits: &[R]| {
        o.u32(hits.len() as u32);
        o.u64(hash(&hits.iter().flat_map(words).collect::<Vec<_>>()));
    };

    let mut all = AllHitCollisionCollector::default();
    CollisionCollector::<R, T>::set_context(&mut all, Some(&context));
    function(&mut all);
    put(o, &all.hits);

    let early_out_fraction = T::INITIAL_EARLY_OUT_FRACTION;
    let mut stop = Stop { early_out_fraction, context: Some(context.clone()), hits: Vec::new(), max: i.u32() as usize };
    function(&mut stop);
    put(o, &stop.hits);

    let mut closest = ClosestHitCollisionCollector::default();
    CollisionCollector::<R, T>::set_context(&mut closest, Some(&context));
    function(&mut closest);
    o.bool(closest.had_hit());
    closest.hit.iter().for_each(|hit| o.u64(hash(&words(hit))));
}

fn ray_words(hit: &RayCastResult) -> Vec<u32> {
    vec![hit.body_id.get_index_and_sequence_number(), hit.fraction.to_bits(), hit.sub_shape_id2.get_value()]
}

fn point_words(hit: &CollidePointResult) -> Vec<u32> {
    vec![hit.body_id.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]
}

fn result_words(r: &CollideShapeResult) -> Vec<u32> {
    let mut words = [r.contact_point_on1, r.contact_point_on2, r.penetration_axis].map(bits).concat();
    words.push(r.penetration_depth.to_bits());
    words.extend([r.sub_shape_id1.get_value(), r.sub_shape_id2.get_value()]);
    for face in [&r.shape1_face, &r.shape2_face] {
        words.push(face.len() as u32);
        words.extend(face.iter().flat_map(|&v| bits(v)));
    }
    words
}

fn cast_words(hit: &ShapeCastResult) -> Vec<u32> {
    let mut words = result_words(&hit.base);
    words.extend([hit.fraction.to_bits(), hit.is_back_face_hit.into()]);
    words
}

fn back_face_mode(i: &mut In) -> EBackFaceMode {
    if i.u32() == 0 { EBackFaceMode::IgnoreBackFaces } else { EBackFaceMode::CollideWithBackFaces }
}

/// `sDecorate` of the oracle.
fn decorate(i: &mut In, shape: &Shape, shape_scale: &mut Vec3) -> Shape {
    match i.u32() {
        0 => ScaledShape::new(shape.clone(), scale(i, false)).unwrap().into(),
        1 => {
            let position = vec3(i);
            let rotation = quat(i);
            *shape_scale = Vec3::one();
            RotatedTranslatedShape::new(position, rotation, shape.clone()).unwrap().into()
        }
        _ => shape.clone(),
    }
}

fn queries(i: &mut In, o: &mut Out) {
    let soft = Soft::new(i);
    let shape = soft.shape();
    let Shape::SoftBody(soft_shape) = shape else { panic!("not a soft body") };
    let num_bits = soft_shape.get_sub_shape_id_bits();
    o.u32s(&[num_bits, shape.get_sub_shape_id_bits_recursive()]);
    let local = shape.get_local_bounds();
    put(o, local.min);
    put(o, local.max);
    o.f32(shape.get_volume());
    o.u32(shape.get_stats().num_triangles);
    o.f32(shape.get_inner_radius());
    o.bool(shape.must_be_static());
    put(o, shape.get_center_of_mass());
    o.f32(shape.get_mass_properties().mass);

    let volume = shape.get_submerged_volume(Mat44::identity(), Vec3::one(), &Plane::new(Vec3::axis_y(), 0.0));
    o.f32s(&[volume.total_volume, volume.submerged_volume]);
    put(o, volume.center_of_buoyancy);

    let (matrix, shape_scale, direction) = (transform(i), scale(i, false), vec3(i));
    let mut faces = Vec::new();
    for f in 0..soft.num_faces {
        let id = SubShapeIDCreator::default().push_id(f, num_bits).get_id();
        faces.push(soft_shape.get_face_index(id));
        faces.extend(bits(shape.get_surface_normal(id, direction)));
        faces.push(soft.material(&shape.get_material(id)));
        let mut face = Face::default();
        shape.get_supporting_face(id, direction, shape_scale, matrix, &mut face);
        faces.extend(face.iter().flat_map(|&v| bits(v)));
    }
    o.u64(hash(&faces));

    let (position, rotation) = (vec3(i), quat(i));
    let bounds = AABox::new(-Vec3::one(), Vec3::one());
    let mut context = shape.get_triangles_start(&bounds, position, rotation, shape_scale);
    let (max_triangles, with_materials) = (i.u32() as usize, i.u32() != 0);
    loop {
        let mut vertices = [Float3::default(); 3 * 40];
        let mut materials: [PhysicsMaterialRef; 40] = std::array::from_fn(|_| default_physics_material().clone());
        let count =
            context.get_triangles_next(max_triangles, &mut vertices, with_materials.then_some(&mut materials[..]));
        let mut words: Vec<_> = vertices[..3 * count].iter().flat_map(|&v| bits(v.into())).collect();
        if with_materials {
            words.extend(materials[..count].iter().map(|m| soft.material(m)));
        }
        o.u32(count as u32);
        o.u64(hash(&words));
        if count == 0 {
            break;
        }
    }

    let outer = decorate(i, shape, &mut Vec3::one());
    for _ in 0..6 {
        let (origin, mut target) = (point(i), point(i));
        if i.u32() == 0 {
            target = 0.25 * target;
        }
        let ray = RayCast { origin, direction: if i.u32() == 0 { 1.0 } else { 2.0 } * (target - origin) };
        let id = id(i);

        let fraction = [1.0 + f32::EPSILON, 1.0 + f32::EPSILON, 1.0 + f32::EPSILON, 0.5, 0.25, 0.0][i.u32() as usize];
        let mut hit = RayCastResult { fraction, ..Default::default() };
        o.bool(outer.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let settings = RayCastSettings {
            back_face_mode_triangles: back_face_mode(i),
            back_face_mode_convex: back_face_mode(i),
            ..Default::default()
        };
        let filter = filter(i, id, num_bits);
        collect(i, o, ray_words, |collector| {
            outer.cast_ray_all(&ray, &settings, id, collector, ShapeFilterArg::new(&filter));
        });

        let at = if i.u32() == 0 { origin } else { 0.5 * target };
        collect(i, o, point_words, |collector| {
            outer.collide_point(at, id, collector, ShapeFilterArg::new(&filter));
        });
    }
}

/// `sConvex` of the oracle.
fn convex(i: &mut In) -> (Shape, Vec3) {
    let kind = i.u32();
    let shape_scale = scale(i, kind <= 2 || kind >= 5);
    let shape = match kind {
        0 | 1 => SphereShape::new(i.f32(), None).unwrap().into(),
        2 => {
            let [half_height, radius] = i.f32s();
            CapsuleShape::new(half_height, radius, None).unwrap().into()
        }
        3 => BoxShape::new(vec3(i), 0.05, None).unwrap().into(),
        4 => {
            let points = (0..6).map(|_| vec3(i)).collect();
            ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create().unwrap()
        }
        _ => TriangleShape::new(point(i), point(i), point(i), 0.0, None).unwrap().into(),
    };
    (shape, shape_scale)
}

fn base_settings(i: &mut In) -> CollideSettingsBase {
    CollideSettingsBase {
        active_edge_mode: if i.u32() != 0 {
            EActiveEdgeMode::CollideOnlyWithActive
        } else {
            EActiveEdgeMode::CollideWithAll
        },
        collect_faces_mode: [ECollectFacesMode::CollectFaces, ECollectFacesMode::NoFaces][i.u32() as usize],
        active_edge_movement_direction: vec3(i),
        ..Default::default()
    }
}

fn collide(i: &mut In, o: &mut Out) {
    let soft = Soft::new(i);
    let mut scale2 = scale(i, false);
    let (shape1, scale1) = convex(i);
    let shape2 = decorate(i, soft.shape(), &mut scale2);
    for _ in 0..8 {
        let transform2 = transform(i);
        let rotation = quat(i);
        let translation = scale2 * point(i);
        let transform1 = transform2 * Mat44::rotation_translation(rotation, translation);
        let settings = CollideShapeSettings {
            base: base_settings(i),
            back_face_mode: back_face_mode(i),
            max_separation_distance: [0.0, 0.02, 0.5][i.u32() as usize],
            ..Default::default()
        };
        let (id1, id2, filter) = (id(i), id(i), ShapeFilterArg::default());
        let swap = i.u32() == 0;
        collect(i, o, result_words, |collector| {
            let (s, m1, m2) = (&settings, &transform1, &transform2);
            if swap {
                CollisionDispatch::collide_shape_vs_shape(
                    &shape2, &shape1, scale2, scale1, m2, m1, id2, id1, s, collector, filter,
                );
            } else {
                CollisionDispatch::collide_shape_vs_shape(
                    &shape1, &shape2, scale1, scale2, m1, m2, id1, id2, s, collector, filter,
                );
            }
        });
    }
}

fn cast(i: &mut In, o: &mut Out) {
    let soft = Soft::new(i);
    let mut scale2 = scale(i, false);
    let (shape1, scale1) = convex(i);
    let shape2 = decorate(i, soft.shape(), &mut scale2);
    for _ in 0..8 {
        let transform2 = transform(i);
        let mut start = transform(i);
        let (target, direction) = (scale2 * point(i), 2.0 * point(i));
        start.set_translation(if i.u32() == 0 { target } else { target - direction });
        let settings = ShapeCastSettings {
            base: base_settings(i),
            back_face_mode_triangles: back_face_mode(i),
            back_face_mode_convex: back_face_mode(i),
            use_shrunken_shape_and_convex_radius: i.u32() != 0,
            return_deepest_point: i.u32() != 0,
            extra_convex_radius: if i.u32() == 0 { 0.1 } else { 0.0 },
            ..Default::default()
        };
        let (id1, id2, filter) = (id(i), id(i), ShapeFilterArg::default());
        let swap = i.u32() == 0;
        let (moving, target) = if swap {
            ((&shape2, scale2, id2), (&shape1, scale1, id1))
        } else {
            ((&shape1, scale1, id1), (&shape2, scale2, id2))
        };
        let shape_cast = ShapeCast::new(moving.0, moving.1, start, direction);
        collect(i, o, cast_words, |collector| {
            CollisionDispatch::cast_shape_vs_shape_local_space(
                &shape_cast,
                &settings,
                target.0,
                target.1,
                filter,
                &transform2,
                moving.2,
                target.2,
                collector,
            );
        });
    }
}

#[test]
fn soft_body_shape() {
    let g = Golden::load("phys.soft_body_shape");
    g.check("queries", queries);
    g.check("collide", collide);
    g.check("cast", cast);
}
