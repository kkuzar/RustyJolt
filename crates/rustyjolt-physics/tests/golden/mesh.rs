// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysMesh.cpp`.

use super::transformed_shape::quat;
use super::{put, put_result, vec3};
use rustyjolt_core::hash_bytes;
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_physics::{Face, *};
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::sync::Arc;

/// A value of `sRecord`.
pub(super) fn recorded<'a, T>(i: &mut In<'a>, read: fn(&mut In<'a>) -> T) -> T {
    i.u32();
    read(i)
}

pub(super) fn mat44(i: &mut In) -> Mat44 {
    let [x, y, z, w] = from_fn(|_| {
        let [x, y, z, w] = i.f32s();
        Vec4::new(x, y, z, w)
    });
    Mat44::new(x, y, z, w)
}

pub(super) fn put_box(o: &mut Out, b: AABox) {
    put(o, b.min);
    put(o, b.max);
}

/// `sHash` of the oracle.
pub(super) fn hash(words: &[u32]) -> u64 {
    let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    hash_bytes(&bytes, 0xcbf2_9ce4_8422_2325)
}

pub(super) fn bits(v: Vec3) -> [u32; 3] {
    from_fn(|i| if v[i].is_nan() { 0x7fc0_0000 } else { v[i].to_bits() })
}

fn materials(count: u32) -> Vec<Option<PhysicsMaterialRef>> {
    (0..count).map(|m| (m != 1).then(|| Arc::new(PhysicsMaterialSimple::default()) as _)).collect()
}

/// `sSettings` of the oracle.
fn settings(i: &mut In, settings: &mut MeshShapeSettings) {
    settings.base.user_data = i.u32().into();
    settings.max_triangles_per_leaf = i.u32();
    settings.active_edge_cos_threshold_angle = recorded(i, In::f32);
    settings.per_triangle_user_data = i.u32() != 0;
    settings.build_quality =
        if i.u32() == 0 { EBuildQuality::FavorRuntimePerformance } else { EBuildQuality::FavorBuildSpeed };
}

/// `Mesh` of the oracle.
fn mesh(i: &mut In) -> (MeshShapeSettings, Shape) {
    let mut s = MeshShapeSettings::default();
    let (n, kind) = (i.u32(), i.u32());
    let position = |v: u32| v as f32 - 0.5 * n as f32;
    for (z, x) in (0..=n).flat_map(|z| (0..=n).map(move |x| (z, x))) {
        let height = if kind == 0 { 0.0 } else { recorded(i, In::f32) };
        s.triangle_vertices.push(Float3::new(position(x), height, position(z)));
    }
    let num_materials = i.u32();
    s.materials = materials(num_materials);
    for (z, x) in (0..n).flat_map(|z| (0..n).map(move |x| (z, x))) {
        let (v, t) = (z * (n + 1) + x, s.indexed_triangles.len() as u32);
        let (next_row, material) = (v + n + 1, t.checked_rem(num_materials).unwrap_or(0));
        s.indexed_triangles.push(IndexedTriangle::new(v, next_row, next_row + 1, material, 7 * t));
        s.indexed_triangles.push(IndexedTriangle::new(v, next_row + 1, v + 1, material, 7 * t + 1));
    }
    settings(i, &mut s);
    let shape = s.create().unwrap();
    (s, shape)
}

/// `Mesh::GetMaterial` of the oracle.
fn material_index(settings: &MeshShapeSettings, material: &PhysicsMaterialRef) -> u32 {
    let index = settings.materials.iter().position(|m| m.as_ref().is_some_and(|m| Arc::ptr_eq(m, material)));
    index.map_or_else(
        || {
            assert!(Arc::ptr_eq(material, default_physics_material()));
            u32::MAX
        },
        |m| m as u32,
    )
}

fn create(i: &mut In, o: &mut Out) {
    let mut vertices: Vec<_> = (0..7).map(|_| recorded(i, vec3).store_float3()).collect();
    vertices.push(Float3::new(0.0, recorded(i, In::f32), 0.0));

    let (constructor, num_materials) = (i.u32(), recorded(i, In::u32));
    i.u32();
    let mut indexed = Vec::new();
    for _ in 0..i.u32() {
        let [a, b, c, material, user_data] = i.u32s();
        indexed.push(IndexedTriangle::new(a, b, c, material, user_data));
        if i.u32() == 0 {
            indexed.push(IndexedTriangle::new(c, a, b, material, i.u32()));
        }
    }

    let materials = materials(num_materials);
    let mut s = match constructor {
        0 => {
            let triangle = |t: &IndexedTriangle| Triangle {
                v: t.idx.map(|v| vertices[v as usize]),
                material_index: t.material_index,
                user_data: t.user_data,
            };
            MeshShapeSettings::new(&indexed.iter().map(triangle).collect::<Vec<_>>(), materials)
        }
        1 => MeshShapeSettings {
            triangle_vertices: vertices,
            indexed_triangles: indexed,
            materials,
            ..Default::default()
        },
        _ => MeshShapeSettings::from_indexed(vertices, indexed, materials),
    };
    settings(i, &mut s);
    if i.u32() == 0 {
        s.max_triangles_per_leaf = if i.u32() == 0 { 0 } else { 9 };
    }

    o.u32s(&[s.triangle_vertices.len() as u32, s.indexed_triangles.len() as u32]);
    for t in &s.indexed_triangles {
        o.u32s(&t.idx);
        o.u32s(&[t.material_index, t.user_data]);
    }

    let result = s.create();
    o.bool(result.is_ok());
    let mut bytes = match result {
        Ok(shape) => {
            let mut bytes = Vec::new();
            shape.save_binary_state(&mut bytes).unwrap();
            let mut stream = &bytes[..];
            let mut stream = rustyjolt_stream::StreamIn::without_factory(&mut stream);
            let (mut again, restored) = (Vec::new(), Shape::restore_from_binary_state(&mut stream).unwrap());
            restored.save_binary_state(&mut again).unwrap();
            assert_eq!(again, bytes);
            bytes
        }
        Err(e) => e.0.as_bytes().to_vec(),
    };
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.chunks(4).for_each(|b| o.u32(u32::from_le_bytes([b[0], b[1], b[2], b[3]])));
}

fn queries(i: &mut In, o: &mut Out) {
    let (settings, shape) = mesh(i);
    let Shape::Mesh(mesh) = &shape else { panic!("not a mesh") };
    put_box(o, shape.get_local_bounds());
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.f32s(&[shape.get_inner_radius(), shape.get_volume()]);
    o.u32(shape.get_stats().num_triangles);
    o.bool(shape.must_be_static());
    let mass = shape.get_mass_properties();
    o.f32(mass.mass);
    (0..4).map(|c| mass.inertia.get_column4(c)).for_each(|c| o.f32s(&[c[0], c[1], c[2], c[3]]));

    let (transform, scale) = (recorded(i, mat44), recorded(i, vec3));
    put_box(o, shape.get_world_space_bounds(transform, scale));
    let any_scale = recorded(i, vec3);
    o.bool(shape.is_valid_scale(scale));
    o.bool(shape.is_valid_scale(any_scale));
    put(o, shape.make_scale_valid(any_scale));

    for _ in 0..4 {
        let (origin, direction) = (recorded(i, vec3), vec3(i));
        let ray = RayCast { origin: origin - Vec3::new(0.0, 4.0, 0.0), direction: Vec3::new(0.0, 8.0, 0.0) };
        let mut hit = RayCastResult::default();
        if !shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit) {
            continue;
        }
        let id = hit.sub_shape_id2;
        o.u32(id.get_value());
        put(o, shape.get_surface_normal(id, origin));
        o.u32s(&[mesh.get_material_index(id) as u32, material_index(&settings, &shape.get_material(id))]);
        if settings.per_triangle_user_data {
            o.u32(mesh.get_triangle_user_data(id));
        } else {
            assert_eq!(mesh.get_triangle_user_data(id), 0);
        }
        let mut face = Face::default();
        shape.get_supporting_face(id, direction, scale, transform, &mut face);
        face.iter().for_each(|&v| put(o, v));
    }

    let (rotation, position, extent) = (quat(i), vec3(i), recorded(i, vec3));
    let mut context = shape.get_triangles_start(&AABox::new(-extent, extent), position, rotation, scale);
    let max_triangles = i.u32() as usize;
    loop {
        let mut vertices = [Float3::default(); 3 * 40];
        let mut materials: [PhysicsMaterialRef; 40] = from_fn(|_| default_physics_material().clone());
        let count = context.get_triangles_next(max_triangles, &mut vertices, Some(&mut materials));
        let mut words: Vec<_> = vertices[..3 * count].iter().flat_map(|&v| bits(v.into())).collect();
        words.extend(materials[..count].iter().map(|m| material_index(&settings, m)));
        o.u32(count as u32);
        o.u64(hash(&words));
        if count == 0 {
            break;
        }
        put(o, vertices[0].into());
    }
}

/// `sSetCollector` of the oracle.
pub(super) fn set_collector<R, T: CollisionCollectorTraits>(i: &mut In, collector: &mut dyn CollisionCollector<R, T>) {
    let context = TransformedShape { body_id: BodyID::new(i.u32()), ..Default::default() };
    collector.set_context((i.u32() == 0).then_some(&context));
    if i.u32() == 0 {
        collector.reset_early_out_fraction(recorded(i, In::f32));
    }
}

pub(super) fn id(i: &mut In) -> SubShapeIDCreator {
    SubShapeIDCreator::default().push_id(i.u32(), 4)
}

pub(super) fn back_face_mode(i: &mut In) -> EBackFaceMode {
    if i.u32() == 0 { EBackFaceMode::IgnoreBackFaces } else { EBackFaceMode::CollideWithBackFaces }
}

pub(super) struct Filter;

impl ShapeFilter for Filter {
    fn should_collide(&self, _: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        id2 != SubShapeIDCreator::default().push_id(0, 4).get_id()
    }
}

fn rays(i: &mut In, o: &mut Out) {
    let (_, shape) = mesh(i);
    let filter = ShapeFilterArg::new(&Filter);
    for _ in 0..8 {
        let (origin, mut direction) = (recorded(i, vec3), recorded(i, vec3));
        let kind = i.u32();
        if kind < 2 {
            direction = Vec3::new(0.0, if kind == 0 { -2.0 } else { -3.0 } * origin.get_y(), 0.0);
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
        o.u32(all.hits.len() as u32);
        for hit in all.hits {
            o.u32(hit.body_id.get_index_and_sequence_number());
            o.f32(hit.fraction);
            o.u32(hit.sub_shape_id2.get_value());
        }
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
    let ((_, shape), transform, scale) = (mesh(i), recorded(i, mat44), recorded(i, vec3));
    let mut vertices: [_; 8] = from_fn(|v| {
        recorded(i, vec3);
        CollideSoftBodyVertex {
            position: vec3(i),
            inv_mass: i.u32() as f32,
            largest_penetration: recorded(i, In::f32),
            collision_plane: Plane::new(Vec3::axis_x(), v as f32),
            colliding_shape_index: -1,
        }
    });
    shape.collide_soft_body_vertices(transform, scale, &mut vertices, 7);
    for v in vertices {
        put(o, v.collision_plane.get_normal());
        o.f32s(&[v.collision_plane.get_constant(), v.largest_penetration]);
        o.u32(v.colliding_shape_index as u32);
    }
}

pub(super) fn result_words(r: &CollideShapeResult) -> Vec<u32> {
    let mut words = [r.contact_point_on1, r.contact_point_on2, r.penetration_axis].map(bits).concat();
    words.push(r.penetration_depth.to_bits());
    words.extend([
        r.sub_shape_id1.get_value(),
        r.sub_shape_id2.get_value(),
        r.body_id2.get_index_and_sequence_number(),
    ]);
    for face in [&r.shape1_face, &r.shape2_face] {
        words.push(face.len() as u32);
        words.extend(face.iter().flat_map(|&v| bits(v)));
    }
    words
}

pub(super) fn cast_words(hit: &ShapeCastResult) -> Vec<u32> {
    let mut words = result_words(&hit.base);
    words.extend([hit.fraction.to_bits(), hit.is_back_face_hit.into()]);
    words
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
}

pub(super) fn base_settings(i: &mut In) -> CollideSettingsBase {
    CollideSettingsBase {
        active_edge_mode: if i.u32() != 0 {
            EActiveEdgeMode::CollideOnlyWithActive
        } else {
            EActiveEdgeMode::CollideWithAll
        },
        collect_faces_mode: [ECollectFacesMode::CollectFaces, ECollectFacesMode::NoFaces][i.u32() as usize],
        active_edge_movement_direction: recorded(i, vec3),
        ..Default::default()
    }
}

/// `sConvex` of the oracle.
pub(super) fn convex(i: &mut In, is_sphere: bool) -> (Shape, Vec3) {
    let kind = if is_sphere { 0 } else { i.u32() };
    let scale = recorded(i, vec3);
    let shape = match kind {
        0 => SphereShape::new(recorded(i, In::f32), None).unwrap().into(),
        1 => BoxShape::new(recorded(i, vec3), 0.05, None).unwrap().into(),
        2 => {
            let points = (0..6).map(|_| vec3(i)).collect();
            ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create().unwrap()
        }
        _ => TriangleShape::new(recorded(i, vec3), recorded(i, vec3), recorded(i, vec3), 0.0, None).unwrap().into(),
    };
    (shape, scale)
}

fn collide(i: &mut In, o: &mut Out, is_sphere: bool) {
    let ((_, mut shape2), mut scale2) = (mesh(i), recorded(i, vec3));
    let (mut shape1, mut scale1) = convex(i, is_sphere);
    let mut transform2 = recorded(i, mat44);
    recorded(i, mat44);
    recorded(i, vec3);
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
    let ((_, mut shape2), mut scale2) = (mesh(i), recorded(i, vec3));
    let (mut shape1, mut scale1) = convex(i, is_sphere);
    let transform2 = recorded(i, mat44);
    recorded(i, mat44);
    recorded(i, vec3);
    recorded(i, vec3);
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

struct OneLayer;

impl BroadPhaseLayerInterface for OneLayer {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

fn internal_edges(i: &mut In, o: &mut Out) {
    let gap = recorded(i, In::f32);
    let mut vertices = Vec::new();
    for (min_x, max_x) in [(-1.0, 0.0 - gap), (0.0, 1.0 - gap)] {
        vertices
            .extend([(min_x, -1.0), (min_x, 1.0), (max_x, 1.0), (max_x, -1.0)].map(|(x, z)| Float3::new(x, 0.0, z)));
    }
    let [a, b] = if gap == 0.0 { [3, 2] } else { [4, 5] };
    let triangles = [[0, 1, 2], [0, 2, 3], [a, b, 6], [a, 6, 7]].map(|[a, b, c]| IndexedTriangle::new(a, b, c, 0, 0));
    let mesh = MeshShapeSettings::from_indexed(vertices, triangles.into(), Vec::new()).create().unwrap();

    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1,
        num_body_mutexes: 0,
        max_body_pairs: 1,
        max_contact_constraints: 1,
        broad_phase_layer_interface: Arc::new(OneLayer),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let body = BodyCreationSettings::new(mesh, RVec3::zero(), Quat::identity(), EMotionType::Static, ObjectLayer(0));
    system.get_body_interface().create_and_add_body(&body, EActivation::DontActivate).unwrap();

    let shape: Shape = if i.u32() == 0 {
        SphereShape::new(0.5, None).unwrap().into()
    } else {
        BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None).unwrap().into()
    };
    let transform = RMat44::from(Mat44::translation(recorded(i, vec3)));
    let settings = CollideShapeSettings {
        base: base_settings(i),
        internal_edge_removal_vertex_tolerance_sq: recorded(i, In::f32),
        ..Default::default()
    };
    let (query, one, zero, filter) =
        (system.get_narrow_phase_query(), Vec3::one(), RVec3::zero(), ShapeFilterArg::default());
    for remove in [false, true] {
        let mut all = AllHitCollisionCollector::default();
        if remove {
            query.collide_shape_with_internal_edge_removal(
                &shape,
                one,
                transform,
                &settings,
                zero,
                &mut all,
                &(),
                &(),
                &(),
                filter,
            );
        } else {
            query.collide_shape(&shape, one, transform, &settings, zero, &mut all, &(), &(), &(), filter);
        }
        o.u32(all.hits.len() as u32);
        all.hits.iter().for_each(|hit| put_result(o, hit));
    }
}

#[test]
fn mesh_shape() {
    let g = Golden::load("phys.mesh");
    g.check("create", create);
    g.check("queries", queries);
    g.check("rays", rays);
    g.check("soft_body", soft_body);
    g.check("collide_convex", |i, o| collide(i, o, false));
    g.check("collide_sphere", |i, o| collide(i, o, true));
    g.check("cast_convex", |i, o| cast(i, o, false));
    g.check("cast_sphere", |i, o| cast(i, o, true));
    g.check("internal_edges", internal_edges);
}
