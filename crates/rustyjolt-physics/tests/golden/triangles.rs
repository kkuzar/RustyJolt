// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysTriangles.cpp`.

use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_physics::{Face, *};
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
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

/// `sVertices` of the oracle.
fn vertices(i: &mut In) -> [Vec3; 3] {
    let v0 = recorded(i, vec3);
    match i.u32() {
        0 => [v0; 3],
        1 => {
            let v1 = recorded(i, vec3);
            [v0, v1, 0.5 * (v0 + v1)]
        }
        _ => [v0, recorded(i, vec3), recorded(i, vec3)],
    }
}

fn triangle(i: &mut In, convex_radius: f32) -> Shape {
    let [v1, v2, v3] = vertices(i);
    TriangleShape::new(v1, v2, v3, convex_radius, None).unwrap().into()
}

/// `sConvex` of the oracle.
fn convex(i: &mut In) -> (Shape, Vec3) {
    let (kind, radius, scale) = (i.u32(), recorded(i, In::f32), recorded(i, vec3));
    let shape = match kind {
        0 => SphereShape::new(radius + 0.5, None).unwrap().into(),
        1 => BoxShape::new(vec3(i), radius, None).unwrap().into(),
        _ => triangle(i, radius),
    };
    (shape, scale)
}

fn id(i: &mut In) -> SubShapeIDCreator {
    SubShapeIDCreator::default().push_id(i.u32(), 4)
}

fn back_face_mode(i: &mut In) -> EBackFaceMode {
    if i.u32() == 0 { EBackFaceMode::IgnoreBackFaces } else { EBackFaceMode::CollideWithBackFaces }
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

const FRACTIONS: [f32; 4] = [0.0, 0.25, 0.5, -0.1];
const DEPTHS: [f32; 4] = [-0.25, 0.0, 0.1, -1.0];

struct Filter;

impl ShapeFilter for Filter {
    fn should_collide(&self, _: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        id2 != SubShapeIDCreator::default().push_id(0, 4).get_id()
    }
}

fn queries(i: &mut In, o: &mut Out) {
    let radius = recorded(i, In::f32);
    let shape = triangle(i, radius);
    let scale = recorded(i, vec3);
    put_box(o, shape.get_local_bounds());
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.f32(shape.get_inner_radius());
    o.f32(shape.get_volume());
    o.u32(shape.get_stats().num_triangles);
    let mass = shape.get_mass_properties();
    o.f32(mass.mass);
    (0..4).map(|c| mass.inertia.get_column4(c)).for_each(|c| o.f32s(&[c[0], c[1], c[2], c[3]]));
    put(o, shape.get_surface_normal(SubShapeID::default(), recorded(i, vec3)));

    let transform = recorded(i, mat44);
    put_box(o, shape.get_world_space_bounds(transform, scale));

    let any_scale = recorded(i, vec3);
    o.bool(shape.is_valid_scale(scale));
    o.bool(shape.is_valid_scale(any_scale));
    put(o, shape.make_scale_valid(any_scale));

    let mut face = Face::default();
    shape.get_supporting_face(SubShapeID::default(), recorded(i, vec3), scale, transform, &mut face);
    put_face(o, &face);

    for mode in [ESupportMode::ExcludeConvexRadius, ESupportMode::IncludeConvexRadius, ESupportMode::Default] {
        let mut buffer = SupportBuffer::default();
        let support = shape.get_support_function(mode, &mut buffer, scale).unwrap();
        o.f32(support.get_convex_radius());
        (0..3).for_each(|_| put(o, support.get_support(recorded(i, vec3))));
    }

    let volume = shape.get_submerged_volume(transform, scale, &Plane::new(vec3(i), 0.5));
    o.f32s(&[volume.total_volume, volume.submerged_volume]);
    put(o, volume.center_of_buoyancy);

    let [x, y, z, w] = i.f32s();
    let (rotation, position) = (Vec4::new(x, y, z, w).into(), vec3(i));
    let mut context = shape.get_triangles_start(&AABox::biggest(), position, rotation, scale);
    let mut triangles = [Float3::new(0.0, 0.0, 0.0); 96];
    o.u32(context.get_triangles_next(32, &mut triangles, None) as u32);
    triangles[..3].iter().for_each(|&v| put(o, v.into()));
    o.u32(context.get_triangles_next(32, &mut triangles, None) as u32);
}

fn rays(i: &mut In, o: &mut Out) {
    let radius = recorded(i, In::f32);
    let shape = triangle(i, radius);
    let [v1, v2, v3] = shape.as_triangle().unwrap().get_vertices();
    let center = (v1 + v2 + v3) / 3.0;
    for _ in 0..6 {
        let origin = recorded(i, vec3);
        let end = if i.u32() == 0 { recorded(i, vec3) } else { 2.0 * center - origin };
        let (ray, id) = (RayCast { origin, direction: end - origin }, id(i));
        let mut hit = RayCastResult { fraction: recorded(i, In::f32), ..Default::default() };
        o.bool(shape.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let settings = RayCastSettings { back_face_mode_triangles: back_face_mode(i), ..Default::default() };
        let mut all = AllHitCollisionCollector::default();
        set_collector(i, &mut all, FRACTIONS);
        shape.cast_ray_all(&ray, &settings, id, &mut all, ShapeFilterArg::new(&Filter));
        o.u32(all.hits.len() as u32);
        for hit in all.hits {
            o.u32(hit.body_id.get_index_and_sequence_number());
            o.f32(hit.fraction);
            o.u32(hit.sub_shape_id2.get_value());
        }

        let mut points = AllHitCollisionCollector::default();
        shape.collide_point(center, id, &mut points, ShapeFilterArg::default());
        o.u32(points.hits.len() as u32);
    }
}

fn soft_body_vertices(i: &mut In) -> [CollideSoftBodyVertex; 8] {
    from_fn(|v| CollideSoftBodyVertex {
        position: recorded(i, vec3),
        inv_mass: i.u32() as f32,
        largest_penetration: recorded(i, In::f32),
        collision_plane: Plane::new(Vec3::axis_x(), v as f32),
        colliding_shape_index: -1,
    })
}

fn put_soft_body_vertices(o: &mut Out, vertices: &[CollideSoftBodyVertex]) {
    for v in vertices {
        put(o, v.collision_plane.get_normal());
        o.f32(v.collision_plane.get_constant());
        o.f32(v.largest_penetration);
        o.u32(v.colliding_shape_index as u32);
    }
}

fn create(i: &mut In, o: &mut Out) {
    let [v1, v2, v3] = vertices(i);
    let mut settings = TriangleShapeSettings::new(v1, v2, v3, recorded(i, In::f32), None);
    settings.base.base.user_data = i.u32().into();
    settings.base.density = i.f32();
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
}

#[test]
fn triangle_shape() {
    let g = Golden::load("phys.triangle");
    g.check("queries", queries);
    g.check("rays", rays);
    g.check("soft_body", |i, o| {
        let shape = triangle(i, 0.0);
        let (scale, transform, mut vertices) = (recorded(i, vec3), recorded(i, mat44), soft_body_vertices(i));
        shape.collide_soft_body_vertices(transform, scale, &mut vertices, 7);
        put_soft_body_vertices(o, &vertices);
    });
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

fn settings_base(i: &mut In) -> CollideSettingsBase {
    let mut settings = CollideSettingsBase {
        active_edge_mode: if i.u32() != 0 {
            EActiveEdgeMode::CollideOnlyWithActive
        } else {
            EActiveEdgeMode::CollideWithAll
        },
        collect_faces_mode: [ECollectFacesMode::CollectFaces, ECollectFacesMode::NoFaces][i.u32() as usize],
        active_edge_movement_direction: recorded(i, vec3),
        ..Default::default()
    };
    if i.u32() == 0 {
        settings.collision_tolerance = 0.05;
        settings.penetration_tolerance = 1.0e-2;
    }
    settings
}

fn collide_settings(i: &mut In) -> CollideShapeSettings {
    CollideShapeSettings {
        base: settings_base(i),
        back_face_mode: back_face_mode(i),
        max_separation_distance: recorded(i, In::f32),
        ..Default::default()
    }
}

fn cast_settings(i: &mut In) -> ShapeCastSettings {
    ShapeCastSettings {
        base: settings_base(i),
        back_face_mode_triangles: back_face_mode(i),
        back_face_mode_convex: back_face_mode(i),
        use_shrunken_shape_and_convex_radius: i.u32() != 0,
        return_deepest_point: i.u32() != 0,
        extra_convex_radius: recorded(i, In::f32),
        ..Default::default()
    }
}

fn shape_cast<'a>(i: &mut In, shape: &'a Shape, scale: Vec3) -> ShapeCast<'a> {
    let mut start = recorded(i, mat44);
    let direction = 2.0 * recorded(i, vec3);
    if i.u32() != 0 {
        start.set_translation(start.get_translation() - direction);
    }
    ShapeCast::new(shape, scale, start, direction)
}

/// Calls the function of a collider with each triangle.
fn for_triangles(i: &mut In, mut function: impl FnMut(Vec3, Vec3, Vec3, u8, SubShapeID)) {
    for _ in 0..8 {
        let [v0, v1, v2] = vertices(i);
        function(v0, v1, v2, i.u32() as u8, id(i).get_id());
    }
}

/// `sWithCollectors` of the oracle.
fn with_collectors<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
    i: &mut In,
    o: &mut Out,
    early_out: [f32; 4],
    put_hit: fn(&mut Out, &R),
    mut function: impl FnMut(&mut In, &mut dyn CollisionCollector<R, T>),
) {
    let mut all = AllHitCollisionCollector::default();
    set_collector(i, &mut all, early_out);
    function(i, &mut all);
    o.u32(all.hits.len() as u32);
    all.hits.iter().for_each(|hit| put_hit(o, hit));

    let mut closest = ClosestHitCollisionCollector::default();
    function(i, &mut closest);
    o.bool(closest.had_hit());
    o.f32(closest.get_early_out_fraction());
    closest.hit.iter().for_each(|hit| put_hit(o, hit));
}

fn collide_triangles(i: &mut In, o: &mut Out, is_sphere: bool) {
    let ((shape, scale1), scale2) = (convex(i), recorded(i, vec3));
    let transform1 = recorded(i, mat44);
    let transform2 = transform1 * recorded(i, mat44);
    let (settings, id1) = (collide_settings(i), id(i).get_id());
    with_collectors(i, o, DEPTHS, put_hit, |i, collector| {
        let mut buffers = Default::default();
        if is_sphere {
            let shape = shape.as_sphere().unwrap();
            let mut c =
                CollideSphereVsTriangles::new(shape, scale1, scale2, transform1, transform2, id1, &settings, collector);
            for_triangles(i, |v0, v1, v2, edges, id2| c.collide(v0, v1, v2, edges, id2));
        } else {
            let mut c = CollideConvexVsTriangles::new(
                &shape,
                scale1,
                scale2,
                transform1,
                transform2,
                id1,
                &settings,
                collector,
                &mut buffers,
            );
            for_triangles(i, |v0, v1, v2, edges, id2| c.collide(v0, v1, v2, edges, id2));
        }
    });
}

fn cast_triangles(i: &mut In, o: &mut Out, is_sphere: bool) {
    let ((shape, scale1), scale2, transform2) = (convex(i), recorded(i, vec3), recorded(i, mat44));
    let cast = shape_cast(i, &shape, scale1);
    let (settings, id1) = (cast_settings(i), id(i));
    with_collectors(i, o, FRACTIONS, put_cast_hit, |i, collector| {
        let mut buffer = SupportBuffer::default();
        if is_sphere {
            let sphere = shape.as_sphere().unwrap();
            let mut c = CastSphereVsTriangles::new(sphere, &cast, &settings, scale2, transform2, id1, collector);
            for_triangles(i, |v0, v1, v2, edges, id2| c.cast(v0, v1, v2, edges, id2));
        } else {
            let mut c = CastConvexVsTriangles::new(&cast, &settings, scale2, transform2, id1, collector, &mut buffer);
            for_triangles(i, |v0, v1, v2, edges, id2| c.cast(v0, v1, v2, edges, id2));
        }
    });
}

/// `Features` of the oracle.
fn features(i: &mut In) -> [Vec3; 3] {
    i.u32();
    from_fn(|_| vec3(i))
}

/// The settings of the directed cases.
fn feature_settings() -> CollideShapeSettings {
    let base = CollideSettingsBase { active_edge_mode: EActiveEdgeMode::CollideOnlyWithActive, ..Default::default() };
    CollideShapeSettings { base, back_face_mode: EBackFaceMode::CollideWithBackFaces, ..Default::default() }
}

fn active_edges(i: &mut In, o: &mut Out) {
    let ([v0, v1, v2], one) = (features(i), Vec3::one());
    let (sphere, settings) = (SphereShape::new(1.0, None).unwrap(), feature_settings());
    recorded(i, In::f32);
    for _ in 0..6 {
        let (center, _) = (Mat44::translation(vec3(i)), vec3(i));
        for edges in 1..8 {
            let mut c = ClosestHitCollisionCollector::default();
            CollideSphereVsTriangles::new(
                &sphere,
                one,
                one,
                center,
                Mat44::identity(),
                SubShapeID::default(),
                &settings,
                &mut c,
            )
            .collide(v0, v1, v2, edges, SubShapeID::default());
            put(o, c.hit.unwrap().penetration_axis);
        }
    }
}

/// `sTwice` of the oracle.
fn twice<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
    o: &mut Out,
    base: fn(&R) -> &CollideShapeResult,
    mut function: impl FnMut(&mut dyn CollisionCollector<R, T>),
) {
    let (mut first, mut second) = (ClosestHitCollisionCollector::default(), ClosestHitCollisionCollector::default());
    function(&mut first);
    o.bool(first.had_hit());
    let Some(hit) = first.hit else { return };
    put(o, base(&hit).penetration_axis);
    o.f32s(&[base(&hit).penetration_depth, hit.get_early_out_fraction()]);
    second.reset_early_out_fraction(hit.get_early_out_fraction());
    function(&mut second);
    o.bool(second.had_hit());
}

fn exact(i: &mut In, o: &mut Out) {
    let ([v0, v1, v2], one, identity) = (features(i), Vec3::one(), Mat44::identity());
    let triangle = TriangleShape::new(v0, v1, v2, 0.0, None).unwrap().into();
    let shapes: [Shape; 2] =
        [SphereShape::new(1.0, None).unwrap().into(), BoxShape::new(Vec3::replicate(0.75), 0.0, None).unwrap().into()];
    let settings = feature_settings();
    let cast_settings = ShapeCastSettings {
        back_face_mode_triangles: EBackFaceMode::CollideWithBackFaces,
        back_face_mode_convex: EBackFaceMode::CollideWithBackFaces,
        return_deepest_point: true,
        ..Default::default()
    };
    let (id, sub_id, filter) = (SubShapeIDCreator::default(), SubShapeID::default(), ShapeFilterArg::default());
    for _ in 0..4 {
        i.u32s::<2>();
        let (center, out, edges) = (vec3(i), vec3(i), i.u32() as u8);
        let start = if i.u32() == 0 { 0.0 } else { 4.0 };
        let transform = Mat44::translation(center);
        for shape in &shapes {
            twice(
                o,
                |hit| hit,
                |c| {
                    if let Some(sphere) = shape.as_sphere() {
                        CollideSphereVsTriangles::new(sphere, one, one, transform, identity, sub_id, &settings, c)
                            .collide(v0, v1, v2, edges, sub_id);
                    } else {
                        let mut b = Default::default();
                        CollideConvexVsTriangles::new(
                            shape, one, one, transform, identity, sub_id, &settings, c, &mut b,
                        )
                        .collide(v0, v1, v2, edges, sub_id);
                    }
                },
            );
            twice(
                o,
                |hit| hit,
                |c| {
                    CollisionDispatch::collide_shape_vs_shape(
                        shape, &triangle, one, one, &transform, &identity, id, id, &settings, c, filter,
                    );
                },
            );

            let cast = ShapeCast::new(shape, one, Mat44::translation(center + start * out), -8.0 * out);
            twice(
                o,
                |hit: &ShapeCastResult| &hit.base,
                |c| {
                    if let Some(sphere) = shape.as_sphere() {
                        CastSphereVsTriangles::new(sphere, &cast, &cast_settings, one, identity, id, c)
                            .cast(v0, v1, v2, edges, sub_id);
                    } else {
                        let mut b = SupportBuffer::default();
                        CastConvexVsTriangles::new(&cast, &cast_settings, one, identity, id, c, &mut b)
                            .cast(v0, v1, v2, edges, sub_id);
                    }
                },
            );
            twice(
                o,
                |hit: &ShapeCastResult| &hit.base,
                |c| {
                    CollisionDispatch::cast_shape_vs_shape_local_space(
                        &cast,
                        &cast_settings,
                        &triangle,
                        one,
                        filter,
                        &identity,
                        id,
                        id,
                        c,
                    );
                },
            );
        }
    }
}

fn cast_far(i: &mut In, o: &mut Out) {
    i.u32s::<3>();
    let [v0, v1, v2] = from_fn(|_| vec3(i));
    i.u32();
    let shape = SphereShape::new(1.0e-5, None).unwrap().into();
    let cast = ShapeCast::new(&shape, Vec3::one(), Mat44::identity(), vec3(i));
    let settings =
        ShapeCastSettings { back_face_mode_triangles: EBackFaceMode::CollideWithBackFaces, ..Default::default() };
    twice(
        o,
        |hit: &ShapeCastResult| &hit.base,
        |c| {
            let (sphere, id) = (shape.as_sphere().unwrap(), SubShapeIDCreator::default());
            CastSphereVsTriangles::new(sphere, &cast, &settings, Vec3::one(), Mat44::identity(), id, c).cast(
                v0,
                v1,
                v2,
                0b111,
                SubShapeID::default(),
            );
        },
    );
}

fn thickness(i: &mut In, o: &mut Out) {
    let ([v0, v1, v2], mut vertices) = (features(i), soft_body_vertices(i));
    for v in &mut vertices {
        (v.position, v.inv_mass, v.largest_penetration) = (vec3(i), 1.0, -f32::MAX);
        vec3(i);
    }
    let shape: Shape = TriangleShape::new(v0, v1, v2, 0.0, None).unwrap().into();
    shape.collide_soft_body_vertices(Mat44::identity(), Vec3::one(), &mut vertices, 7);
    put_soft_body_vertices(o, &vertices);
}

fn dispatch(i: &mut In, o: &mut Out) {
    let (mut shape1, mut scale1) = convex(i);
    let (radius, mut scale2) = (recorded(i, In::f32), recorded(i, vec3));
    let mut shape2 = triangle(i, radius);
    if i.u32() == 0 {
        std::mem::swap(&mut shape1, &mut shape2);
        std::mem::swap(&mut scale1, &mut scale2);
    }
    let transform1 = recorded(i, mat44);
    let transform2 = transform1 * recorded(i, mat44);
    let (id1, id2) = (id(i), id(i));
    let filter = ShapeFilterArg::default();

    let settings = collide_settings(i);
    with_collectors(i, o, DEPTHS, put_hit, |_, collector| {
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

    let cast = shape_cast(i, &shape1, scale1);
    let settings = cast_settings(i);
    with_collectors(i, o, FRACTIONS, put_cast_hit, |_, collector| {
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

#[test]
fn vs_triangles() {
    let g = Golden::load("phys.vs_triangles");
    g.check("collide_convex", |i, o| collide_triangles(i, o, false));
    g.check("collide_sphere", |i, o| collide_triangles(i, o, true));
    g.check("cast_convex", |i, o| cast_triangles(i, o, false));
    g.check("cast_sphere", |i, o| cast_triangles(i, o, true));
    g.check("soft_body", |i, o| {
        let (scale, transform, mut body) = (recorded(i, vec3), recorded(i, mat44), soft_body_vertices(i));
        let mut collider = CollideSoftBodyVerticesVsTriangles::new(transform, scale);
        let triangles: [_; 4] = from_fn(|_| vertices(i));
        for v in &mut body {
            collider.start_vertex(v);
            for [v0, v1, v2] in triangles {
                collider.process_triangle(v0, v1, v2);
            }
            collider.finish_vertex(v, 7);
        }
        put_soft_body_vertices(o, &body);
    });
    g.check("dispatch", dispatch);
    g.check("active_edges", active_edges);
    g.check("exact", exact);
    g.check("cast_far", cast_far);
    g.check("thickness", thickness);
}
