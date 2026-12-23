// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings and saved meshes that are wrong, or that someone made to do harm, and cases that random meshes do not reach.

use rustyjolt_geometry::{AABox, IndexedTriangle, Triangle};
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use std::sync::Arc;

/// A floor of 4 x 4 squares, 3 blocks or more.
fn settings() -> MeshShapeSettings {
    let mut settings = MeshShapeSettings { max_triangles_per_leaf: 4, ..Default::default() };
    for (z, x) in (0..5).flat_map(|z| (0..5).map(move |x| (z, x))) {
        settings.triangle_vertices.push(Float3::new(x as f32, ((x * z) % 3) as f32 * 0.25, z as f32));
    }
    for v in (0..4).flat_map(|z| (0..4).map(move |x| 5 * z + x)) {
        settings.indexed_triangles.push(IndexedTriangle::new(v, v + 5, v + 6, 0, v));
        settings.indexed_triangles.push(IndexedTriangle::new(v, v + 6, v + 1, 0, v));
    }
    settings
}

fn save(settings: &MeshShapeSettings) -> Vec<u8> {
    let mut data = Vec::new();
    settings.create().unwrap().save_binary_state(&mut data).unwrap();
    data
}

fn restore(mut data: &[u8]) -> std::io::Result<Shape> {
    Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut data))
}

fn error(change: impl FnOnce(&mut MeshShapeSettings)) -> String {
    let mut settings = settings();
    change(&mut settings);
    settings.create().unwrap_err().to_string()
}

/// Calls all queries with an ID.
fn query_id(shape: &Shape, id: SubShapeID) {
    let Shape::Mesh(mesh) = shape else { panic!("not a mesh") };
    mesh.get_material_index(id);
    mesh.get_triangle_user_data(id);
    shape.get_material(id);
    shape.get_surface_normal(id, Vec3::zero());
    shape.get_sub_shape_user_data(id);
    shape.get_supporting_face(id, Vec3::one(), Vec3::one(), Mat44::identity(), &mut Face::default());
}

fn query(shape: &Shape) {
    let (one, center, identity) = (Vec3::one(), Vec3::new(2.0, 0.0, 2.0), Mat44::identity());
    let (id, filter) = (SubShapeIDCreator::default(), ShapeFilterArg::default());
    shape.get_local_bounds();
    shape.get_world_space_bounds(identity, one);
    shape.get_stats();

    let ray = RayCast { origin: center + Vec3::axis_y(), direction: Vec3::new(0.1, -2.0, 0.1) };
    let mut hit = RayCastResult::default();
    if shape.cast_ray(&ray, id, &mut hit) {
        query_id(shape, hit.sub_shape_id2);
    }
    shape.cast_ray_all(&ray, &RayCastSettings::default(), id, &mut AllHitCollisionCollector::default(), filter);
    shape.collide_point(center, id, &mut AllHitCollisionCollector::default(), filter);
    let mut vertices = [CollideSoftBodyVertex { position: center, inv_mass: 1.0, ..Default::default() }];
    shape.collide_soft_body_vertices(identity, one, &mut vertices, 0);
    let mut out = [Float3::default(); 96];
    let mut context = shape.get_triangles_start(&AABox::biggest(), Vec3::zero(), Quat::identity(), one);
    while context.get_triangles_next(32, &mut out, None) > 0 {}

    for other in [SphereShape::new(0.5, None).unwrap().into(), BoxShape::new(0.5 * one, 0.05, None).unwrap().into()] {
        for (shape1, shape2) in [(shape, &other), (&other, shape)] {
            CollisionDispatch::collide_shape_vs_shape(
                shape1,
                shape2,
                one,
                one,
                &identity,
                &Mat44::translation(if shape1.ptr_eq(shape) { center } else { -center }),
                id,
                id,
                &CollideShapeSettings::default(),
                &mut AllHitCollisionCollector::default(),
                filter,
            );
        }
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &ShapeCast::new(&other, one, Mat44::translation(ray.origin), ray.direction),
            &ShapeCastSettings::default(),
            shape,
            one,
            filter,
            &identity,
            id,
            id,
            &mut AllHitCollisionCollector::default(),
        );
    }
}

#[test]
fn wrong_settings_are_errors() {
    assert_eq!(error(|s| s.indexed_triangles.clear()), "Need triangles to create a mesh shape!");
    assert_eq!(error(|s| s.triangle_vertices.truncate(24)), "Vertex index 24 is beyond vertex list (size: 24)");
    assert_eq!(error(|s| s.indexed_triangles[3].idx = [7, 7, u32::MAX]).split(' ').next_back(), Some("25)"));
    assert_eq!(error(|s| s.indexed_triangles[3].idx = [7, 7, 8]), "Triangle 3 is degenerate!");
    for value in [f32::NAN, f32::INFINITY, f32::MAX, 1.0e19] {
        // Vertex 24 is only in the last two triangles
        assert_eq!(error(|s| s.triangle_vertices[24].x = value), "Triangle 31 is degenerate!");
    }
    assert_eq!(error(|s| s.active_edge_cos_threshold_angle = f32::NAN), "Invalid active edge threshold");
    assert_eq!(error(|s| s.max_triangles_per_leaf = 0), "Invalid max triangles per leaf");
    assert_eq!(error(|s| s.max_triangles_per_leaf = u32::MAX), "Invalid max triangles per leaf");
    let text = "No materials present, all triangles should have material index 0";
    assert_eq!(error(|s| s.indexed_triangles[9].material_index = u32::MAX), text);
    let text = "Triangle material 4294967295 is beyond material list (size: 1)";
    let change = |s: &mut MeshShapeSettings| {
        s.materials = vec![None];
        s.indexed_triangles[9].material_index = u32::MAX;
    };
    assert_eq!(error(change), text);
}

/// [`MeshShapeSettings::sanitize`] keeps a triangle with a wrong index for the error, and removes one that is not finite.
#[test]
fn sanitize_does_not_hide_a_wrong_index() {
    let MeshShapeSettings { mut triangle_vertices, indexed_triangles, .. } = settings();
    triangle_vertices[0].y = f32::NAN;
    triangle_vertices.pop();
    let settings = MeshShapeSettings::from_indexed(triangle_vertices, indexed_triangles, Vec::new());
    assert!(settings.indexed_triangles.iter().any(|t| t.idx.contains(&24)));
    assert!(settings.create().unwrap_err().to_string().starts_with("Vertex index 24 is beyond"));
}

/// Three different points on a line, and a triangle that is large enough but has two equal vertices after the compression.
#[test]
fn degenerate_triangles_are_removed_or_errors() {
    for triangle in [[(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)], [(4000.0, 4000.0), (0.0, 0.0), (0.0, 0.0005)]] {
        let mut settings = settings();
        settings.triangle_vertices.extend(triangle.map(|(x, z)| Float3::new(x, 0.0, z)));
        settings.indexed_triangles.push(IndexedTriangle::new(25, 26, 27, 0, 0));
        assert_eq!(settings.create().unwrap_err().to_string(), "Triangle 32 is degenerate!");
        settings.sanitize();
        assert_eq!(settings.indexed_triangles.len(), 32);
    }
}

#[test]
fn the_defaults_are_those_of_cpp() {
    assert_eq!(MeshShapeSettings::default().active_edge_cos_threshold_angle, 0.996195);
    for (distance, num_vertices) in [(0.99e-4, 4), (1.01e-4, 5)] {
        let v = [(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (distance, 0.0), (1.0, 0.0)].map(|(x, z)| Float3::new(x, 0.0, z));
        let triangles =
            [[0, 1, 2], [3, 2, 4]].map(|t| Triangle { v: t.map(|i| v[i]), material_index: 0, user_data: 0 });
        assert_eq!(MeshShapeSettings::new(&triangles, Vec::new()).triangle_vertices.len(), num_vertices);
    }
}

/// The largest number of materials, one for each triangle. The materials are not in the binary state.
#[test]
fn each_triangle_has_its_material_also_after_a_restore() {
    let mut settings = settings();
    settings.materials = (0..32).map(|_| Some(Arc::new(PhysicsMaterialSimple::default()) as _)).collect();
    settings.indexed_triangles.iter_mut().zip(0..).for_each(|(t, m)| t.material_index = m);
    let shape = settings.create().unwrap();
    let mut restored = restore(&save(&settings)).unwrap();
    restored.restore_material_state(&shape.save_material_state()).unwrap();
    for (t, material) in settings.materials.iter().enumerate() {
        let (x, z) = ((t / 2 % 4) as f32, (t / 8) as f32);
        let (x, z) = if t % 2 == 0 { (x + 0.3, z + 0.6) } else { (x + 0.6, z + 0.3) };
        let ray = RayCast { origin: Vec3::new(x, 1.0, z), direction: Vec3::new(0.0, -2.0, 0.0) };
        let mut hit = RayCastResult::default();
        assert!(restored.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit));
        for shape in [&shape, &restored] {
            assert!(Arc::ptr_eq(&shape.get_material(hit.sub_shape_id2), material.as_ref().unwrap()), "{t}");
        }
    }
}

/// Casts a shape from a height above a flat floor, and gives the penetration depth.
fn cast(shape: &Shape, height: f32, direction: Vec3, extra_convex_radius: f32, early_out_fraction: f32) -> Option<f32> {
    let mut floor = settings();
    floor.triangle_vertices.iter_mut().for_each(|v| v.y = 0.0);
    let (floor, one, start) = (floor.create().unwrap(), Vec3::one(), Mat44::translation(Vec3::new(2.2, height, 2.1)));
    let mut collector = ClosestHitCollisionCollector::default();
    collector.reset_early_out_fraction(early_out_fraction);
    CollisionDispatch::cast_shape_vs_shape_local_space(
        &ShapeCast::new(shape, one, start, direction),
        &ShapeCastSettings { extra_convex_radius, return_deepest_point: true, ..Default::default() },
        &floor,
        one,
        ShapeFilterArg::default(),
        &Mat44::identity(),
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &mut collector,
    );
    collector.hit.map(|hit: ShapeCastResult| hit.base.penetration_depth)
}

#[test]
fn casts_use_the_extra_radius_and_find_deeper_hits_than_the_early_out() {
    let cube: Shape = BoxShape::new(Vec3::replicate(0.5), 0.05, None).unwrap().into();
    let sphere: Shape = SphereShape::new(0.5, None).unwrap().into();
    // The cube is 0.4 above the floor
    let to_the_side = Vec3::new(0.5, 0.0, 0.0);
    assert_eq!(cast(&cube, 0.9, to_the_side, 0.3, 2.0), None);
    assert!(cast(&cube, 0.9, to_the_side, 0.5, 2.0).is_some());
    // The shapes start 0.3 deep, so they reached the nodes at a fraction of -0.01, which is not less than the early out
    let down = Vec3::new(0.0, -30.0, 0.0);
    for shape in [&cube, &sphere] {
        assert!((cast(shape, 0.2, down, 0.0, -0.1).unwrap() - 0.3).abs() < 1.0e-3);
        assert_eq!(cast(shape, 0.2, down, 0.0, -0.4), None);
    }
    // The bounds are far below the position
    let [v1, v2, v3] = [(0.0, 0.0), (0.0, 0.3), (0.3, 0.0)].map(|(x, z)| Vec3::new(x, -40.0, z));
    let triangle = TriangleShape::new(v1, v2, v3, 0.0, None).unwrap().into();
    assert!(cast(&triangle, 40.5, down, 0.0, 1.0).is_some());
}

/// The bounds of the nodes have no size on one axis.
#[test]
fn the_triangles_of_a_flat_mesh_are_counted() {
    for flat in 0..3 {
        let mut settings = settings();
        for v in &mut settings.triangle_vertices {
            let mut a = [0.0; 3];
            (a[(flat + 1) % 3], a[(flat + 2) % 3]) = (v.x, v.z);
            *v = Float3::new(a[0], a[1], a[2]);
        }
        assert_eq!(settings.create().unwrap().get_stats().num_triangles, 32);
    }
}

#[test]
fn a_file_that_ends_too_early_is_an_error() {
    let data = save(&settings());
    query(&restore(&data).unwrap());
    for length in 0..data.len() {
        restore(&data[..length]).map(drop).unwrap_err();
    }
}

#[test]
fn wrong_bytes_give_an_error_or_a_shape_that_answers() {
    let data = save(&MeshShapeSettings { per_triangle_user_data: true, ..settings() });
    for at in 1..data.len() {
        for value in [0, 1, 2, 0x7f, 0x80, 0xff, data[at] ^ 1, data[at] ^ 0x80, data[at].wrapping_add(16)] {
            let mut data = data.clone();
            data[at] = value;
            if let Ok(shape) = restore(&data) {
                query(&shape);
            }
        }
    }
}

/// The length of the tree: also a very large one must not allocate the memory before the data is there.
#[test]
fn a_wrong_length_is_an_error() {
    let data = save(&settings());
    let at = 1 + 8;
    let length = u32::from_le_bytes([data[at], data[at + 1], data[at + 2], data[at + 3]]);
    assert_eq!(length as usize, data.len() - at - 4);
    for wrong in [0, 1, length - 4, length + 1, u32::MAX] {
        let mut data = data.clone();
        data[at..at + 4].copy_from_slice(&wrong.to_le_bytes());
        restore(&data).map(drop).unwrap_err();
    }
}

/// An ID of another shape or of an old one: any result, but no panic. A debug build asserts when bits are left, as C++, so
/// these IDs have none.
#[test]
fn a_wrong_id_gives_any_result() {
    let shape = settings().create().unwrap();
    let bits = shape.get_sub_shape_id_bits_recursive();
    let id = |value| SubShapeIDCreator::default().push_id(value, bits).get_id();
    for value in 0..1 << bits {
        query_id(&shape, id(value));
    }

    let mut hit = RayCastResult::default();
    let ray = RayCast { origin: Vec3::new(2.1, 1.0, 2.2), direction: Vec3::new(0.0, -2.0, 0.0) };
    assert!(shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit));
    assert_ne!(shape.get_surface_normal(hit.sub_shape_id2, Vec3::zero()), Vec3::zero());

    let (last, mut face) = (id((1 << bits) - 1), Face::default());
    shape.get_supporting_face(last, Vec3::one(), Vec3::one(), Mat44::identity(), &mut face);
    assert!(face.is_empty());
    assert_eq!(shape.get_surface_normal(last, Vec3::zero()), Vec3::zero());
}
