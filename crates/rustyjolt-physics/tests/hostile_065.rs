// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings and saved meshes that are wrong, or that someone made to do harm.

use rustyjolt_geometry::{AABox, IndexedTriangle};
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;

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

/// The triangle is large enough, but two of its vertices are equal in the quantized space.
#[test]
fn sanitize_removes_a_triangle_that_the_compression_makes_degenerate() {
    let mut settings = settings();
    settings
        .triangle_vertices
        .extend([(4000.0, 4000.0), (0.0, 0.0), (0.0, 0.0005)].map(|(x, z)| Float3::new(x, 0.0, z)));
    settings.indexed_triangles.push(IndexedTriangle::new(25, 26, 27, 0, 0));
    assert_eq!(settings.create().unwrap_err().to_string(), "Triangle 32 is degenerate!");
    settings.sanitize();
    assert_eq!(settings.indexed_triangles.len(), 32);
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

/// An ID of another shape or of an old one. A debug build asserts when bits are left, as C++, so these IDs have none.
#[test]
fn a_wrong_id_gives_the_default() {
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
