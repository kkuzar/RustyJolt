// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use rustyjolt_geometry::{AABox, Triangle};
use rustyjolt_math::Vec3;

// CPP: ShapeTests::TestSaveMeshShape
#[test]
fn save_mesh_shape() {
    // Create an n x n grid of triangles
    const N: usize = 10;
    const S: f32 = 0.1;
    let mut triangles = Vec::new();
    for z in 0..N {
        for x in 0..N {
            let [x, z] = [x, z].map(|v| S * v as f32 - S * N as f32 / 2.0);
            let v = Vec3::new(x, 0.0, z);
            let (v_z, v_xz) = (Vec3::new(x, 0.0, z + S), Vec3::new(x + S, 0.0, z + S));
            triangles.push(Triangle::new(v, v_z, v_xz, 0, 0));
            triangles.push(Triangle::new(v, v_xz, Vec3::new(x + S, 0.0, z), 0, 0));
        }
    }
    let shape = MeshShapeSettings::new(&triangles, Vec::new()).create().unwrap();

    // Calculate expected bounds
    let mut expected_bounds = AABox::default();
    triangles.iter().flat_map(|t| t.v).for_each(|v| expected_bounds.encapsulate(Vec3::from(v)));

    // Write mesh to stream and read it back
    let mut data = Vec::new();
    shape.save_binary_state(&mut data).unwrap();
    let shape = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();
    assert_eq!(shape.get_sub_type(), EShapeSubType::Mesh);

    // Test if it contains the same amount of triangles
    assert_eq!(shape.get_stats().num_triangles as usize, triangles.len());

    // Check bounding box
    assert_eq!(shape.get_local_bounds(), expected_bounds);

    // Check if we can hit it with a ray, in the center of a triangle
    let ray = RayCast { origin: Vec3::new(0.5 * S, 1.0, 0.25 * S), direction: Vec3::new(0.0, -2.0, 0.0) };
    let mut hit = RayCastResult::default();
    assert!(shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit));
    assert_eq!(hit.fraction, 0.5);
    assert_eq!(shape.get_surface_normal(hit.sub_shape_id2, ray.get_point_on_ray(hit.fraction)), Vec3::axis_y());
}
