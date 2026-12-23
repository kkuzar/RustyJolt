// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use rustyjolt_geometry::{AABox, Triangle};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_testkit::Random;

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

// CPP: ShapeTests::TestMeshShapePerTriangleUserData
#[test]
fn mesh_shape_per_triangle_user_data() {
    let mut random = Random::default();

    // A regular grid of triangles, in 2 lists
    let mut triangles = [Vec::new(), Vec::new()];
    for x in 0..20u32 {
        for z in 0..20u32 {
            let [x1, z1] = [x, z].map(|v| 10.0 * v as f32);
            let [v1, v2] = [Vec3::new(x1, 0.0, z1), Vec3::new(x1 + 10.0, 0.0, z1)];
            let [v3, v4] = [Vec3::new(x1, 0.0, z1 + 10.0), Vec3::new(x1 + 10.0, 0.0, z1 + 10.0)];
            let user_data = (x << 16) + z;
            triangles[random.bits() as usize & 1].push(Triangle::new(v1, v3, v4, 0, user_data));
            triangles[random.bits() as usize & 1].push(Triangle::new(v1, v4, v2, 0, user_data | 0x8000_0000));
        }
    }

    // A compound with 2 meshes, each with its triangles in a random order
    let mut compound_settings = StaticCompoundShapeSettings::default();
    for t in &mut triangles {
        // C++ uses `std::shuffle`, whose order differs between standard libraries. The checks do not depend on it.
        for i in (1..t.len()).rev() {
            t.swap(i, random.bits() as usize % (i + 1));
        }
        let mut mesh_settings = MeshShapeSettings::new(t, Vec::new());
        mesh_settings.per_triangle_user_data = true;
        let mesh = mesh_settings.create().unwrap();
        compound_settings.base.add_shape(Vec3::zero(), Quat::identity(), mesh, 0);
    }
    let compound = compound_settings.create().unwrap();

    // Collide the compound with a box to get all triangles back
    let cube = BoxShape::new(Vec3::replicate(100.0), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
    let mut settings = CollideShapeSettings::default();
    settings.base.collect_faces_mode = ECollectFacesMode::CollectFaces;
    CollisionDispatch::collide_shape_vs_shape(
        &cube,
        &compound,
        Vec3::one(),
        Vec3::one(),
        &Mat44::translation(Vec3::new(100.0, 0.0, 100.0)),
        &Mat44::identity(),
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &settings,
        &mut collector,
        ShapeFilterArg::default(),
    );
    assert_eq!(collector.hits.len(), triangles[0].len() + triangles[1].len());
    for r in &collector.hits {
        // The average vertex
        let mut avg = Vec3::zero();
        for v in r.shape2_face.iter() {
            avg += *v;
        }

        // The expected user data
        avg /= 30.0;
        let [x, z] = [avg.get_x() as u32, avg.get_z() as u32];
        let mut expected_user_data = (x << 16) + z;
        if avg.get_x() - x as f32 > 0.5 {
            expected_user_data |= 0x8000_0000;
        }

        // The user data of the triangle that was hit, in the mesh that was hit
        let (shape, remainder) = compound.get_leaf_shape(r.sub_shape_id2).unwrap();
        let Shape::Mesh(mesh) = &shape else { panic!("not a mesh") };
        assert_eq!(mesh.get_triangle_user_data(remainder), expected_user_data);
    }
}
