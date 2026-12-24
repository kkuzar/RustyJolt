// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Float3, JPH_PI, Mat44, Quat, Vec3, cos, sin};
use rustyjolt_physics::scale_helpers::scale_convex_radius;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use std::sync::Arc;

const HALF_EXTENT: Vec3 = Vec3::new(1.0, 2.0, 3.0);
const SCALES: [Vec3; 3] = [Vec3::one(), Vec3::new(2.0, 3.0, 0.5), Vec3::new(-2.0, 3.0, 0.5)];

fn hull(points: Vec<Vec3>, convex_radius: f32) -> Shape {
    ConvexHullShapeSettings::new(points, convex_radius, None).create().unwrap()
}

fn cube_points() -> [Vec3; 8] {
    std::array::from_fn(|i| Vec3::new([-1.0, 1.0][i & 1], [-1.0, 1.0][i >> 1 & 1], [-1.0, 1.0][i >> 2]))
}

/// Create a convex hull of a box centered around the origin.
fn create_box_hull(half_extent: Vec3, convex_radius: f32) -> Shape {
    hull(cube_points().map(|v| half_extent * v).into(), convex_radius)
}

/// Create a convex hull that approximates a sphere.
fn create_sphere_hull(radius: f32) -> Shape {
    const NUM_THETA: u8 = 8;
    const NUM_PHI: u8 = 12;
    let mut points = vec![Vec3::new(0.0, radius, 0.0), Vec3::new(0.0, -radius, 0.0)];
    for t in 1..NUM_THETA {
        for p in 0..NUM_PHI {
            let theta = JPH_PI * f32::from(t) / f32::from(NUM_THETA);
            let phi = 2.0 * JPH_PI * f32::from(p) / f32::from(NUM_PHI);
            points.push(Vec3::unit_spherical(theta, phi) * radius);
        }
    }
    hull(points, DEFAULT_CONVEX_RADIUS)
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeInvalid
#[test]
fn convex_hull_shape_invalid() {
    let create = |points: &[Vec3], radius| ConvexHullShapeSettings::new(points.into(), radius, None).create();
    let cube = cube_points();

    // Negative convex radius
    assert!(create(&cube, -1.0).is_err());

    // Not enough points to build a hull
    assert!(create(&[Vec3::zero(), Vec3::axis_x()], DEFAULT_CONVEX_RADIUS).is_err());

    // Valid hull
    assert!(create(&cube, DEFAULT_CONVEX_RADIUS).is_ok());
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeSurfaceNormal
#[test]
fn convex_hull_shape_surface_normal() {
    let hull = create_box_hull(HALF_EXTENT, 0.0);
    let normal = |x, y, z| hull.get_surface_normal(SubShapeID::default(), Vec3::new(x, y, z));

    assert_approx!(normal(1.0, 0.5, 0.5), Vec3::axis_x());
    assert_approx!(normal(-1.0, 0.5, 0.5), -Vec3::axis_x());
    assert_approx!(normal(0.5, 2.0, 0.5), Vec3::axis_y());
    assert_approx!(normal(0.5, -2.0, 0.5), -Vec3::axis_y());
    assert_approx!(normal(0.5, 0.5, 3.0), Vec3::axis_z());
    assert_approx!(normal(0.5, 0.5, -3.0), -Vec3::axis_z());
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeSupportFunction
#[test]
fn convex_hull_shape_support_function() {
    use rustyjolt_geometry::Support;
    let direction = Vec3::one();

    for convex_radius in [0.0, 0.05] {
        let hull = create_box_hull(HALF_EXTENT, convex_radius);
        let hull_radius = hull.as_convex_hull().unwrap().get_convex_radius();
        assert_approx!(hull_radius, convex_radius);

        for scale in SCALES {
            let scaled_half_extent = scale.abs() * HALF_EXTENT;
            let scaled_convex_radius = scale_convex_radius(hull_radius, scale);
            let mut buffer = SupportBuffer::default();

            // Including the convex radius we should get the original box
            for mode in [ESupportMode::IncludeConvexRadius, ESupportMode::Default] {
                let support = hull.get_support_function(mode, &mut buffer, scale).unwrap();
                assert_eq!(support.get_convex_radius(), 0.0);
                assert_approx!(support.get_support(direction), scaled_half_extent, 1.0e-5);
                assert_approx!(support.get_support(-direction), -scaled_half_extent, 1.0e-5);
            }

            // Excluding the convex radius we should get a shrunk box + the convex radius
            let support = hull.get_support_function(ESupportMode::ExcludeConvexRadius, &mut buffer, scale).unwrap();
            assert_approx!(support.get_convex_radius(), scaled_convex_radius);
            let shrunk_half_extent = scaled_half_extent - Vec3::replicate(scaled_convex_radius);
            assert_approx!(support.get_support(direction), shrunk_half_extent, 1.0e-5);
            assert_approx!(support.get_support(-direction), -shrunk_half_extent, 1.0e-5);
        }
    }
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeSupportingFace
#[test]
fn convex_hull_shape_supporting_face() {
    let hull = create_box_hull(HALF_EXTENT, 0.0);
    let cube = Shape::from(BoxShape::new(HALF_EXTENT, 0.0, None).unwrap());
    let rotation = Quat::rotation(Vec3::axis_y(), 0.1 * JPH_PI);
    let transform = Mat44::rotation_translation(rotation, Vec3::new(1.0, 2.0, 3.0));

    for scale in SCALES {
        for direction in [
            Vec3::axis_x(),
            -Vec3::axis_x(),
            Vec3::axis_y(),
            -Vec3::axis_y(),
            Vec3::new(0.1, 0.2, 1.0),
            Vec3::new(0.1, 0.2, -1.0),
        ] {
            let [hull_face, box_face] = [&hull, &cube].map(|shape| {
                let mut face = Face::default();
                shape.get_supporting_face(SubShapeID::default(), direction, scale, transform, &mut face);
                face
            });

            // Faces should contain the same vertices
            assert_eq!(hull_face.len(), 4);
            assert_eq!(hull_face.len(), box_face.len());
            assert!(hull_face.iter().all(|v| box_face.iter().any(|&v2| v.is_close(v2, 1.0e-8))));

            // Faces should have the same winding order
            let normal = |face: &Face| (face[1] - face[0]).cross(face[2] - face[0]);
            assert!(normal(&hull_face).dot(normal(&box_face)) > 0.0);
        }
    }
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeSubmergedVolume
#[test]
fn convex_hull_shape_submerged_volume() {
    let hull = create_box_hull(HALF_EXTENT, 0.0);
    let cube = Shape::from(BoxShape::new(HALF_EXTENT, 0.0, None).unwrap());
    let rotation = Quat::rotation(Vec3::axis_z(), 0.1 * JPH_PI);
    let transform = Mat44::rotation_translation(rotation, Vec3::axis_y());

    for scale in SCALES {
        for surface_height in [-10.0, 0.0, 1.0, 2.0, 10.0] {
            let surface = Plane::from_point_and_normal(Vec3::new(0.0, surface_height, 0.0), Vec3::axis_y());
            let [h, b] = [&hull, &cube].map(|shape| shape.get_submerged_volume(transform, scale, &surface));

            assert_approx!(h.total_volume, b.total_volume, 1.0e-5 * b.total_volume);
            assert_approx!(h.submerged_volume, b.submerged_volume, 1.0e-5 * b.total_volume);
            if b.submerged_volume > 0.0 {
                assert_approx!(h.center_of_buoyancy, b.center_of_buoyancy, 1.0e-3);
            }
        }
    }
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeFlatRayCast
#[test]
fn convex_hull_shape_flat_ray_cast() {
    // Create a flat hull in the XZ plane
    let points = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]].map(|[x, z]| Vec3::new(x, 0.0, z));
    let hull = hull(points.into(), 0.0);
    assert_eq!(hull.as_convex_hull().unwrap().get_num_faces(), 2);
    let cast_ray = |origin, direction| {
        let mut hit = RayCastResult::default();
        let ray = RayCast { origin, direction };
        hull.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit).then_some(hit.fraction)
    };

    // Hit from above and below
    for y in [1.0, -1.0] {
        for [x, z] in [[0.0, 0.0], [0.9, 0.0], [-0.9, 0.0], [0.0, 0.9], [0.0, -0.9], [0.9, 0.9], [-0.9, -0.9]] {
            assert_approx!(cast_ray(Vec3::new(x, y, z), Vec3::new(0.0, -2.0 * y, 0.0)).unwrap(), 0.5);
        }
    }

    // Miss because the ray is outside of the polygon
    for [x, z] in [[1.1, 0.0], [-1.1, 0.0], [0.0, 1.1], [0.0, -1.1], [1.1, 1.1], [-1.1, -1.1]] {
        assert_eq!(cast_ray(Vec3::new(x, 1.0, z), Vec3::new(0.0, -2.0, 0.0)), None);
    }

    // Miss because the ray doesn't reach the plane
    assert_eq!(cast_ray(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, -0.5, 0.0)), None);
    assert_eq!(cast_ray(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 2.0, 0.0)), None);

    // Miss because the ray is parallel to the plane
    assert_eq!(cast_ray(Vec3::new(-2.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0)), None);
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeGetTriangles
#[test]
fn convex_hull_shape_get_triangles() {
    for hull in [create_box_hull(HALF_EXTENT, 0.0), create_sphere_hull(2.0)] {
        let stats = hull.get_stats();
        assert!(stats.size_bytes > size_of::<ConvexHullShape>());

        for scale in SCALES {
            let position = Vec3::new(1.0, 2.0, 3.0);
            let rotation = Quat::rotation(Vec3::axis_y(), 0.1 * JPH_PI);
            let mut context = hull.get_triangles_start(&AABox::biggest(), position, rotation, scale);

            let mut total_triangles = 0;
            let mut total_area = 0.0;
            loop {
                const MAX_TRIANGLES: usize = Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED;
                let mut vertices = [Float3::default(); MAX_TRIANGLES * 3];
                let other: PhysicsMaterialRef = Arc::new(PhysicsMaterialSimple::default());
                let mut materials: [_; MAX_TRIANGLES] = std::array::from_fn(|_| other.clone());
                let count = context.get_triangles_next(MAX_TRIANGLES, &mut vertices, Some(&mut materials));
                if count == 0 {
                    break;
                }
                assert!(count <= MAX_TRIANGLES);

                for (triangle, material) in vertices.as_chunks::<3>().0.iter().zip(&materials).take(count) {
                    assert!(Arc::ptr_eq(material, default_physics_material()));

                    // Check that the triangle is facing outwards
                    let [v1, v2, v3] = [triangle[0], triangle[1], triangle[2]].map(Vec3::from);
                    let normal = (v2 - v1).cross(v3 - v1);
                    assert!(normal.dot((v1 + v2 + v3) / 3.0 - position) > 0.0);
                    total_area += 0.5 * normal.length();
                }
                total_triangles += count;
            }

            // Check that we got all triangles
            assert_eq!(total_triangles, stats.num_triangles as usize);

            // Compare the area against the box area
            if hull.as_convex_hull().unwrap().get_num_points() == 8 {
                let size = 2.0 * scale.abs() * HALF_EXTENT;
                let (x, y, z) = (size.get_x(), size.get_y(), size.get_z());
                let expected_area = 2.0 * (x * y + y * z + z * x);
                assert_approx!(total_area, expected_area, 1.0e-3 * expected_area);
            }
        }
    }
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeGetPartialTriangles
#[test]
fn convex_hull_shape_get_partial_triangles() {
    const MIN: usize = Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED;
    for num_points in 3..ConvexHullShape::MAX_POINTS_IN_HULL {
        // Create a simple disc with num_point vertices
        let points = (0..num_points).map(|i| {
            let angle = i as f32 / num_points as f32 * 2.0 * JPH_PI;
            Vec3::new(sin(angle), 0.0, cos(angle))
        });
        let mut settings = ConvexHullShapeSettings::new(points.collect(), DEFAULT_CONVEX_RADIUS, None);
        settings.hull_tolerance = 0.0; // Ensure we get all points
        let shape = settings.create().unwrap();
        let hull = shape.as_convex_hull().unwrap();

        // Check basic properties of the hull, we expect that all points made it in the final hull
        let triangles_per_face = num_points - 2;
        let num_triangles = 2 * triangles_per_face;
        assert_eq!(hull.get_stats().num_triangles as usize, num_triangles);
        assert_eq!(hull.get_num_faces(), 2);
        assert_eq!(hull.get_num_points(), num_points);
        for i in 0..hull.get_num_faces() {
            assert_eq!(hull.get_num_vertices_in_face(i), num_points);
        }

        // Try various batch sizes to see if we can correctly collect partial faces
        let mut vertices = vec![Float3::default(); 3 * (num_triangles + 8)];
        for triangles_per_batch in [
            MIN,
            MIN + 1,
            triangles_per_face - 1,
            triangles_per_face,
            triangles_per_face + 1,
            num_triangles - 1,
            num_triangles,
            num_triangles + 1,
        ] {
            if triangles_per_batch < MIN {
                continue;
            }
            vertices.resize(vertices.len().max(3 * triangles_per_batch), Float3::default());
            let mut context = hull.get_triangles_start(&AABox::biggest(), Vec3::zero(), Quat::identity(), Vec3::one());

            // Loop until we have all triangles
            let mut total_triangles = 0;
            loop {
                let count = context.get_triangles_next(triangles_per_batch, &mut vertices, None);
                assert!(count <= triangles_per_batch);
                if count == 0 {
                    break;
                }
                total_triangles += count;
            }

            // Check that we got all triangles
            assert_eq!(total_triangles, num_triangles);
        }
    }
}

// CPP: ConvexHullShapeTests::TestConvexHullShapeSaveRestore
#[test]
fn convex_hull_shape_save_restore() {
    let shape = create_sphere_hull(2.0);

    // Write the shape
    let mut data = Vec::new();
    shape.save_binary_state(&mut data).unwrap();

    // Read it back
    let restored_shape = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();
    let (hull, restored) = (shape.as_convex_hull().unwrap(), restored_shape.as_convex_hull().unwrap());

    // Check that the properties are the same
    assert_eq!(restored.get_center_of_mass(), hull.get_center_of_mass());
    assert_eq!(restored.get_local_bounds(), hull.get_local_bounds());
    assert_eq!(restored.get_convex_radius(), hull.get_convex_radius());
    assert_eq!(restored.get_volume(), hull.get_volume());
    assert_eq!(restored.get_inner_radius(), hull.get_inner_radius());
    assert_eq!(restored.get_mass_properties().inertia, hull.get_mass_properties().inertia);
    assert_eq!(restored.get_planes().len(), hull.get_planes().len());
    assert_eq!(restored.get_num_points(), hull.get_num_points());
    for p in 0..hull.get_num_points() {
        assert_eq!(restored.get_point(p), hull.get_point(p));
    }
    assert_eq!(restored.get_num_faces(), hull.get_num_faces());
    for f in 0..hull.get_num_faces() {
        assert_eq!(restored.get_planes()[f].get_normal(), hull.get_planes()[f].get_normal());
        assert_eq!(restored.get_planes()[f].get_constant(), hull.get_planes()[f].get_constant());
        assert_eq!(restored.get_num_vertices_in_face(f), hull.get_num_vertices_in_face(f));
        assert!(hull.get_num_vertices_in_face(f) <= 256);
        assert_eq!(restored.get_face_vertices(f), hull.get_face_vertices(f));
    }
}
