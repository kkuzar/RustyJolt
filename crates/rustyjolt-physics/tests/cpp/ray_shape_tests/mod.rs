// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

mod p060;
mod p061a;
mod p069;

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use rustyjolt_math::{JPH_PI, Mat44, Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Casts rays along the line through two points on the surface of the shape. `test` gets the ray and the fractions where it
/// enters and leaves the shape, `f32::MAX` for no hit.
fn test_rays(hit_a: Vec3, hit_b: Vec3, test: &dyn Fn(RayCast, f32, f32)) {
    const MISS: f32 = f32::MAX;

    // Test normal ray and inverse ray
    for (hit_a, hit_b) in [(hit_a, hit_b), (hit_b, hit_a)] {
        // Determine points before and after the surface on both sides
        let delta = hit_b - hit_a;
        let l1 = hit_a - 2.0 * delta;
        let l2 = hit_a - 0.1 * delta;
        let i1 = hit_a + 0.1 * delta;
        let i2 = hit_b - 0.1 * delta;
        let r1 = hit_b + 0.1 * delta;
        let r2 = hit_b + 2.0 * delta;
        let test = |origin, direction, fraction1, fraction2| test(RayCast { origin, direction }, fraction1, fraction2);

        // -O---->-|--------|--------
        test(l1, l2 - l1, MISS, MISS);

        // -----O>-|--------|--------
        test(l2, Vec3::zero(), MISS, MISS);

        // ------O-|->------|--------
        test(l2, i1 - l2, 0.5, MISS);

        // ------O-|--------|->------
        test(l2, r1 - l2, 0.1 / 1.2, 1.1 / 1.2);

        // --------|-----O>-|--------
        test(i2, Vec3::zero(), 0.0, MISS);

        // --------|------O-|->------
        test(i2, r1 - i2, 0.0, 0.5);

        // --------|--------|-O---->-
        test(r1, r2 - l1, MISS, MISS);
    }
}

type Hits = AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay>;

/// The hits have exactly these fractions; `f32::MAX` is no hit.
fn check_hits(hits: &Hits, expected: [f32; 2], tolerance: f32) {
    let expected: Vec<f32> = expected.into_iter().filter(|&fraction| fraction != f32::MAX).collect();
    assert_eq!(hits.hits.len(), expected.len());
    for (hit, expected) in hits.hits.iter().zip(expected) {
        assert_approx!(hit.fraction, expected, tolerance);
    }
}

/// All bodies that the broad phase finds. `NarrowPhaseQuery::cast_ray` and `cast_ray_all` replace the functions that use it.
fn bodies_on_ray(system: &PhysicsSystem, ray: &RRayCast) -> Vec<TransformedShape> {
    let mut bodies = AllHitCollisionCollector::default();
    system.get_broad_phase_query().cast_ray(&RayCast::from(*ray), &mut bodies, &(), &());
    bodies.hits.iter().map(|hit| system.get_body_interface().get_transformed_shape(hit.body_id)).collect()
}

fn cast_ray(system: &PhysicsSystem, ray: &RRayCast, hit: &mut RayCastResult) -> bool {
    bodies_on_ray(system, ray).iter().filter(|body| body.cast_ray(ray, hit)).count() > 0
}

fn cast_ray_all(system: &PhysicsSystem, ray: &RRayCast, settings: &RayCastSettings, hits: &mut Hits) {
    let bodies = bodies_on_ray(system, ray);
    bodies.iter().for_each(|body| body.cast_ray_all(ray, settings, hits, ShapeFilterArg::default()));
}

/// Tests a shape alone and in a world, with all settings. The points are on opposite sides of the shape.
fn test_ray_helper(shape: impl Into<Shape>, hit_a: Vec3, hit_b: Vec3) {
    let shape = shape.into();
    let settings = |back_face_mode, treat_convex_as_solid| {
        let mut settings = RayCastSettings { treat_convex_as_solid, ..Default::default() };
        settings.set_back_face_mode(back_face_mode);
        settings
    };
    let (ignore, collide) = (EBackFaceMode::IgnoreBackFaces, EBackFaceMode::CollideWithBackFaces);

    // CastRay works relative to center of mass, so transform the ray
    let local = |ray: RayCast| ray.translated(-shape.get_center_of_mass());
    let id = SubShapeIDCreator::default();

    // Test directly against a shape
    test_rays(hit_a, hit_b, &|ray, fraction1, _| {
        let mut hit = RayCastResult::default();
        assert_eq!(shape.cast_ray(&local(ray), id, &mut hit), fraction1 != f32::MAX);
        if fraction1 != f32::MAX {
            assert_approx!(hit.fraction, fraction1, 1.0e-5);
        }
    });

    // Allow multiple hits, with and without back facing hits, treating convex objects as solids or not
    for (back_face_mode, solid) in [(ignore, true), (collide, true), (ignore, false), (collide, false)] {
        test_rays(hit_a, hit_b, &|ray, mut fraction1, mut fraction2| {
            if back_face_mode == ignore {
                fraction2 = f32::MAX;
            }
            // A fraction of 0 means that the ray starts in solid, we treat this as a non-hit
            if !solid && fraction1 == 0.0 {
                fraction1 = f32::MAX;
            }
            let mut hits = Hits::default();
            let settings = settings(back_face_mode, solid);
            shape.cast_ray_all(&local(ray), &settings, id, &mut hits, ShapeFilterArg::default());
            check_hits(&hits, [fraction1, fraction2], 1.0e-5);
        });
    }

    // Insert the shape into the world at a non-zero position
    let position = Vec3::new(2.0, 3.0, 4.0);
    let rotation = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
    let matrix = Mat44::rotation_translation(rotation, position);
    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, [1, 4, 4]);
    let r_position = RVec3::new(2.0, 3.0, 4.0);
    let body = BodyCreationSettings::new(shape.clone(), r_position, rotation, EMotionType::Static, ObjectLayer(0));
    c.create_body(&body, EActivation::DontActivate);
    let world = |ray: RayCast| RRayCast::from(ray.transformed(matrix));

    // Test a ray against a shape through a physics system
    test_rays(hit_a, hit_b, &|ray, fraction1, _| {
        let mut hit = RayCastResult::default();
        assert_eq!(cast_ray(&c.system, &world(ray), &mut hit), fraction1 != f32::MAX);
        if fraction1 != f32::MAX {
            assert_approx!(hit.fraction, fraction1, 2.5e-5);
        }
    });

    // The same with multiple hits
    for back_face_mode in [ignore, collide] {
        test_rays(hit_a, hit_b, &|ray, fraction1, fraction2| {
            let mut hits = Hits::default();
            cast_ray_all(&c.system, &world(ray), &settings(back_face_mode, true), &mut hits);
            hits.sort();
            check_hits(&hits, [fraction1, if back_face_mode == ignore { f32::MAX } else { fraction2 }], 2.5e-5);
        });
    }
}

// CPP: RayShapeTests::TestBoxShapeRay
#[test]
fn box_shape_ray() {
    let shape = Shape::from(BoxShape::new(Vec3::new(2.0, 3.0, 4.0), DEFAULT_CONVEX_RADIUS, None).unwrap());

    test_ray_helper(shape.clone(), Vec3::new(-2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0));
    test_ray_helper(shape.clone(), Vec3::new(0.0, -3.0, 0.0), Vec3::new(0.0, 3.0, 0.0));
    test_ray_helper(shape, Vec3::new(0.0, 0.0, -4.0), Vec3::new(0.0, 0.0, 4.0));
}

// CPP: RayShapeTests::TestSphereShapeRay
#[test]
fn sphere_shape_ray() {
    let shape = Shape::from(SphereShape::new(2.0, None).unwrap());

    test_ray_helper(shape.clone(), Vec3::new(-2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0));
    test_ray_helper(shape.clone(), Vec3::new(0.0, -2.0, 0.0), Vec3::new(0.0, 2.0, 0.0));
    test_ray_helper(shape.clone(), Vec3::new(0.0, 0.0, -2.0), Vec3::new(0.0, 0.0, 2.0));

    // A tangent ray hits the sphere only once, even when collecting back faces
    let settings = RayCastSettings {
        treat_convex_as_solid: false,
        back_face_mode_convex: EBackFaceMode::CollideWithBackFaces,
        ..Default::default()
    };
    let mut hits = Hits::default();
    let ray = RayCast { origin: Vec3::new(-4.0, 2.0, 0.0), direction: Vec3::new(8.0, 0.0, 0.0) };
    shape.cast_ray_all(&ray, &settings, SubShapeIDCreator::default(), &mut hits, ShapeFilterArg::default());
    assert_eq!(hits.hits.len(), 1);
    assert_eq!(hits.hits[0].fraction, 0.5);
}
