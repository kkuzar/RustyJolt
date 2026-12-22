// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

mod p060;
mod p061a;
mod p062;
mod p063b;
mod p065;
mod p069;

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Mat44, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;

fn radius(shape: &Shape) -> f32 {
    let Shape::Sphere(sphere) = shape else { panic!("not a sphere") };
    sphere.get_radius()
}

// CPP: ShapeTests::TestClearCachedResult
#[test]
fn clear_cached_result() {
    // Create a sphere and check radius
    let mut sphere_settings = SphereShapeSettings::new(1.0, None);
    let sphere1 = sphere_settings.create().unwrap();
    assert_eq!(radius(&sphere1), 1.0);

    // Modify radius and check that creating the shape again returns the cached result
    sphere_settings.radius = 2.0;
    let sphere2 = sphere_settings.create().unwrap();
    assert!(sphere2.ptr_eq(&sphere1));

    sphere_settings.clear_cached_result();
    let sphere3 = sphere_settings.create().unwrap();
    assert_eq!(radius(&sphere3), 2.0);
}

// CPP: ShapeTests::TestGetSubmergedVolume
#[test]
fn get_submerged_volume() {
    let shape = Shape::from(BoxShape::new(Vec3::new(1.0, 2.0, 3.0), DEFAULT_CONVEX_RADIUS, None).unwrap());
    let scale = Vec3::new(2.0, -3.0, 4.0);
    let translation = Mat44::translation(Vec3::new(0.0, 6.0, 0.0)); // Translate so we're on the y = 0 plane
    let total = 4.0 * 12.0 * 24.0;
    let center = Vec3::new(0.0, 6.0, 0.0);
    let check = |point: [f32; 3], normal: Vec3, expected: f32, expected_center: Option<Vec3>| {
        let surface = Plane::from_point_and_normal(Vec3::new(point[0], point[1], point[2]), normal);
        let volume = shape.get_submerged_volume(translation, scale, &surface);
        assert_approx!(volume.total_volume, total);
        assert_approx!(volume.submerged_volume, expected);
        if let Some(expected_center) = expected_center {
            assert_approx!(volume.center_of_buoyancy, expected_center);
        }
    };

    // For each direction of the plane: entirely above the plane, entirely below the plane, halfway through
    let (x, y, z) = (Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z());
    check([0.0, -0.001, 0.0], y, 0.0, None);
    check([0.0, 12.001, 0.0], y, total, Some(center));
    check([0.0, 6.0, 0.0], y, 4.0 * 6.0 * 24.0, Some(Vec3::new(0.0, 3.0, 0.0)));

    check([-4.0, 12.001, 0.0], -y, 0.0, None);
    check([0.0, -0.001, 0.0], -y, total, Some(center));
    check([0.0, 6.0, 0.0], -y, 4.0 * 6.0 * 24.0, Some(Vec3::new(0.0, 9.0, 0.0)));

    check([-2.001, 0.0, 0.0], x, 0.0, None);
    check([2.001, 0.0, 0.0], x, total, Some(center));
    check([0.0, 0.0, 0.0], x, 2.0 * 12.0 * 24.0, Some(Vec3::new(-1.0, 6.0, 0.0)));

    check([2.001, 0.0, 0.0], -x, 0.0, None);
    check([-2.001, 0.0, 0.0], -x, total, Some(center));
    check([0.0, 0.0, 0.0], -x, 2.0 * 12.0 * 24.0, Some(Vec3::new(1.0, 6.0, 0.0)));

    check([0.0, 0.0, -12.001], z, 0.0, None);
    check([0.0, 0.0, 12.001], z, total, Some(center));
    check([0.0, 0.0, 0.0], z, 4.0 * 12.0 * 12.0, Some(Vec3::new(0.0, 6.0, -6.0)));

    check([0.0, 0.0, 12.001], -z, 0.0, None);
    check([0.0, 0.0, -12.001], -z, total, Some(center));
    check([0.0, 0.0, 0.0], -z, 4.0 * 12.0 * 12.0, Some(Vec3::new(0.0, 6.0, 6.0)));
}

// CPP: ShapeTests::TestShapeUserData
#[test]
fn shape_user_data() {
    const RADIUS: f32 = 2.0;

    // Create a sphere with user data
    let mut sphere_settings = SphereShapeSettings::new(RADIUS, None);
    sphere_settings.base_mut().user_data = 0x1234_5678_8765_4321;
    let sphere = sphere_settings.create().unwrap();
    assert_eq!(sphere.get_user_data(), 0x1234_5678_8765_4321);

    // Change the user data
    sphere.set_user_data(0x5678_1234_4321_8765);
    assert_eq!(sphere.get_user_data(), 0x5678_1234_4321_8765);

    // Write sphere to a binary stream, destroy it and read it again
    let mut data = Vec::new();
    sphere.save_binary_state(&mut data).unwrap();
    drop((sphere, sphere_settings));
    let sphere = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();

    // Check that the sphere and its user data was preserved
    assert_eq!(sphere.get_type(), EShapeType::Convex);
    assert_eq!(sphere.get_sub_type(), EShapeSubType::Sphere);
    assert_eq!(sphere.get_user_data(), 0x5678_1234_4321_8765);
    assert_eq!(radius(&sphere), RADIUS);
}

// CPP: ShapeTests::TestBoxShape
#[test]
fn box_shape() {
    // Check half extents must be positive
    assert!(BoxShapeSettings::new(Vec3::new(-1.0, 1.0, 1.0), DEFAULT_CONVEX_RADIUS, None).create().is_err());

    // Check convex radius must be positive
    assert!(BoxShapeSettings::new(Vec3::replicate(1.0), -1.0, None).create().is_err());

    // Create zero sized box
    let box1 = BoxShapeSettings::new(Vec3::zero(), 1.0, None).create().unwrap();

    // Create another box by using a different constructor
    let box2 = Shape::from(BoxShape::new(Vec3::zero(), 1.0, None).unwrap());

    // Check convex radius is adjusted to zero
    assert_eq!(box1.as_box().unwrap().get_convex_radius(), 0.0);
    assert_eq!(box2.as_box().unwrap().get_convex_radius(), 0.0);

    // Check that it successfully rests on a floor
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    c.create_floor();

    // Override speculative contact distance and penetration slop to 0 so that we land exactly at (0, 0, 0)
    c.system.set_physics_settings(PhysicsSettings {
        speculative_contact_distance: 0.0,
        penetration_slop: 0.0,
        ..Default::default()
    });

    // Create bodies and check it lands on the floor
    let mut settings = BodyCreationSettings::default();
    settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    settings.mass_properties_override = MassProperties { mass: 1.0, inertia: Mat44::identity() };
    settings.object_layer = layers::MOVING;
    let bodies = [(box1, 0.0), (box2, 1.0)].map(|(shape, x)| {
        settings.set_shape(shape);
        settings.position = RVec3::new(x, 1.0, 0.0);
        c.create_body(&settings, EActivation::Activate)
    });
    c.simulate(1.0, || ());
    let position = |body| c.system.get_body_interface().get_position(body);
    assert_approx!(position(bodies[0]), RVec3::zero());
    assert_approx!(position(bodies[1]), RVec3::new(1.0, 0.0, 0.0));
}
