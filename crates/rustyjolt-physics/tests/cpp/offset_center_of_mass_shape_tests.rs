// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Mat44, Quat, RVec3, Real, Vec3, square};
use rustyjolt_physics::*;

/// Creates a box with this offset of the center of mass, and tests the mass and inertia. Returns the inertia around Y.
fn create(c: &PhysicsTestContext, offset: Vec3) -> (BodyID, f32) {
    c.zero_gravity();

    // Create box
    let half_extent = Vec3::new(0.5, 1.0, 1.5);
    let cube = BoxShapeSettings::new(half_extent, DEFAULT_CONVEX_RADIUS, None);
    let density = cube.base.density;

    // Create body with COM offset
    let shape = OffsetCenterOfMassShapeSettings::new(offset, cube).create().unwrap();
    let id = c.create_body_with_shape(
        shape,
        RVec3::zero(),
        Quat::identity(),
        EMotionType::Dynamic,
        EMotionQuality::Discrete,
        layers::MOVING,
        EActivation::DontActivate,
    );

    // Check mass and inertia calculated correctly
    // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia & https://en.wikipedia.org/wiki/Parallel_axis_theorem
    let mass = (8.0 * half_extent.get_x() * half_extent.get_y() * half_extent.get_z()) * density;
    let inertia_y = mass / 12.0 * (square(2.0 * half_extent.get_x()) + square(2.0 * half_extent.get_z()))
        + mass * square(offset.get_x());
    let lock = c.system.get_body_lock_interface().read(id).unwrap();
    assert_approx!(lock.body().get_inverse_mass(), 1.0 / mass);
    let inverse_inertia = lock.body().get_inverse_inertia_for_rotation(Mat44::identity());
    assert_approx!(inverse_inertia.get_column4(1)[1], 1.0 / inertia_y);
    drop(lock);
    assert!(!c.system.get_body_interface().is_active(id));
    (id, inertia_y)
}

fn check_velocity(c: &PhysicsTestContext, id: BodyID, delta_v: f32) {
    let interface = c.system.get_body_interface();
    assert_approx!(interface.get_linear_velocity(id), Vec3::zero());
    assert_approx!(interface.get_angular_velocity(id), Vec3::new(0.0, delta_v, 0.0));
}

fn test_add_angular_impulse(offset: Vec3) {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let (id, inertia_y) = create(&c, offset);

    // Add impulse
    let impulse = Vec3::new(0.0, 10000.0, 0.0);
    let interface = c.system.get_body_interface();
    interface.add_angular_impulse(id, impulse);
    assert!(interface.is_active(id));

    // Check resulting velocity change
    // dv = I^-1 * L
    check_velocity(&c, id, (1.0 / inertia_y) * impulse.get_y());
}

fn test_add_torque(offset: Vec3) {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let (id, inertia_y) = create(&c, offset);

    // Add torque
    let torque = Vec3::new(0.0, 100000.0, 0.0);
    let interface = c.system.get_body_interface();
    interface.add_torque(id, torque, EActivation::Activate);
    assert!(interface.is_active(id));
    // Angular velocity change should come after the next time step
    assert_eq!(interface.get_angular_velocity(id), Vec3::zero());
    c.simulate_single_step();

    // Check resulting velocity change
    // dv = I^-1 * T * dt
    check_velocity(&c, id, (1.0 / inertia_y) * torque.get_y() * c.delta_time);
}

// CPP: OffsetCenterOfMassShapeTests::TestAddAngularImpulseCOMZero
#[test]
fn add_angular_impulse_com_zero() {
    test_add_angular_impulse(Vec3::zero());
}

// CPP: OffsetCenterOfMassShapeTests::TestAddAngularImpulseCOMOffset
#[test]
fn add_angular_impulse_com_offset() {
    test_add_angular_impulse(Vec3::new(5.0, 0.0, 0.0));
}

// CPP: OffsetCenterOfMassShapeTests::TestAddTorqueCOMZero
#[test]
fn add_torque_com_zero() {
    test_add_torque(Vec3::zero());
}

// CPP: OffsetCenterOfMassShapeTests::TestAddTorqueCOMOffset
#[test]
fn add_torque_com_offset() {
    test_add_torque(Vec3::new(5.0, 0.0, 0.0));
}

// CPP: OffsetCenterOfMassShapeTests::TestMotionQualityLinearCastVsOffsetCOM
#[test]
fn motion_quality_linear_cast_vs_offset_com() {
    const HALF_FLOOR_HEIGHT: f32 = 0.05;
    const HALF_PANEL_HEIGHT: f32 = 0.05;
    for com_offset in [Vec3::zero(), Vec3::new(0.0, 3.0, 0.0)] {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        c.zero_gravity();
        let cube = |x, y, z| Shape::from(BoxShape::new(Vec3::new(x, y, z), DEFAULT_CONVEX_RADIUS, None).unwrap());

        // Static floor: 0.1 m thick, top at y = 0.05
        let floor = BodyCreationSettings::new(
            cube(50.0, HALF_FLOOR_HEIGHT, 50.0),
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Static,
            layers::NON_MOVING,
        );
        c.create_body(&floor, EActivation::DontActivate);

        // Dynamic panel: 0.1 m thick, center of mass moved com_offset away from the box center
        let panel = OffsetCenterOfMassShapeSettings::new(com_offset, cube(2.0, HALF_PANEL_HEIGHT, 2.0));
        let mut settings = BodyCreationSettings::new(
            panel.create().unwrap(),
            RVec3::new(0.0, 0.5, 0.0),
            Quat::identity(),
            EMotionType::Dynamic,
            layers::MOVING,
        );
        settings.motion_quality = EMotionQuality::LinearCast;
        settings.linear_velocity = Vec3::new(0.0, -60.0, 0.0); // 1 m per step
        let panel = c.create_body(&settings, EActivation::Activate);

        c.simulate_single_step();

        // Check that the panel is resting on the floor and not below it (which would indicate that CCD failed)
        let max_penetration = c.system.get_physics_settings().linear_cast_max_penetration;
        let height = HALF_FLOOR_HEIGHT + HALF_PANEL_HEIGHT * (1.0 - max_penetration);
        let position = c.system.get_body_interface().get_position(panel);
        assert_approx!(position, RVec3::new(0.0, height as Real, 0.0));
    }
}
