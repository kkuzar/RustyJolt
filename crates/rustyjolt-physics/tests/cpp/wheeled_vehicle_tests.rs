// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `WheeledVehicleTests.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `f32` to `Real`

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::LinearCurve;
use std::sync::{Arc, Mutex};

const FL_WHEEL: usize = 0;
const FR_WHEEL: usize = 1;
const BL_WHEEL: usize = 2;
const BR_WHEEL: usize = 3;

/// A case of `TestLSDifferential`: the position of the box under the vehicle, 4WD, the limited slip ratios front-back
/// and left-right, the wheels that are on the floor before the test and if the vehicle can drive off the box.
type SlipTest = ([f32; 3], bool, f32, f32, [bool; 4], bool);

/// Simplified vehicle settings.
struct VehicleSettings {
    position: RVec3,
    use_cast_sphere: bool,
    wheel_radius: f32,
    wheel_width: f32,
    half_vehicle_length: f32,
    half_vehicle_width: f32,
    half_vehicle_height: f32,
    wheel_offset_horizontal: f32,
    wheel_offset_vertical: f32,
    suspension_min_length: f32,
    suspension_max_length: f32,
    max_steering_angle: f32,
    four_wheel_drive: bool,
    front_back_limited_slip_ratio: f32,
    left_right_limited_slip_ratio: f32,
    anti_rollbar: bool,
    /// If set, replaces the longitudinal friction curve of every wheel.
    longitudinal_friction: Option<LinearCurve>,
}

impl Default for VehicleSettings {
    fn default() -> Self {
        Self {
            position: RVec3::new(0.0, 2.0, 0.0),
            use_cast_sphere: true,
            wheel_radius: 0.3,
            wheel_width: 0.1,
            half_vehicle_length: 2.0,
            half_vehicle_width: 0.9,
            half_vehicle_height: 0.2,
            wheel_offset_horizontal: 1.4,
            wheel_offset_vertical: 0.18,
            suspension_min_length: 0.3,
            suspension_max_length: 0.5,
            max_steering_angle: degrees_to_radians(30.0),
            four_wheel_drive: false,
            front_back_limited_slip_ratio: 1.4,
            left_right_limited_slip_ratio: 1.4,
            anti_rollbar: true,
            longitudinal_friction: None,
        }
    }
}

/// A vehicle in the world.
struct Car {
    constraint: ConstraintId,
    body: BodyID,
}

impl Car {
    fn with<R>(&self, c: &PhysicsTestContext, f: impl FnOnce(&mut VehicleConstraint) -> R) -> R {
        c.system.with_constraint_as(self.constraint, f).unwrap()
    }

    fn controller<R>(&self, c: &PhysicsTestContext, f: impl FnOnce(&mut WheeledVehicleController) -> R) -> R {
        self.with(c, |v| f(v.get_controller_as_mut().unwrap()))
    }

    fn set_driver_input(&self, c: &PhysicsTestContext, forward: f32, right: f32, brake: f32, hand_brake: f32) {
        self.controller(c, |controller| controller.set_driver_input(forward, right, brake, hand_brake));
    }

    fn current_gear(&self, c: &PhysicsTestContext) -> i32 {
        self.controller(c, |controller| controller.get_transmission().get_current_gear())
    }

    fn contacts(&self, c: &PhysicsTestContext) -> Vec<BodyID> {
        self.with(c, |v| v.get_wheels().iter().map(Wheel::get_contact_body_id).collect())
    }
}

/// Creates the constraint and its tester and adds them to the world.
fn add_constraint(
    context: &PhysicsTestContext,
    body: BodyID,
    settings: &VehicleConstraintSettings,
    tester: Arc<dyn VehicleCollisionTester>,
) -> Car {
    let mut vehicle = {
        let lock = context.system.get_body_lock_interface().read(body).unwrap();
        VehicleConstraint::new(lock.body(), settings).unwrap()
    };
    vehicle.set_vehicle_collision_tester(tester);
    let constraint = context.system.add_constraint(Box::new(vehicle));
    context.system.add_step_listener(Arc::new(VehicleStepListener(constraint)));
    Car { constraint, body }
}

fn create_car_body(context: &PhysicsTestContext, shape: Shape, position: RVec3) -> BodyID {
    let mut settings =
        BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, layers::MOVING);
    settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    settings.mass_properties_override.mass = 1500.0;
    context.create_body(&settings, EActivation::Activate)
}

fn ray_tester() -> Arc<dyn VehicleCollisionTester> {
    Arc::new(VehicleCollisionTesterRay::new(layers::MOVING, Vec3::axis_y(), degrees_to_radians(80.0)))
}

fn add_vehicle(context: &PhysicsTestContext, settings: &VehicleSettings) -> Car {
    let half_extent =
        Vec3::new(settings.half_vehicle_width, settings.half_vehicle_height, settings.half_vehicle_length);
    let car_box = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap();
    let offset = Vec3::new(0.0, -settings.half_vehicle_height, 0.0);
    let car_shape = OffsetCenterOfMassShape::new(car_box.into(), offset).unwrap();
    let body = create_car_body(context, car_shape.into(), settings.position);

    let mut vehicle =
        VehicleConstraintSettings { max_pitch_roll_angle: degrees_to_radians(60.0), ..Default::default() };
    vehicle.base.draw_constraint_size = 0.1;

    let (width, height, horizontal) =
        (settings.half_vehicle_width, -settings.wheel_offset_vertical, settings.wheel_offset_horizontal);
    let wheel = |x, z, max_steer_angle, front: bool| {
        let mut wheel = WheelSettingsWV { max_steer_angle, ..Default::default() };
        wheel.base.position = Vec3::new(x, height, z);
        if front {
            // Front wheel doesn't have hand brake
            wheel.max_hand_brake_torque = 0.0;
        }
        wheel.base.radius = settings.wheel_radius;
        wheel.base.width = settings.wheel_width;
        wheel.base.suspension_min_length = settings.suspension_min_length;
        wheel.base.suspension_max_length = settings.suspension_max_length;
        if let Some(friction) = &settings.longitudinal_friction {
            wheel.longitudinal_friction = friction.clone();
        }
        Some(Arc::new(wheel) as Arc<dyn WheelSettings>)
    };
    vehicle.wheels = vec![
        wheel(width, horizontal, settings.max_steering_angle, true),
        wheel(-width, horizontal, settings.max_steering_angle, true),
        wheel(width, -horizontal, 0.0, false),
        wheel(-width, -horizontal, 0.0, false),
    ];

    // Differential
    let mut differential = VehicleDifferentialSettings {
        left_wheel: FL_WHEEL as i32,
        right_wheel: FR_WHEEL as i32,
        limited_slip_ratio: settings.left_right_limited_slip_ratio,
        ..Default::default()
    };
    let mut controller = WheeledVehicleControllerSettings {
        differential_limited_slip_ratio: settings.front_back_limited_slip_ratio,
        ..Default::default()
    };
    if settings.four_wheel_drive {
        // Split engine torque
        differential.engine_torque_ratio = 0.5;
        let back =
            VehicleDifferentialSettings { left_wheel: BL_WHEEL as i32, right_wheel: BR_WHEEL as i32, ..differential };
        controller.differentials = vec![differential, back];
    } else {
        controller.differentials = vec![differential];
    }
    vehicle.controller = Some(Arc::new(controller));

    // Anti rollbars
    if settings.anti_rollbar {
        vehicle.anti_roll_bars = [(FL_WHEEL, FR_WHEEL), (BL_WHEEL, BR_WHEEL)]
            .map(|(left, right)| VehicleAntiRollBar {
                left_wheel: left as i32,
                right_wheel: right as i32,
                ..Default::default()
            })
            .to_vec();
    }

    let tester: Arc<dyn VehicleCollisionTester> = if settings.use_cast_sphere {
        let radius = 0.5 * settings.wheel_width;
        let up = Vec3::axis_y();
        Arc::new(VehicleCollisionTesterCastSphere::new(layers::MOVING, radius, up, degrees_to_radians(80.0)).unwrap())
    } else {
        ray_tester()
    };
    add_constraint(context, body, &vehicle, tester)
}

/// The position, rotation, linear and angular velocity of a body, and if it is active.
fn state(context: &PhysicsTestContext, id: BodyID) -> (RVec3, Quat, Vec3, Vec3, bool) {
    context.read(id, |body| {
        (
            body.get_position(),
            body.get_rotation(),
            body.get_linear_velocity(),
            body.get_angular_velocity(),
            body.is_active(),
        )
    })
}

fn check_on_ground(context: &PhysicsTestContext, car: &Car, settings: &VehicleSettings, ground: BodyID) {
    // Between min and max suspension length
    let y = state(context, car.body).0.get_y();
    let height = settings.wheel_offset_vertical + settings.half_vehicle_height;
    assert!(y > Real::from(settings.suspension_min_length + height));
    assert!(y < Real::from(settings.suspension_max_length + height));

    // Wheels touching ground
    assert!(car.contacts(context).iter().all(|&contact| contact == ground));
}

// CPP: WheeledVehicleTests::TestBasicWheeledVehicle
#[test]
fn test_basic_wheeled_vehicle() {
    let c = PhysicsTestContext::default();
    let floor = c.create_floor();

    let settings = VehicleSettings::default();
    let car = add_vehicle(&c, &settings);
    let body = car.body;
    let drive = |forward, right, brake, hand_brake, time| {
        car.set_driver_input(&c, forward, right, brake, hand_brake);
        c.system.get_body_interface().activate_body(body);
        c.simulate(time, || {});
        check_on_ground(&c, &car, &settings, floor);
        state(&c, body)
    };

    // Should start at specified position
    assert_approx!(state(&c, body).0, settings.position);

    // After 1 step we should not be at ground yet
    c.simulate_single_step();
    assert!(car.contacts(&c).iter().all(|contact| contact.is_invalid()));
    assert_eq!(car.current_gear(&c), 0);

    // After 1 second we should be on ground but not moving horizontally
    c.simulate(1.0, || {});
    check_on_ground(&c, &car, &settings, floor);
    let pos1 = state(&c, body).0;
    assert!(pos1.get_x().abs() <= 1.0e-6); // Not moving horizontally
    assert!(pos1.get_z().abs() <= 1.0e-6);
    assert_eq!(car.current_gear(&c), 0);

    // Start driving forward
    let (pos2, _, vel, ..) = drive(1.0, 0.0, 0.0, 0.0, 2.0);
    assert!(pos2.get_x().abs() <= 1.0e-2); // Not moving left/right
    assert!(pos2.get_z() > pos1.get_z() + 1.0); // Moving in Z direction
    assert!(vel.get_x().abs() <= 2.0e-2); // Not moving left/right
    assert!(vel.get_z() > 1.0); // Moving in Z direction
    assert!(car.current_gear(&c) > 0);

    // Brake
    let (pos3, _, vel, _, active) = drive(0.0, 0.0, 1.0, 0.0, 5.0);
    assert!(!active); // Car should have gone to sleep
    assert!(pos3.get_x().abs() <= 2.0e-2); // Not moving left/right
    assert!(pos3.get_z() > pos2.get_z() + 1.0); // Moving in Z direction while braking
    assert_approx!(vel, Vec3::zero(), 1.0e-3); // Not moving

    // Start driving backwards
    let (pos4, _, vel, ..) = drive(-1.0, 0.0, 0.0, 0.0, 2.0);
    assert!(pos4.get_x().abs() <= 3.0e-2); // Not moving left/right
    assert!(pos4.get_z() < pos3.get_z() - 1.0); // Moving in -Z direction
    assert!(vel.get_x().abs() <= 5.0e-2); // Not moving left/right
    assert!(vel.get_z() < -1.0); // Moving in -Z direction
    assert!(car.current_gear(&c) < 0);

    // Brake
    let (pos5, _, vel, _, active) = drive(0.0, 0.0, 1.0, 0.0, 5.0);
    assert!(!active); // Car should have gone to sleep
    assert!(pos5.get_x().abs() <= 7.0e-2); // Not moving left/right
    assert!(pos5.get_z() < pos4.get_z() - 1.0); // Moving in -Z direction while braking
    assert_approx!(vel, Vec3::zero(), 1.0e-3); // Not moving

    // Turn right
    let (.., omega, _) = drive(1.0, 1.0, 0.0, 0.0, 2.0);
    assert!(omega.get_y() < -0.4); // Rotating right
    assert!(car.current_gear(&c) > 0);

    // Hand brake
    let (_, _, vel, _, active) = drive(0.0, 0.0, 0.0, 1.0, 7.0);
    assert!(!active); // Car should have gone to sleep
    assert_approx!(vel, Vec3::zero(), 1.0e-3); // Not moving

    // Turn left
    let (.., omega, _) = drive(1.0, -1.0, 0.0, 0.0, 2.0);
    assert!(omega.get_y() > 0.4); // Rotating left
    assert!(car.current_gear(&c) > 0);
}

// CPP: WheeledVehicleTests::TestLSDifferential
#[test]
fn test_ls_differential() {
    const M: f32 = f32::MAX;
    const T: bool = true;
    const F: bool = false;
    let tests: [SlipTest; 14] = [
        // Block left, no limited slip, only front-back and both
        ([1.0, 0.5, 0.0], T, M, M, [F, T, F, T], F),
        ([1.0, 0.5, 0.0], T, 1.4, M, [F, T, F, T], F),
        ([1.0, 0.5, 0.0], T, 1.4, 1.4, [F, T, F, T], T),
        // Block right
        ([-1.0, 0.5, 0.0], T, M, M, [T, F, T, F], F),
        ([-1.0, 0.5, 0.0], T, 1.4, M, [T, F, T, F], F),
        ([-1.0, 0.5, 0.0], T, 1.4, 1.4, [T, F, T, F], T),
        // Block front, the last one with 2WD
        ([0.0, 0.5, 1.5], T, M, M, [F, F, T, T], F),
        ([0.0, 0.5, 1.5], T, 1.4, M, [F, F, T, T], T),
        ([0.0, 0.5, 1.5], T, 1.4, 1.4, [F, F, T, T], T),
        ([0.0, 0.5, 1.5], F, 1.4, 1.4, [F, F, T, T], F),
        // Block back, the last one with 2WD
        ([0.0, 0.5, -1.5], T, M, M, [T, T, F, F], F),
        ([0.0, 0.5, -1.5], T, 1.4, M, [T, T, F, F], T),
        ([0.0, 0.5, -1.5], T, 1.4, 1.4, [T, T, F, F], T),
        ([0.0, 0.5, -1.5], F, 1.4, 1.4, [T, T, F, F], T),
    ];

    for (i, &([x, y, z], four_wheel_drive, front_back, left_right, on_floor, should_move)) in tests.iter().enumerate() {
        let c = PhysicsTestContext::default();
        let floor = c.create_floor();

        // Box under one side of the vehicle, these wheels won't be touching the ground
        let block = c.create_box(
            RVec3::new(x.into(), y.into(), z.into()),
            Quat::identity(),
            EMotionType::Static,
            EMotionQuality::Discrete,
            layers::NON_MOVING,
            Vec3::replicate(0.5),
            EActivation::Activate,
        );
        c.system.get_body_interface().set_friction(block, 1.0);

        let settings = VehicleSettings {
            four_wheel_drive,
            front_back_limited_slip_ratio: front_back,
            left_right_limited_slip_ratio: left_right,
            ..Default::default()
        };
        let car = add_vehicle(&c, &settings);

        // Give the wheels extra grip
        car.controller(&c, |controller| {
            controller.set_tire_max_impulse_callback(Box::new(
                |_, longitudinal, lateral, suspension, longitudinal_friction, lateral_friction, _, _, _| {
                    *longitudinal = 10.0 * longitudinal_friction * suspension;
                    *lateral = lateral_friction * suspension;
                },
            ));
        });

        // Simulate till vehicle rests on block
        let expected = on_floor.map(|on_floor| if on_floor { floor } else { BodyID::INVALID });
        let mut vehicle_on_floor = false;
        let mut time = 0.0;
        while time < 2.0 {
            c.simulate_single_step();

            // Check pre condition
            if car.contacts(&c) == expected {
                vehicle_on_floor = true;
                break;
            }
            time += c.delta_time;
        }
        assert!(vehicle_on_floor, "test {i}");
        assert!(state(&c, car.body).0.get_z().abs() <= 0.03, "test {i}");

        // Start driving
        car.set_driver_input(&c, 1.0, 0.0, 0.0, 0.0);
        c.system.get_body_interface().activate_body(car.body);
        c.simulate(2.0, || {});

        // Check if vehicle had traction
        let z = state(&c, car.body).0.get_z();
        if should_move {
            assert!(z > 0.5, "test {i}: {z}");
        } else {
            assert!(z.abs() <= 0.06, "test {i}: {z}");
        }
    }
}

/// A friction curve that falls to 0 must give a friction of 0 there, not NaN: the default friction combine function
/// takes the square root of it.
// CPP: WheeledVehicleTests::TestFrictionCurveFallingToZero
#[test]
fn test_friction_curve_falling_to_zero() {
    // The tires have no grip at a slip of 1. With these points, the linear interpolation between the last two points
    // evaluated at x = 1 gives -1.2e-7 when not clamped.
    let mut friction = LinearCurve::default();
    friction.add_point(0.0, 0.0);
    friction.add_point(0.03, 1.25);
    friction.add_point(1.0, 0.0);

    // With the wheels locked by the brakes and with the wheels free to rotate, as the brake impulse and the friction
    // impulse are limited in different ways
    for brake in [1.0, 0.0] {
        let c = PhysicsTestContext::default();
        let floor = c.create_floor();

        let settings = VehicleSettings { longitudinal_friction: Some(friction.clone()), ..Default::default() };
        let car = add_vehicle(&c, &settings);

        // Let the vehicle settle on the ground
        c.simulate(1.0, || {});
        check_on_ground(&c, &car, &settings, floor);

        // Slide forward with wheels that don't rotate: the longitudinal slip is exactly 1, so the tires have no grip and
        // cannot make the wheels rotate
        car.with(&c, |v| {
            assert_eq!(v.get_wheels().len(), 4);
            for wheel in v.get_wheels_mut() {
                wheel.set_angular_velocity(0.0);
            }
            // Forget the impulses of the settling phase, warm starting can leave a tiny angular velocity on the wheels
            v.reset_warm_start();
        });
        c.system.get_body_interface().set_linear_velocity(car.body, Vec3::new(0.0, 0.0, 10.0));
        car.set_driver_input(&c, 0.0, 0.0, brake, 0.0);
        for _ in 0..30 {
            c.simulate_single_step();
            car.with(&c, |v| {
                for i in 0..4 {
                    let wheel = &v.get_wheels()[i];
                    assert_eq!(wheel.get_contact_body_id(), floor, "brake {brake}");
                    assert_eq!(wheel.get_angular_velocity(), 0.0, "brake {brake}");
                    let controller = v.get_controller_as::<WheeledVehicleController>().unwrap();
                    let wv = controller.get_wheel(i as u32);
                    assert_eq!(wv.longitudinal_slip, 1.0, "brake {brake}");
                    assert_eq!(wv.combined_longitudinal_friction, 0.0, "brake {brake}");
                }
            });
        }

        // Without grip the wheels cannot slow the vehicle down, only the linear damping of the body does:
        // 10 * (1 - 0.05 / 60)^30 = 9.753 m/s
        assert!(state(&c, car.body).2.get_z() > 9.7);
    }
}

/// When the suspension spring of a wheel is specified by frequency and damping, its stiffness follows from the
/// effective mass of the vehicle at the suspension force point. That effective mass is a property of the rigid body, so
/// it cannot depend on where the origin of the vehicle's shape is placed relative to its center of mass.
// CPP: WheeledVehicleTests::TestSuspensionIndependentOfShapeOrigin
#[test]
fn test_suspension_independent_of_shape_origin() {
    const HALF_WIDTH: f32 = 0.9;
    const HALF_HEIGHT: f32 = 0.2;
    const HALF_LENGTH: f32 = 2.0;
    const WHEEL_X: f32 = 0.9;
    const WHEEL_Y: f32 = -0.18;
    const WHEEL_Z: f32 = 1.4;
    const SUSPENSION_MIN_LENGTH: f32 = 0.3;
    const SUSPENSION_MAX_LENGTH: f32 = 0.5;
    let center_of_mass_position = RVec3::new(0.0, 1.0, 0.0);

    // A vehicle whose shape origin lies at `shape_origin` relative to its center of mass, everything else is the same
    let create_vehicle = |context: &PhysicsTestContext, shape_origin: Vec3, enable_suspension_force_point: bool| {
        let half_extent = Vec3::new(HALF_WIDTH, HALF_HEIGHT, HALF_LENGTH);
        let car_box: Shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
        let car_shape = if shape_origin.is_near_zero(1.0e-12) {
            car_box
        } else {
            RotatedTranslatedShape::new(-shape_origin, Quat::identity(), car_box).unwrap().into()
        };
        assert_approx!(car_shape.get_center_of_mass(), -shape_origin);
        let position = center_of_mass_position + shape_origin;
        let body = create_car_body(context, car_shape, position);
        assert!(state(context, body).4);

        let wheels =
            [(WHEEL_X, WHEEL_Z), (-WHEEL_X, WHEEL_Z), (WHEEL_X, -WHEEL_Z), (-WHEEL_X, -WHEEL_Z)].map(|(x, z)| {
                let mut wheel = WheelSettingsWV::default();
                let w = &mut wheel.base;
                w.position = Vec3::new(x, WHEEL_Y, z) - shape_origin; // Wheel positions are relative to the shape origin
                w.suspension_min_length = SUSPENSION_MIN_LENGTH;
                w.suspension_max_length = SUSPENSION_MAX_LENGTH;
                w.suspension_spring = SpringSettings::new(ESpringMode::FrequencyAndDamping, 1.5, 0.5);
                w.enable_suspension_force_point = enable_suspension_force_point;
                // A different lever arm than the default force point
                w.suspension_force_point =
                    w.position + w.suspension_direction * SUSPENSION_MAX_LENGTH + Vec3::new(0.0, 0.0, 0.2);
                Some(Arc::new(wheel) as Arc<dyn WheelSettings>)
            });
        let differential = VehicleDifferentialSettings {
            left_wheel: FL_WHEEL as i32,
            right_wheel: FR_WHEEL as i32,
            ..Default::default()
        };
        let controller = WheeledVehicleControllerSettings { differentials: vec![differential], ..Default::default() };
        let vehicle = VehicleConstraintSettings {
            wheels: wheels.to_vec(),
            controller: Some(Arc::new(controller)),
            ..Default::default()
        };
        add_constraint(context, body, &vehicle, ray_tester())
    };
    let suspension_lengths = |context: &PhysicsTestContext, car: &Car| {
        car.with(context, |v| v.get_wheels().iter().map(Wheel::get_suspension_length).collect::<Vec<_>>())
    };
    let center_of_mass = |context: &PhysicsTestContext, car: &Car| {
        context.read(car.body, |body| (body.get_center_of_mass_position(), body.get_rotation()))
    };

    for enable_suspension_force_point in [false, true] {
        // The reference vehicle has its shape origin at the center of mass, after 3 seconds it has gone to sleep on its
        // suspension, within its limits
        let c_ref = PhysicsTestContext::default();
        let floor_ref = c_ref.create_floor();
        let reference = create_vehicle(&c_ref, Vec3::zero(), enable_suspension_force_point);
        c_ref.simulate(3.0, || {});
        assert!(!state(&c_ref, reference.body).4);
        assert!(reference.contacts(&c_ref).iter().all(|&contact| contact == floor_ref));
        let reference_lengths = suspension_lengths(&c_ref, &reference);
        for &length in &reference_lengths {
            assert!(length > SUSPENSION_MIN_LENGTH + 0.01);
            assert!(length < SUSPENSION_MAX_LENGTH - 0.01);
        }

        // The same vehicle with its shape origin ahead of, behind, beside and above the center of mass
        for shape_origin in [[0.0, 0.0, 0.5], [0.0, 0.0, -0.5], [0.3, 0.0, 0.0], [0.3, 0.1, -0.5]] {
            let c = PhysicsTestContext::default();
            let floor = c.create_floor();
            let [x, y, z] = shape_origin;
            let test = create_vehicle(&c, Vec3::new(x, y, z), enable_suspension_force_point);
            c.simulate(3.0, || {});
            assert!(!state(&c, test.body).4);

            // The suspension is compressed the same
            assert!(test.contacts(&c).iter().all(|&contact| contact == floor));
            for (length, &reference_length) in suspension_lengths(&c, &test).into_iter().zip(&reference_lengths) {
                assert_approx!(length, reference_length, 1.0e-3);
            }

            // The bodies are in the same pose
            let (position, rotation) = center_of_mass(&c, &test);
            let (reference_position, reference_rotation) = center_of_mass(&c_ref, &reference);
            assert_approx!(position, reference_position, 1.0e-3);
            assert_approx!(rotation, reference_rotation, 1.0e-3);
        }
    }
}

/// What no step and no C++ test uses: the speed of the driven wheels and the settings of a controller.
#[test]
fn wheeled_speed_at_clutch_and_settings() {
    let c = PhysicsTestContext::default();
    c.create_floor();
    let settings = VehicleSettings { four_wheel_drive: true, use_cast_sphere: false, ..Default::default() };
    let car = add_vehicle(&c, &settings);

    car.with(&c, |v| {
        for (wheel, velocity) in v.get_wheels_mut().iter_mut().zip([1.0, 2.0, 3.0, 4.0]) {
            wheel.set_angular_velocity(velocity);
        }
        let controller = v.get_controller_as_mut::<WheeledVehicleController>().unwrap();
        controller.get_transmission_mut().set(2, 1.0);
        controller.get_differentials_mut()[1].differential_ratio = 2.0;
        let ratio = controller.get_transmission().get_current_ratio();
        assert_eq!(ratio, 1.78);
        let controller = v.get_controller_as::<WheeledVehicleController>().unwrap();
        let speed = (1.0 * 3.42 + 2.0 * 3.42 + 3.0 * 2.0 + 4.0 * 2.0) / 4.0;
        assert_approx!(
            controller.get_wheel_speed_at_clutch(v),
            speed * VehicleEngine::ANGULAR_VELOCITY_TO_RPM * ratio,
            1.0e-3
        );
    });

    car.with(&c, |v| {
        let controller = v.get_controller_as_mut::<WheeledVehicleController>().unwrap();
        controller.set_differential_limited_slip_ratio(2.5);
        controller.get_engine_mut().max_torque = 123.0;
        controller.get_transmission_mut().shift_up_rpm = 4321.0;
        let expected = WheeledVehicleControllerSettings {
            engine: VehicleEngineSettings { max_torque: 123.0, ..Default::default() },
            transmission: VehicleTransmissionSettings { shift_up_rpm: 4321.0, ..Default::default() },
            differentials: controller.get_differentials().to_vec(),
            differential_limited_slip_ratio: 2.5,
        };
        let (mut saved, mut bytes) = (Vec::new(), Vec::new());
        expected.save_binary_state(&mut bytes).unwrap();
        v.get_controller().get_settings(v).save_binary_state(&mut saved).unwrap();
        assert_eq!(saved, bytes);

        // Without driven wheels this is 0 / 0, as in C++
        let controller = v.get_controller_as_mut::<WheeledVehicleController>().unwrap();
        controller.get_differentials_mut().clear();
        let controller = v.get_controller_as::<WheeledVehicleController>().unwrap();
        assert!(controller.get_wheel_speed_at_clutch(v).is_nan());
    });
}

/// Without contact a wheel has no slip and no friction. A vehicle with any forward input does not sleep, also when the
/// input is too small to speed up the engine.
#[test]
fn wheeled_no_contact_and_no_sleep() {
    let c = PhysicsTestContext::default();
    c.create_floor();
    let settings = VehicleSettings::default();
    let car = add_vehicle(&c, &settings);
    c.simulate(1.0, || {});

    // In neutral nothing turns the wheels, so that only the input keeps the car awake
    car.with(&c, |v| {
        let controller = v.get_controller_as_mut::<WheeledVehicleController>().unwrap();
        controller.get_transmission_mut().mode = ETransmissionMode::Manual;
        controller.get_transmission_mut().set(0, 1.0);
    });
    for forward in [1.0e-4, -1.0e-4] {
        car.set_driver_input(&c, forward, 0.0, 0.0, 0.0);
        c.system.get_body_interface().activate_body(car.body);
        c.simulate(6.0, || {});
        assert!(state(&c, car.body).4);
    }

    // A shift in progress keeps the car awake, without any input
    car.controller(&c, |controller| {
        controller.set_driver_input(0.0, 0.0, 0.0, 0.0);
        let transmission = controller.get_transmission_mut();
        transmission.mode = ETransmissionMode::Auto;
        assert!(controller.allow_sleep());
        controller.get_transmission_mut().update(1.0 / 60.0, 1000.0, 1.0, true);
        assert!(!controller.allow_sleep());
    });

    let slips = |c: &PhysicsTestContext| {
        car.controller(c, |controller| {
            controller
                .get_wheels()
                .iter()
                .map(|w| {
                    [w.longitudinal_slip, w.lateral_slip, w.combined_longitudinal_friction, w.combined_lateral_friction]
                })
                .collect::<Vec<_>>()
        })
    };
    car.set_driver_input(&c, 0.0, 1.0, 0.0, 0.0);
    c.system.get_body_interface().activate_body(car.body);
    c.system.get_body_interface().set_linear_velocity(car.body, Vec3::new(3.0, 0.0, 10.0));
    c.simulate_single_step();
    assert!(slips(&c).iter().flatten().all(|&value| value > 0.0));

    c.system.get_body_interface().set_position(car.body, RVec3::new(0.0, 10.0, 0.0), EActivation::Activate);
    c.simulate_single_step();
    assert_eq!(slips(&c), [[0.0; 4]; 4]);
}

/// A dynamic floor that is removed between two collision tests, which C++ cannot do: the wheels have no contact with it.
#[test]
fn wheeled_removed_contact_body() {
    let c = PhysicsTestContext::default();
    let floor = c.create_box(
        RVec3::new(0.0, -1.0, 0.0),
        Quat::identity(),
        EMotionType::Dynamic,
        EMotionQuality::Discrete,
        layers::MOVING,
        Vec3::new(100.0, 1.0, 100.0),
        EActivation::DontActivate,
    );
    c.system.get_body_interface().set_gravity_factor(floor, 0.0);
    let car = add_vehicle(&c, &VehicleSettings::default());
    c.simulate(1.0, || {});

    car.with(&c, |v| {
        v.set_num_steps_between_collision_test_active(0);
        v.set_num_steps_between_collision_test_inactive(0);
    });
    car.set_driver_input(&c, 1.0, 0.0, 0.0, 0.0);
    let bodies = c.system.get_body_interface();
    bodies.activate_body(car.body);
    c.simulate(0.5, || {});
    let slips = |c: &PhysicsTestContext| {
        car.controller(c, |controller| {
            controller
                .get_wheels()
                .iter()
                .map(|w| [w.longitudinal_slip, w.combined_longitudinal_friction])
                .collect::<Vec<_>>()
        })
    };
    assert!(slips(&c).iter().flatten().any(|&value| value > 0.0));

    bodies.remove_body(floor);
    c.simulate_single_step();
    assert_eq!(car.contacts(&c), [BodyID::INVALID; 4]);
    assert_eq!(slips(&c), [[0.0; 2]; 4]);
    bodies.destroy_body(floor);
}

/// C++ does not examine the indices that are changed after the controller was made.
#[test]
fn wheeled_bad_differential_index() {
    for index in [-2, 4] {
        let c = PhysicsTestContext::default();
        c.create_floor();
        let car = add_vehicle(&c, &VehicleSettings::default());
        c.simulate(1.0, || {});
        car.controller(&c, |controller| controller.get_differentials_mut()[0].right_wheel = index);
        car.set_driver_input(&c, 1.0, 0.0, 0.0, 0.0);
        c.system.get_body_interface().activate_body(car.body);
        let position = state(&c, car.body).0;
        c.simulate(1.0, || {});
        // It only settles on its suspension
        let moved = state(&c, car.body).0 - position;
        assert!(moved.get_x().abs() < 1.0e-2 && moved.get_z().abs() < 1.0e-2);
        car.with(&c, |v| {
            let controller = v.get_controller_as::<WheeledVehicleController>().unwrap();
            assert!(controller.get_wheel_speed_at_clutch(v).is_nan());
        });
    }
}

/// The inputs and the last delta time are part of the state.
#[test]
fn wheeled_restore_state() {
    let c = PhysicsTestContext::default();
    c.create_floor();
    let car = add_vehicle(&c, &VehicleSettings::default());
    car.set_driver_input(&c, 1.0, 0.1, 0.1, 0.0);
    c.system.get_body_interface().activate_body(car.body);
    c.simulate(2.0, || {});
    let mut saved = StateRecorder::default();
    c.system.save_state(&mut saved, EStateRecorderState::ALL, None).unwrap();
    let run = || {
        c.simulate_single_step();
        car.with(&c, |v| {
            let wheels: Vec<f32> = v.get_wheels().iter().map(Wheel::get_angular_velocity).collect();
            let controller = v.get_controller_as::<WheeledVehicleController>().unwrap();
            (wheels, controller.get_engine().get_current_rpm())
        })
    };
    let expected = run();

    car.controller(&c, |controller| controller.set_brake_input(1.0));
    assert_eq!(c.system.update(1.0 / 240.0, 1, &c.jobs), EPhysicsUpdateError::NONE);
    saved.rewind();
    c.system.restore_state(&mut saved, None).unwrap();
    car.controller(&c, |controller| assert_eq!(controller.get_brake_input(), 0.1));
    assert_eq!(run(), expected);
}

/// Both callbacks get the index of the wheel, and the tire callback the slips in their order.
#[test]
fn wheeled_callbacks() {
    let c = PhysicsTestContext::default();
    c.create_floor();
    let car = add_vehicle(&c, &VehicleSettings::default());
    c.simulate(1.0, || {});
    let tires = Arc::new(Mutex::new(Vec::new()));
    let record = tires.clone();
    car.with(&c, |v| {
        v.set_combine_friction(Some(Box::new(|wheel, longitudinal, lateral, _, _| {
            *longitudinal = 1.0 + wheel as f32;
            *lateral = 5.0 + wheel as f32;
        })));
        v.get_controller_as_mut::<WheeledVehicleController>().unwrap().set_tire_max_impulse_callback(Box::new(
            move |wheel, _, _, _, longitudinal_friction, lateral_friction, longitudinal_slip, lateral_slip, _| {
                let values = [longitudinal_friction, lateral_friction, longitudinal_slip, lateral_slip];
                record.lock().unwrap().push((wheel as usize, values));
            },
        ));
    });
    c.system.get_body_interface().activate_body(car.body);
    c.system.get_body_interface().set_linear_velocity(car.body, Vec3::new(3.0, 0.0, 10.0));
    c.simulate_single_step();
    let wheels = car.controller(&c, |controller| {
        controller
            .get_wheels()
            .iter()
            .map(|w| {
                [w.combined_longitudinal_friction, w.combined_lateral_friction, w.longitudinal_slip, w.lateral_slip]
            })
            .collect::<Vec<_>>()
    });
    for (i, w) in wheels.iter().enumerate() {
        assert_eq!(w[..2], [1.0 + i as f32, 5.0 + i as f32]);
        assert_ne!(w[2], w[3]);
    }
    let tires = tires.lock().unwrap();
    for i in 0..4 {
        assert!(tires.iter().any(|&(wheel, _)| wheel == i));
    }
    assert!(tires.iter().all(|&(wheel, values)| values == wheels[wheel]));
}

/// A brake torque that is just the torque that locks a wheel does not lock it.
#[test]
fn wheeled_brake_equal_to_locking_torque() {
    for k in 1..200 {
        let c = PhysicsTestContext::default();
        let car = add_vehicle(&c, &VehicleSettings::default());
        let w = k as f32 * 0.37;
        let inertia = WheelSettingsWV::default().inertia;
        let torque = w * inertia / c.delta_time;
        let expected = w - torque * c.delta_time / inertia;
        // The angular damping comes before the brake
        let damping = 1.0 - 0.2 * c.delta_time;
        let mut before = w / damping;
        for _ in 0..8 {
            if before * damping != w {
                before = if before * damping < w { before.next_up() } else { before.next_down() };
            }
        }
        // Rounding must leave the values that tell the two branches apart
        if expected == 0.0 || before * damping != w || torque / 1500.0 * 1500.0 != torque {
            continue;
        }
        car.controller(&c, |controller| {
            controller.get_transmission_mut().mode = ETransmissionMode::Manual;
            controller.set_brake_input(torque / 1500.0);
        });
        car.with(&c, |v| v.get_wheels_mut()[BR_WHEEL].set_angular_velocity(before));
        c.simulate_single_step();
        assert_eq!(car.with(&c, |v| v.get_wheels()[BR_WHEEL].get_angular_velocity()), expected);
        return;
    }
    panic!("no speed gives an equal torque");
}
