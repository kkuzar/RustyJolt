// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the vehicles draw. See `oracle/src/PhysDrawVehicles.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use super::draw_logger::DrawLogger;
use super::vec3;
use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Wheeled,
    Motorcycle,
    Tracked,
}

fn wheel(i: &mut In, index: usize, kind: Kind) -> WheelSettingsBase {
    let is_motorcycle = kind == Kind::Motorcycle;
    let x = if is_motorcycle { 0.0 } else { [0.9, -0.9][index % 2] };
    let z = if index < if is_motorcycle { 1 } else { 2 } { 1.4 } else { -1.4 };
    let position = Vec3::new(x, -0.2, z) + vec3(i);
    let suspension_direction = (Vec3::new(0.0, -1.0, 0.0) + vec3(i)).normalized();
    let steering_axis = (Vec3::new(0.0, 1.0, 0.0) + vec3(i)).normalized();
    let suspension_min_length = i.f32();
    let suspension_max_length = suspension_min_length + if i.i32() == 0 { 0.0 } else { i.f32() };
    let (radius, width) = (i.f32(), i.f32());
    WheelSettingsBase {
        position,
        suspension_direction,
        steering_axis,
        suspension_min_length,
        suspension_max_length,
        radius,
        width,
        ..Default::default()
    }
}

/// Some values. The others stay: they are not the same for each controller.
fn engine(i: &mut In, engine: &mut VehicleEngineSettings, transmission: &mut VehicleTransmissionSettings) {
    (engine.min_rpm, engine.max_rpm) = (i.f32(), i.f32());
    transmission.mode = if i.i32() == 0 { ETransmissionMode::Manual } else { ETransmissionMode::Auto };
    (transmission.shift_down_rpm, transmission.shift_up_rpm) = (i.f32(), i.f32());
}

fn settings(i: &mut In, kind: Kind) -> VehicleConstraintSettings {
    let mut settings = VehicleConstraintSettings::default();
    settings.base.draw_constraint_size = i.f32();
    for index in 0..if kind == Kind::Motorcycle { 2 } else { 4 } {
        let base = wheel(i, index, kind);
        settings.wheels.push(Some(if kind == Kind::Tracked {
            Arc::new(WheelSettingsTV { base, ..Default::default() })
        } else {
            Arc::new(WheelSettingsWV { base, ..Default::default() })
        }));
    }
    settings.controller = Some(if kind == Kind::Tracked {
        let mut controller = TrackedVehicleControllerSettings::default();
        engine(i, &mut controller.engine, &mut controller.transmission);
        for (t, track) in (0..).zip(&mut controller.tracks) {
            track.wheels = vec![t, t + 2];
            track.driven_wheel = t + 2 * i.u32();
        }
        Arc::new(controller)
    } else {
        let is_motorcycle = kind == Kind::Motorcycle;
        let mut motorcycle = MotorcycleControllerSettings::default();
        engine(i, &mut motorcycle.base.engine, &mut motorcycle.base.transmission);
        let left_wheel = if is_motorcycle { -1 } else { 0 };
        motorcycle.base.differentials =
            vec![VehicleDifferentialSettings { left_wheel, right_wheel: 1, ..Default::default() }];
        if is_motorcycle { Arc::new(motorcycle) } else { Arc::new(motorcycle.base) }
    });
    settings
}

/// The wheeled controller, also that of a motorcycle.
fn wheeled(vehicle: &mut VehicleConstraint, kind: Kind) -> &mut WheeledVehicleController {
    if kind == Kind::Motorcycle {
        vehicle.get_controller_as_mut::<MotorcycleController>().unwrap()
    } else {
        vehicle.get_controller_as_mut().unwrap()
    }
}

fn draw(i: &mut In, o: &mut Out, kind: Kind) {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 4,
        num_body_mutexes: 0,
        max_body_pairs: 16,
        max_contact_constraints: 16,
        broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let bodies = system.get_body_interface();

    let base = vec3(i);
    let [x, y, z] = i.f32s();
    let tilt = Quat::new(x, y, z, 1.0).normalized();
    let center = vec3(i);
    let velocity = vec3(i);
    let make_box = |x, y, z| Shape::from(BoxShape::new(Vec3::new(x, y, z), DEFAULT_CONVEX_RADIUS, None).unwrap());
    let (floor, layer) = (RVec3::from(base - Vec3::new(0.0, 2.0, 0.0)), ObjectLayer::default());
    let floor =
        BodyCreationSettings::new(make_box(50.0, 1.0, 50.0), floor, Quat::identity(), EMotionType::Static, layer);
    bodies.create_and_add_body(&floor, EActivation::DontActivate).unwrap();
    let shape = make_box(if kind == Kind::Motorcycle { 0.2 } else { 0.9 }, 0.2, 1.5);
    let shape = OffsetCenterOfMassShape::new(shape, center).unwrap();
    let mut body = BodyCreationSettings::new(shape, base.into(), tilt, EMotionType::Dynamic, layer);
    body.linear_velocity = velocity;
    let body = bodies.create_and_add_body(&body, EActivation::Activate).unwrap();

    let settings = settings(i, kind);
    let mut vehicle = {
        let lock = system.get_body_lock_interface().read(body).unwrap();
        VehicleConstraint::new(lock.body(), &settings).unwrap()
    };
    let tester = VehicleCollisionTesterRay::new(layer, Vec3::axis_y(), degrees_to_radians(80.0));
    vehicle.set_vehicle_collision_tester(Arc::new(tester));

    let [forward, a, b] = i.f32s();
    let brake = if i.i32() == 0 { i.f32() } else { 0.0 };
    let (gear, clutch) = (i.i32(), i.f32());
    if kind == Kind::Tracked {
        let controller = vehicle.get_controller_as_mut::<TrackedVehicleController>().unwrap();
        controller.set_driver_input(forward, a, b, brake);
        controller.get_transmission_mut().set(gear, clutch);
    } else {
        let controller = wheeled(&mut vehicle, kind);
        controller.set_driver_input(forward, a, b, brake);
        controller.get_transmission_mut().set(gear, clutch);
    }
    let id = system.add_constraint(Box::new(vehicle));
    system.add_step_listener(Arc::new(VehicleStepListener(id)));

    let pool = JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(1))).unwrap();
    let jobs = pool.job_system();
    for _ in 0..i.i32() {
        assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    }

    system.with_constraint_as(id, |vehicle: &mut VehicleConstraint| {
        let meter = (i.i32() == 0).then(|| (vec3(i), i.f32()));
        let rpm = (i.i32() == 0).then(|| i.f32());
        if kind == Kind::Tracked {
            let controller = vehicle.get_controller_as_mut::<TrackedVehicleController>().unwrap();
            meter.into_iter().for_each(|(position, size)| controller.set_rpm_meter(position, size));
            rpm.into_iter().for_each(|rpm| controller.get_engine_mut().set_current_rpm(rpm));
        } else {
            let controller = wheeled(vehicle, kind);
            meter.into_iter().for_each(|(position, size)| controller.set_rpm_meter(position, size));
            rpm.into_iter().for_each(|rpm| controller.get_engine_mut().set_current_rpm(rpm));
        }
    });
    let logger = DrawLogger::new();
    system.draw_constraints(logger.dynamic());
    system.draw_constraint_limits(logger.dynamic());
    logger.result(o);
    system.with_constraint_as(id, |vehicle: &mut VehicleConstraint| {
        for wheel in vehicle.get_wheels() {
            o.f32s(&[wheel.get_angular_velocity(), wheel.get_rotation_angle(), wheel.get_suspension_length()]);
        }
    });
}

fn meter(i: &mut In, o: &mut Out) {
    let (min_rpm, max_rpm) = (i.f32(), i.f32());
    let mut engine = VehicleEngine::new(VehicleEngineSettings { min_rpm, max_rpm, ..Default::default() });
    let (down, up) = (i.f32(), i.f32());
    engine.set_current_rpm(match i.i32() {
        0 => down,
        1 => up,
        _ => i.f32(),
    });
    let (position, forward) = (vec3(i), vec3(i));
    let logger = DrawLogger::new();
    let perpendicular = forward.get_normalized_perpendicular();
    engine.draw_rpm(logger.dynamic(), position.into(), forward, perpendicular, i.f32(), down, up);
    logger.result(o);
    o.f32(engine.convert_rpm_to_angle(down));
}

#[test]
fn draw_vehicles() {
    let golden = Golden::load("phys.draw_vehicles");
    golden.check("meter", meter);
    golden.check("wheeled", |i, o| draw(i, o, Kind::Wheeled));
    golden.check("motorcycle", |i, o| draw(i, o, Kind::Motorcycle));
    golden.check("tracked", |i, o| draw(i, o, Kind::Tracked));
}
