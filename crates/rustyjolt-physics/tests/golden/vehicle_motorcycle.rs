// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the motorcycle controller.

use rustyjolt_math::Vec3;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// The number of bytes, then the bytes, padded to 4.
fn bytes(o: &mut Out, mut bytes: Vec<u8>) {
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

fn binary(o: &mut Out, settings: &dyn VehicleControllerSettings) -> Vec<u8> {
    let mut binary = Vec::new();
    settings.save_binary_state(&mut binary).unwrap();
    bytes(o, binary.clone());
    binary
}

/// The ObjectStream text and the binary state. Both are read back.
fn settings(o: &mut Out, object: &MotorcycleControllerSettings) {
    let mut factory = Factory::default();
    for class in [MotorcycleControllerSettings::RTTI, LinearCurve::RTTI, LinearCurvePoint::RTTI] {
        assert!(factory.register(class));
    }
    let (mut text, mut again, mut restored) = (Vec::new(), Vec::new(), Vec::new());
    write_object(object, EStreamType::Text, &mut text).unwrap();
    let read = read_object::<MotorcycleControllerSettings>(&text, &factory).unwrap();
    write_object(&*read, EStreamType::Text, &mut again).unwrap();
    assert_eq!(text, again);
    bytes(o, text);
    let binary = binary(o, object);
    let mut copy = MotorcycleControllerSettings::default();
    copy.restore_binary_state(&mut StreamIn::without_factory(&mut &binary[4..])).unwrap();
    copy.save_binary_state(&mut restored).unwrap();
    assert_eq!(binary, restored);
}

fn vector(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn random_settings(i: &mut In) -> MotorcycleControllerSettings {
    let mut s = MotorcycleControllerSettings::default();
    s.base.engine.max_torque = i.f32();
    s.base.transmission.clutch_strength = i.f32();
    s.base.differentials = (0..i.i32())
        .map(|_| VehicleDifferentialSettings {
            left_wheel: i.i32(),
            right_wheel: i.i32(),
            differential_ratio: i.f32(),
            ..Default::default()
        })
        .collect();
    s.base.differential_limited_slip_ratio = i.f32();
    s.max_lean_angle = i.f32();
    s.lean_spring_constant = i.f32();
    s.lean_spring_damping = i.f32();
    s.lean_spring_integration_coefficient = i.f32();
    s.lean_spring_integration_coefficient_decay = i.f32();
    s.lean_smoothing_factor = i.f32();
    s
}

#[test]
fn vehicle_motorcycle_settings() {
    let golden = Golden::load("phys.vehicle_motorcycle_settings");
    golden.check("settings", |i, o| {
        settings(o, &Default::default());
        settings(o, &random_settings(i));
    });
    golden.check("controller", |i, o| {
        let mut constraint = VehicleConstraintSettings { forward: vector(i), ..Default::default() };
        constraint.wheels = (0..i.i32())
            .map(|_| {
                let base = WheelSettingsBase {
                    position: vector(i),
                    suspension_direction: vector(i),
                    suspension_max_length: i.f32(),
                    enable_suspension_force_point: i.i32() == 0,
                    suspension_force_point: vector(i),
                    ..Default::default()
                };
                Some(Arc::new(WheelSettingsWV { base, ..Default::default() }) as Arc<dyn WheelSettings>)
            })
            .collect();
        let mut controller = random_settings(i);
        controller.base.differentials.clear();
        constraint.controller = Some(Arc::new(controller));
        let mut vehicle = VehicleConstraint::new(Body::fixed_to_world(), &constraint).unwrap();
        o.f32(vehicle.get_controller_as::<MotorcycleController>().unwrap().get_wheel_base(&vehicle));

        let controller = vehicle.get_controller_as_mut::<MotorcycleController>().unwrap();
        controller.set_lean_spring_constant(i.f32());
        controller.set_lean_spring_damping(i.f32());
        controller.set_lean_spring_integration_coefficient(i.f32());
        controller.set_lean_spring_integration_coefficient_decay(i.f32());
        controller.set_lean_smoothing_factor(i.f32());
        o.f32s(&[
            controller.get_lean_spring_constant(),
            controller.get_lean_spring_damping(),
            controller.get_lean_spring_integration_coefficient(),
            controller.get_lean_spring_integration_coefficient_decay(),
            controller.get_lean_smoothing_factor(),
        ]);
        controller.enable_lean_controller(i.i32() == 0);
        controller.enable_lean_steering_limit(i.i32() == 0);
        o.bool(controller.is_lean_controller_enabled());
        o.bool(controller.is_lean_steering_limit_enabled());
        binary(o, &*vehicle.get_controller().get_settings(&vehicle));
    });
}
