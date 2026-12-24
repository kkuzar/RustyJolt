// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the settings of the wheeled controller.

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

/// The ObjectStream text of an object, which is read back.
fn text<T: SerializableObject + HasRTTI + Default>(o: &mut Out, object: &T) {
    let mut factory = Factory::default();
    assert!(factory.register(T::RTTI));
    let (mut first, mut again) = (Vec::new(), Vec::new());
    write_object(object, EStreamType::Text, &mut first).unwrap();
    write_object(&*read_object::<T>(&first, &factory).unwrap(), EStreamType::Text, &mut again).unwrap();
    assert_eq!(first, again);
    bytes(o, first);
}

fn wheel(o: &mut Out, object: &WheelSettingsWV) {
    text(o, object);
    let (mut binary, mut restored) = (Vec::new(), Vec::new());
    object.save_binary_state(&mut binary).unwrap();
    let mut copy = WheelSettingsWV::default();
    copy.restore_binary_state(&mut StreamIn::without_factory(&mut &binary[..])).unwrap();
    copy.save_binary_state(&mut restored).unwrap();
    assert_eq!(binary, restored);
    bytes(o, binary);
}

fn controller(o: &mut Out, object: &WheeledVehicleControllerSettings) {
    text(o, object);
    let (mut binary, mut restored) = (Vec::new(), Vec::new());
    object.save_binary_state(&mut binary).unwrap();
    let mut copy = WheeledVehicleControllerSettings::default();
    // Without the hash
    copy.restore_binary_state(&mut StreamIn::without_factory(&mut &binary[4..])).unwrap();
    copy.save_binary_state(&mut restored).unwrap();
    assert_eq!(binary, restored);
    bytes(o, binary);
}

fn curve(i: &mut In, curve: &mut LinearCurve) {
    let points = i.i32();
    if points >= 0 {
        *curve = LinearCurve::default();
        for _ in 0..points {
            curve.add_point(i.f32(), i.f32());
        }
    }
}

fn wheel_settings(i: &mut In) -> WheelSettingsWV {
    let vec3 = |i: &mut In| {
        let [x, y, z] = i.f32s();
        Vec3::new(x, y, z)
    };
    let mut s = WheelSettingsWV {
        base: WheelSettingsBase {
            position: vec3(i),
            suspension_force_point: vec3(i),
            suspension_direction: vec3(i),
            steering_axis: vec3(i),
            wheel_up: vec3(i),
            wheel_forward: vec3(i),
            suspension_min_length: i.f32(),
            suspension_max_length: i.f32(),
            suspension_preload_length: i.f32(),
            suspension_spring: {
                let mode = [
                    ESpringMode::FrequencyAndDamping,
                    ESpringMode::StiffnessAndDamping,
                    ESpringMode::MassNormalizedStiffnessAndDamping,
                ][i.i32() as usize];
                SpringSettings::new(mode, i.f32(), i.f32())
            },
            radius: i.f32(),
            width: i.f32(),
            enable_suspension_force_point: i.i32() != 0,
        },
        inertia: i.f32(),
        angular_damping: i.f32(),
        max_steer_angle: i.f32(),
        ..Default::default()
    };
    curve(i, &mut s.longitudinal_friction);
    curve(i, &mut s.lateral_friction);
    s.max_brake_torque = i.f32();
    s.max_hand_brake_torque = i.f32();
    s
}

fn controller_settings(i: &mut In) -> WheeledVehicleControllerSettings {
    let mut s = WheeledVehicleControllerSettings::default();
    s.engine.max_torque = i.f32();
    s.engine.min_rpm = i.f32();
    s.engine.max_rpm = i.f32();
    curve(i, &mut s.engine.normalized_torque);
    s.engine.inertia = i.f32();
    s.engine.angular_damping = i.f32();
    let t = &mut s.transmission;
    t.mode = if i.i32() == 0 { ETransmissionMode::Manual } else { ETransmissionMode::Auto };
    t.gear_ratios = (0..i.i32()).map(|_| i.f32()).collect();
    t.reverse_gear_ratios = (0..i.i32()).map(|_| i.f32()).collect();
    t.switch_time = i.f32();
    t.clutch_release_time = i.f32();
    t.switch_latency = i.f32();
    t.shift_up_rpm = i.f32();
    t.shift_down_rpm = i.f32();
    t.clutch_strength = i.f32();
    for _ in 0..i.i32() {
        s.differentials.push(VehicleDifferentialSettings {
            left_wheel: i.i32(),
            right_wheel: i.i32(),
            differential_ratio: i.f32(),
            left_right_split: i.f32(),
            limited_slip_ratio: i.f32(),
            engine_torque_ratio: i.f32(),
        });
    }
    let ratio = i.f32();
    s.differential_limited_slip_ratio = if i.i32() == 0 { f32::MAX } else { ratio };
    s
}

#[test]
fn vehicle_wheeled_settings() {
    let golden = Golden::load("phys.vehicle_wheeled_settings");
    golden.check("wheel", |i, o| {
        wheel(o, &WheelSettingsWV::default());
        wheel(o, &wheel_settings(i));
    });
    golden.check("controller", |i, o| {
        controller(o, &WheeledVehicleControllerSettings::default());
        controller(o, &controller_settings(i));
    });
}

/// What C++ does not check: the class of the wheels and the wheel indices.
#[test]
fn vehicle_wheeled_bad_input() {
    let wheel: Arc<dyn WheelSettings> = Arc::new(WheelSettingsWV::default());
    let other: Arc<dyn WheelSettings> = Arc::new(WheelSettingsBase::default());
    let mut settings = WheeledVehicleControllerSettings::default();
    let error = |settings: &WheeledVehicleControllerSettings, wheels: &[Arc<dyn WheelSettings>]| {
        settings.construct_controller(wheels).err()
    };
    assert_eq!(error(&settings, &[wheel.clone(), other]), Some(VehicleError::Wheel(1)));
    let wheels = [wheel.clone(), wheel];
    assert_eq!(error(&settings, &wheels), None);
    for (left_wheel, right_wheel, valid) in [(-1, 1, true), (1, -1, true), (2, 0, false), (0, -2, false)] {
        settings.differentials =
            vec![Default::default(), VehicleDifferentialSettings { left_wheel, right_wheel, ..Default::default() }];
        assert_eq!(error(&settings, &wheels), (!valid).then_some(VehicleError::Differential(1)));
    }
}
