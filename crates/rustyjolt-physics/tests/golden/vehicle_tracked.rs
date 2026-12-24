// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the tracked controller. The step of the controller is compared in `trace_vehicle_tracked.rs`.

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

fn factory() -> Factory {
    let mut factory = Factory::default();
    for class in [
        WheelSettingsTV::RTTI,
        TrackedVehicleControllerSettings::RTTI,
        VehicleEngineSettings::RTTI,
        VehicleTransmissionSettings::RTTI,
        VehicleTrackSettings::RTTI,
        LinearCurve::RTTI,
        LinearCurvePoint::RTTI,
    ] {
        assert!(factory.register(class));
    }
    factory
}

/// The ObjectStream text, which is read back.
fn text<T: SerializableObject + HasRTTI>(o: &mut Out, object: &T) {
    let (mut text, mut again) = (Vec::new(), Vec::new());
    write_object(object, EStreamType::Text, &mut text).unwrap();
    write_object(&*read_object::<T>(&text, &factory()).unwrap(), EStreamType::Text, &mut again).unwrap();
    assert_eq!(text, again);
    bytes(o, text);
}

fn wheel(o: &mut Out, settings: &WheelSettingsTV) {
    text(o, settings);
    let (mut binary, mut restored) = (Vec::new(), Vec::new());
    settings.save_binary_state(&mut binary).unwrap();
    let mut copy = WheelSettingsTV::default();
    copy.restore_binary_state(&mut StreamIn::without_factory(&mut &binary[..])).unwrap();
    copy.save_binary_state(&mut restored).unwrap();
    assert_eq!(binary, restored);
    bytes(o, binary);
}

fn controller_settings(o: &mut Out, settings: &TrackedVehicleControllerSettings) {
    text(o, settings);
    let (mut binary, mut restored) = (Vec::new(), Vec::new());
    settings.save_binary_state(&mut binary).unwrap();
    let mut copy = TrackedVehicleControllerSettings::default();
    // Without the hash of the class
    copy.restore_binary_state(&mut StreamIn::without_factory(&mut &binary[4..])).unwrap();
    copy.save_binary_state(&mut restored).unwrap();
    assert_eq!(binary, restored);
    bytes(o, binary);
}

/// As `sRandom` of the oracle.
fn random(i: &mut In) -> TrackedVehicleControllerSettings {
    let mut s = TrackedVehicleControllerSettings::default();
    s.engine.max_torque = i.f32();
    s.engine.min_rpm = i.f32();
    s.engine.max_rpm = i.f32();
    s.engine.inertia = i.f32();
    s.engine.angular_damping = i.f32();
    let t = &mut s.transmission;
    t.mode = if i.i32() == 0 { ETransmissionMode::Manual } else { ETransmissionMode::Auto };
    t.gear_ratios = vec![i.f32()];
    t.reverse_gear_ratios = vec![i.f32(), i.f32()];
    t.switch_time = i.f32();
    t.clutch_release_time = i.f32();
    t.switch_latency = i.f32();
    t.shift_up_rpm = i.f32();
    t.shift_down_rpm = i.f32();
    t.clutch_strength = i.f32();
    for t in &mut s.tracks {
        t.driven_wheel = i.i32() as u32;
        t.wheels = (0..i.i32()).map(|_| i.i32() as u32).collect();
        t.inertia = i.f32();
        t.angular_damping = i.f32();
        t.max_brake_torque = i.f32();
        t.differential_ratio = i.f32();
    }
    s
}

#[test]
fn vehicle_tracked_settings() {
    let g = Golden::load("phys.vehicle_tracked_settings");
    g.check("wheel", |i, o| {
        let mut settings = WheelSettingsTV::default();
        wheel(o, &settings);
        let [x, y, z] = i.f32s();
        settings.base.position = rustyjolt_math::Vec3::new(x, y, z);
        settings.base.radius = i.f32();
        settings.longitudinal_friction = i.f32();
        settings.lateral_friction = i.f32();
        wheel(o, &settings);
    });
    g.check("settings", |i, o| {
        controller_settings(o, &TrackedVehicleControllerSettings::default());
        controller_settings(o, &random(i));
    });
    g.check("controller", |i, o| {
        let mut settings = random(i);
        for w in 0..4 {
            settings.tracks[i.i32() as usize].wheels.push(w);
        }
        controller_settings(o, &settings);
        let vehicle = vehicle(settings, 4).unwrap();
        let controller = vehicle.get_controller_as::<TrackedVehicleController>().unwrap();
        let again = controller.get_settings(&vehicle);
        let again = dynamic_cast::<TrackedVehicleControllerSettings>(again.as_object()).unwrap();
        controller_settings(o, &again);
        let mut recorder = StateRecorder::default();
        controller.save_state(&mut recorder).unwrap();
        bytes(o, recorder.get_data().to_vec());
    });
}

fn vehicle(settings: TrackedVehicleControllerSettings, wheels: usize) -> Result<VehicleConstraint, VehicleError> {
    let wheel: Arc<dyn WheelSettings> = Arc::new(WheelSettingsTV::default());
    let settings = VehicleConstraintSettings {
        wheels: vec![Some(wheel); wheels],
        controller: Some(Arc::new(settings)),
        ..Default::default()
    };
    VehicleConstraint::new(Body::fixed_to_world(), &settings)
}

/// What C++ reads outside of an array for, and a wheel of another class.
#[test]
fn vehicle_tracked_errors() {
    let settings = |driven: u32, left: &[u32], right: &[u32]| {
        let mut s = TrackedVehicleControllerSettings::default();
        s.tracks[0].wheels = left.to_vec();
        s.tracks[1].driven_wheel = driven;
        s.tracks[1].wheels = right.to_vec();
        s
    };
    let error = |s| vehicle(s, 2).err();
    assert_eq!(error(settings(1, &[0], &[1])), None);
    assert_eq!(error(settings(2, &[0], &[1])), Some(VehicleError::Track(1)));
    assert_eq!(error(settings(2, &[0, 1], &[])), None);
    assert_eq!(error(settings(1, &[0, 2], &[1])), Some(VehicleError::Track(0)));
    assert_eq!(error(settings(1, &[0], &[1, u32::MAX])), Some(VehicleError::Track(1)));
    assert_eq!(error(settings(1, &[0], &[])), Some(VehicleError::Wheel(1)));
    assert_eq!(error(settings(1, &[1], &[1])), Some(VehicleError::Wheel(0)));

    let other = VehicleConstraintSettings {
        wheels: vec![Some(Arc::new(WheelSettingsTV::default())), Some(Arc::new(WheelSettingsBase::default()))],
        controller: Some(Arc::new(settings(1, &[0], &[1]))),
        ..Default::default()
    };
    assert_eq!(VehicleConstraint::new(Body::fixed_to_world(), &other).err(), Some(VehicleError::Wheel(1)));
}
