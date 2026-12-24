// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the engine, gears and tracks.

use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};

/// The number of bytes, then the bytes, padded to 4.
fn bytes(o: &mut Out, mut bytes: Vec<u8>) {
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

/// The ObjectStream text and the binary state of settings. Both are read back.
fn settings<T: SerializableObject + HasRTTI + BinaryState + Default>(o: &mut Out, object: &T) {
    let mut factory = Factory::default();
    for class in [T::RTTI, LinearCurve::RTTI, LinearCurvePoint::RTTI] {
        assert!(factory.register(class));
    }
    let (mut text, mut again, mut binary, mut restored) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    write_object(object, EStreamType::Text, &mut text).unwrap();
    write_object(&*read_object::<T>(&text, &factory).unwrap(), EStreamType::Text, &mut again).unwrap();
    assert_eq!(text, again);
    object.save_binary_state(&mut binary).unwrap();
    let mut copy = T::default();
    copy.restore_binary_state(&mut StreamIn::without_factory(&mut &binary[..])).unwrap();
    copy.save_binary_state(&mut restored).unwrap();
    assert_eq!(binary, restored);
    bytes(o, text);
    bytes(o, binary);
}

fn state(o: &mut Out, save: impl FnOnce(&mut StateRecorder) -> std::io::Result<()>) {
    let mut recorder = StateRecorder::default();
    save(&mut recorder).unwrap();
    bytes(o, recorder.get_data().to_vec());
}

fn engine_settings(i: &mut In) -> VehicleEngineSettings {
    let mut s = VehicleEngineSettings { max_torque: i.f32(), min_rpm: i.f32(), ..Default::default() };
    s.max_rpm = s.min_rpm + i.f32();
    let points = i.i32();
    if points >= 0 {
        s.normalized_torque = LinearCurve::default();
        let mut x = 0.0;
        for _ in 0..points {
            x += i.f32();
            s.normalized_torque.add_point(x, i.f32());
        }
    }
    s.inertia = i.f32();
    i.i32();
    s.angular_damping = i.f32();
    s
}

fn engine(settings: VehicleEngineSettings) -> VehicleEngine {
    let mut engine = VehicleEngine::new(settings);
    engine.set_current_rpm(engine.min_rpm);
    engine
}

fn transmission_settings(i: &mut In) -> VehicleTransmissionSettings {
    let mode = if i.i32() == 0 { ETransmissionMode::Manual } else { ETransmissionMode::Auto };
    let (forward, reverse) = (i.i32(), i.i32());
    let gear_ratios = (0..forward).map(|_| i.f32()).collect();
    let reverse_gear_ratios = (0..reverse).map(|_| i.f32()).collect();
    let time = |i: &mut In| if i.i32() == 0 { 0.0 } else { i.f32() };
    VehicleTransmissionSettings {
        mode,
        gear_ratios,
        reverse_gear_ratios,
        switch_time: time(i),
        clutch_release_time: time(i),
        switch_latency: time(i),
        shift_up_rpm: i.f32(),
        shift_down_rpm: i.f32(),
        clutch_strength: i.f32(),
    }
}

fn delta_time(i: &mut In) -> f32 {
    [1.0 / 60.0, 1.0 / 30.0, 1.0 / 120.0, 0.1, 0.5][i.i32() as usize]
}

fn drive(i: &mut In, o: &mut Out) {
    let settings = VehicleEngineSettings { angular_damping: i.f32(), ..Default::default() };
    let mut engine_ = engine(settings);
    let mut transmission = VehicleTransmission::new(transmission_settings(i));
    transmission.mode = ETransmissionMode::Auto;
    let delta_time = delta_time(i);
    let mut old_gear = 0;
    for segment in 0..10 {
        let forward = match i.i32() {
            0..5 => 1.0,
            5..7 => -1.0,
            7 => 0.0,
            8 => -0.0,
            _ => i.f32(),
        };
        let gas = if i.i32() == 0 { 0.0 } else { i.f32() };
        // Both branches of the oracle draw one number
        i.i32();
        let load = i.f32();
        let can_shift_up = i.i32() != 0;
        let jump = i.i32();
        let clutch = i.f32();
        if segment == 5 {
            let mut recorder = StateRecorder::default();
            transmission.save_state(&mut recorder).unwrap();
            engine_.save_state(&mut recorder).unwrap();
            bytes(o, recorder.get_data().to_vec());
            let mut copy = VehicleTransmission::new(transmission.settings.clone());
            copy.restore_state(&mut recorder).unwrap();
            transmission = copy;
            let mut engine_copy = engine(engine_.settings.clone());
            engine_copy.restore_state(&mut recorder).unwrap();
            engine_ = engine_copy;
        }
        for step in 0..60 {
            engine_.apply_damping(delta_time);
            engine_.apply_torque(engine_.get_torque(gas * transmission.get_clutch_friction()) - load, delta_time);
            if step == 30 && jump < 2 {
                let rpm = if jump == 0 { transmission.shift_up_rpm } else { transmission.shift_down_rpm };
                engine_.set_current_rpm(rpm);
            }
            if step == 5 && jump == 2 {
                transmission.set(transmission.get_current_gear(), clutch);
            }
            transmission.update(delta_time, engine_.get_current_rpm(), forward, can_shift_up);
            let gear = transmission.get_current_gear();
            o.f32(engine_.get_current_rpm());
            if transmission.get_clutch_friction() != 1.0 {
                o.f32(transmission.get_clutch_friction());
            }
            let flags = [transmission.is_switching_gear(), transmission.allow_sleep(), engine_.allow_sleep()];
            o.u32((gear + 16) as u32 | flags.iter().rev().fold(0, |f, &b| f << 1 | u32::from(b)) << 8);
            if gear != old_gear {
                o.f32(transmission.get_current_ratio());
            }
            old_gear = gear;
        }
    }
}

fn manual(i: &mut In, o: &mut Out) {
    let mut transmission = VehicleTransmission::new(transmission_settings(i));
    transmission.mode = ETransmissionMode::Manual;
    let delta_time = delta_time(i);
    let write = |o: &mut Out, t: &VehicleTransmission| {
        o.u32(t.get_current_gear() as u32);
        o.f32(t.get_clutch_friction());
        o.f32(t.get_current_ratio());
        o.bool(t.is_switching_gear());
        o.bool(t.allow_sleep());
    };
    write(o, &transmission);
    for _ in 0..32 {
        transmission.set(i.i32(), i.f32());
        let (rpm, forward) = (i.f32(), i.f32());
        transmission.update(delta_time, rpm, forward, true);
        write(o, &transmission);
    }
    state(o, |s| transmission.save_state(s));
}

fn engine_run(i: &mut In, o: &mut Out) {
    let mut engine = engine(engine_settings(i));
    let delta_time = delta_time(i);
    o.f32(engine.get_current_rpm());
    o.bool(engine.allow_sleep());
    o.f32(VehicleEngine::ANGULAR_VELOCITY_TO_RPM);
    for _ in 0..100 {
        let acceleration = i.f32();
        let mut torque = 0.0;
        match i.i32() {
            0 => engine.set_current_rpm(i.f32()),
            1 => torque = i.f32(),
            2 => engine.set_current_rpm(1.01 * engine.min_rpm),
            3 => engine.set_current_rpm(i.f32()),
            _ => torque = engine.get_torque(acceleration) - i.f32(),
        }
        o.f32(engine.get_torque(acceleration));
        o.f32(engine.get_angular_velocity());
        o.bool(engine.allow_sleep());
        engine.apply_torque(torque, delta_time);
        o.f32(engine.get_current_rpm());
        engine.apply_damping(delta_time);
        o.f32(engine.get_current_rpm());
        o.bool(engine.allow_sleep());
    }
    state(o, |s| engine.save_state(s));
}

#[test]
fn vehicle_engine() {
    let golden = Golden::load("phys.vehicle_engine");
    golden.check("run", engine_run);
    golden.check("settings", |i, o| {
        settings(o, &VehicleEngineSettings::default());
        settings(o, &engine_settings(i));
    });
}

#[test]
fn vehicle_transmission() {
    let golden = Golden::load("phys.vehicle_transmission");
    golden.check("drive", drive);
    golden.check("manual", manual);
    golden.check("settings", |i, o| {
        settings(o, &VehicleTransmissionSettings::default());
        settings(o, &transmission_settings(i));
    });
}

#[test]
fn vehicle_differential() {
    let golden = Golden::load("phys.vehicle_differential");
    golden.check("torque_ratio", |i, o| {
        let mut s = VehicleDifferentialSettings::default();
        for _ in 0..32 {
            s.left_right_split = match i.i32() {
                0 => 0.0,
                1 => 1.0,
                2 => 0.5,
                _ => i.f32(),
            };
            s.limited_slip_ratio = match i.i32() {
                0 => f32::MAX,
                1 => 1.0 + f32::EPSILON,
                2 => f32::INFINITY,
                _ => i.f32(),
            };
            let mut left = i.f32();
            let mut right = if i.i32() == 0 {
                -left
            } else if i.i32() == 0 {
                left * i.f32()
            } else {
                i.f32()
            };
            if left.is_infinite() && right.is_infinite() {
                right = 1.0;
            }
            match i.i32() {
                0 => left = f32::NAN,
                1 => right = f32::NAN,
                _ => {}
            }
            let (l, r) = s.calculate_torque_ratio(left, right);
            o.f32(l);
            o.f32(r);
        }
    });
    golden.check("settings", |i, o| {
        let mut d = VehicleDifferentialSettings::default();
        settings(o, &d);
        d = VehicleDifferentialSettings {
            left_wheel: i.i32(),
            right_wheel: i.i32(),
            differential_ratio: i.f32(),
            left_right_split: i.f32(),
            limited_slip_ratio: i.f32(),
            engine_torque_ratio: i.f32(),
        };
        settings(o, &d);
        let mut bar = VehicleAntiRollBar::default();
        settings(o, &bar);
        bar = VehicleAntiRollBar { left_wheel: i.i32(), right_wheel: i.i32(), stiffness: i.f32() };
        settings(o, &bar);
        let mut track = VehicleTrack::default();
        settings(o, &track.settings);
        state(o, |s| track.save_state(s));
        track.driven_wheel = i.u32();
        let wheels = i.i32();
        track.wheels = (0..wheels).map(|_| i.u32()).collect();
        track.inertia = i.f32();
        track.angular_damping = i.f32();
        track.max_brake_torque = i.f32();
        track.differential_ratio = i.f32();
        track.angular_velocity = i.f32();
        settings(o, &track.settings);
        state(o, |s| track.save_state(s));
    });
}

/// What C++ leaves undefined, so that the oracle cannot record it.
#[test]
fn vehicle_drive_train_bad_input() {
    let mut transmission = VehicleTransmission::new(VehicleTransmissionSettings {
        gear_ratios: Vec::new(),
        reverse_gear_ratios: Vec::new(),
        ..Default::default()
    });
    for gear in [i32::MIN, -1, 1, i32::MAX] {
        transmission.set(gear, 1.0);
        assert_eq!(transmission.get_current_ratio(), 0.0);
    }
    // A mode that does not exist
    let mut bytes = Vec::new();
    VehicleTransmissionSettings::default().save_binary_state(&mut bytes).unwrap();
    bytes[0] = 2;
    let mut settings = VehicleTransmissionSettings::default();
    assert!(settings.restore_binary_state(&mut StreamIn::without_factory(&mut &bytes[..])).is_err());
}
