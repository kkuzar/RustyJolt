// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The saved bytes and the defaults of the settings of constraints.

use crate::{put, vec3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};

fn hash(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    o.u64(hash_bytes(bytes, HASH_SEED));
}

/// Writes the ObjectStream files, and again after reading them.
fn object_stream(o: &mut Out, settings: &dyn ConstraintSettings, factory: &Factory) {
    for stream_type in [EStreamType::Text, EStreamType::Binary] {
        let (mut bytes, mut again) = (Vec::new(), Vec::new());
        write_object(settings, stream_type, &mut bytes).unwrap();
        let read = read_object::<dyn TwoBodyConstraintSettings>(&bytes, factory).unwrap();
        write_object(&*read, stream_type, &mut again).unwrap();
        assert_eq!(bytes, again);
        hash(o, &bytes);
    }
}

fn binary(settings: &dyn ConstraintSettings) -> Vec<u8> {
    let mut bytes = Vec::new();
    settings.save_binary_state(&mut bytes).unwrap();
    bytes
}

/// The input is the binary state. It must be saved again with the same bytes, and the names and values of the ObjectStream
/// show that each byte went to the right member.
fn restored(i: &mut In, o: &mut Out, factory: &Factory) {
    i.u32(); // The seed for the values
    let length = i.u32() as usize;
    let mut bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    bytes.truncate(length);
    let settings = restore_constraint_settings(&mut StreamIn::new(&mut &bytes[..], factory)).unwrap();
    assert_eq!(binary(&*settings), bytes);
    object_stream(o, &*settings, factory);
}

#[test]
fn constraint_settings() {
    let g = Golden::load("phys.constraint_settings");
    let classes = [
        PointConstraintSettings::RTTI,
        FixedConstraintSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        ConeConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
        SliderConstraintSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        SixDOFConstraintSettings::RTTI,
        PulleyConstraintSettings::RTTI,
        GearConstraintSettings::RTTI,
        RackAndPinionConstraintSettings::RTTI,
    ];
    let mut factory = Factory::default();
    assert!(classes.iter().all(|class| factory.register(class)));
    g.check("defaults", |_, o| {
        let defaults = classes.map(|class| dynamic_cast::<dyn ConstraintSettings>(class.create.unwrap()()).unwrap());
        defaults.iter().for_each(|settings| hash(o, &binary(&**settings)));
        defaults.iter().for_each(|settings| object_stream(o, &**settings, &factory));
    });
    for class in classes {
        g.check(class.name.strip_suffix("ConstraintSettings").unwrap(), |i, o| restored(i, o, &factory));
    }
    g.check("set_ratio", |i, o| {
        let ([a, b], length) = ([i.i32(), i.i32()], i.f32());
        let (mut gear, mut rack) = (GearConstraintSettings::default(), RackAndPinionConstraintSettings::default());
        gear.set_ratio(a, b);
        rack.set_ratio(a, length, b);
        o.f32s(&[gear.ratio, rack.ratio]);
    });
    g.check("set_slider_axis", |i, o| {
        let mut settings = SliderConstraintSettings::default();
        settings.set_slider_axis(vec3(i));
        for axis in [settings.slider_axis1, settings.normal_axis1, settings.slider_axis2, settings.normal_axis2] {
            put(o, axis);
        }
    });
}
