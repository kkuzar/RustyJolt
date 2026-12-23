// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Saved settings of constraints that are wrong, or that someone made to do harm.

use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::Random;
use std::io::{ErrorKind, Result};
use std::sync::Arc;

const CLASSES: [&RTTI; 11] = [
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

fn restore(mut data: &[u8]) -> Result<Arc<dyn ConstraintSettings>> {
    let mut factory = Factory::default();
    assert!(CLASSES.iter().all(|class| factory.register(class)));
    restore_constraint_settings(&mut StreamIn::new(&mut data, &factory))
}

fn save(settings: &dyn ConstraintSettings) -> Vec<u8> {
    let mut data = Vec::new();
    settings.save_binary_state(&mut data).unwrap();
    data
}

fn defaults() -> [Vec<u8>; 11] {
    CLASSES.map(|class| save(&*dynamic_cast::<dyn ConstraintSettings>(class.create.unwrap()()).unwrap()))
}

#[test]
fn settings_that_end_too_early_are_an_error() {
    for data in defaults() {
        for length in 0..data.len() {
            let error = restore(&data[..length]).err().unwrap();
            assert_eq!(error.kind(), ErrorKind::UnexpectedEof, "{length}");
        }
    }
}

/// Wrong bytes give an error or other settings, which are saved with these bytes.
#[test]
fn wrong_bytes_do_not_panic() {
    for (class, data) in CLASSES.iter().zip(defaults()) {
        let mut errors = 0;
        for at in 0..data.len() {
            for value in 0..=255 {
                let mut data = data.clone();
                data[at] = value;
                match restore(&data) {
                    Ok(settings) => assert_eq!(save(&*settings), data),
                    Err(_) => errors += 1,
                }
            }
        }
        // The 4 bytes of the class and the first 4 of the space, and 1 byte of `enabled`
        assert!(errors >= 4 * 255 + 254 + 3 * 255 + 254, "{}: {errors}", class.name);
    }
    let mut random = Random::new(1);
    for data in defaults() {
        for _ in 0..2_000 {
            let mut data = data.clone();
            for _ in 0..4 {
                let at = 4 + random.bits() as usize % (data.len() - 4);
                data[at] = random.bits() as u8;
            }
            if let Ok(settings) = restore(&data) {
                assert_eq!(save(&*settings), data);
            }
        }
    }
}
