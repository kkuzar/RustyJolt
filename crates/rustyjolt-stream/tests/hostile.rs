// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Streams that are wrong or that someone made to do harm: always an error, never a panic or much memory.

mod common;

use common::{PhysicsMaterial, PhysicsMaterialSimple};
use rustyjolt_math::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::Random;
use std::io::{Error, ErrorKind, Read, Result};
use std::sync::Arc;

#[derive(Default)]
struct Mixed {
    points: Vec<Vec3>,
    text: String,
    matrix: DMat44,
    flags: [bool; 2],
    curve: LinearCurve,
}

binary_state!(Mixed { points, text, matrix, flags, curve });

fn factory() -> Factory {
    let mut factory = Factory::default();
    assert!([PhysicsMaterialSimple::RTTI, LinearCurve::RTTI].into_iter().all(|rtti| factory.register(rtti)));
    factory
}

fn restore<T: BinaryState + Default>(mut bytes: &[u8]) -> Result<T> {
    let mut value = T::default();
    value.restore_binary_state(&mut StreamIn::new(&mut bytes, &Factory::default()))?;
    Ok(value)
}

fn restore_array(mut bytes: &[u8]) -> Result<Vec<Option<Arc<dyn PhysicsMaterial>>>> {
    restore_object_array(&mut Vec::new(), &mut StreamIn::new(&mut bytes, &factory()))
}

fn words(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}

fn kind<T>(result: Result<T>) -> ErrorKind {
    result.err().expect("an error").kind()
}

#[test]
fn a_length_that_the_stream_does_not_hold() {
    // 4 billion elements: with memory for all, this test would need up to 300 GB for one array
    let bytes = words(&[!0, 1, 2, 3, 4, 5, 6, 7]);
    assert_eq!(kind(restore::<Vec<u8>>(&bytes)), ErrorKind::UnexpectedEof);
    assert_eq!(kind(restore::<Vec<DMat44>>(&bytes)), ErrorKind::UnexpectedEof);
    assert_eq!(kind(restore::<Vec<Vec<String>>>(&bytes)), ErrorKind::UnexpectedEof);
    assert_eq!(kind(restore::<String>(&bytes)), ErrorKind::UnexpectedEof);
    assert_eq!(kind(restore::<LinearCurve>(&bytes)), ErrorKind::UnexpectedEof);
    // C++ appends 4 billion null references here, because it does not see the end of the stream
    assert_eq!(kind(restore_array(&words(&[!0, !0, !0]))), ErrorKind::UnexpectedEof);
}

#[test]
fn values_that_do_not_exist() {
    assert!(restore::<bool>(&[1]).unwrap() && !restore::<bool>(&[0]).unwrap());
    assert_eq!(kind(restore::<bool>(&[2])), ErrorKind::InvalidData);
    assert_eq!(kind(restore::<String>(&[1, 0, 0, 0, 0xff])), ErrorKind::InvalidData);
}

#[test]
fn objects_that_do_not_exist() {
    let material = PhysicsMaterialSimple::RTTI.get_hash();
    assert_eq!(restore_array(&words(&[2, 0, material, 0, 0, 0])).unwrap().len(), 2);
    // An unknown class
    assert_eq!(kind(restore_array(&words(&[1, 0, 1234]))), ErrorKind::InvalidData);
    // A known class, but not a material. C++ would use its memory as a material
    assert_eq!(kind(restore_array(&words(&[1, 0, LinearCurve::RTTI.get_hash(), 0]))), ErrorKind::InvalidData);
    // The first object must have number 0
    assert_eq!(kind(restore_array(&words(&[1, 1, material, 0, 0]))), ErrorKind::InvalidData);
}

#[test]
fn random_bytes() {
    let mut random = Random::new(1);
    for _ in 0..20000 {
        // Small numbers, so that lengths and object numbers are often right
        let mut data: Vec<u32> = (0..random.bits() % 30).map(|_| random.bits() % 4).collect();
        for at in 2..data.len() {
            if random.bits().is_multiple_of(4) {
                data[at] = PhysicsMaterialSimple::RTTI.get_hash();
            }
        }
        let bytes = words(&data);
        let _ = restore_array(&bytes);
        let _ = restore::<LinearCurve>(&bytes).map(|curve| curve.get_value(1.0));
        let _ = restore::<Vec<Vec<String>>>(&bytes);
        let _ = restore::<Mixed>(&bytes);
    }
}

#[test]
fn errors_of_the_stream_reach_the_caller() {
    struct Broken;
    impl Read for Broken {
        fn read(&mut self, _: &mut [u8]) -> Result<usize> {
            Err(Error::from(ErrorKind::PermissionDenied))
        }
    }
    let mut value = 5;
    let error = value.restore_binary_state(&mut StreamIn::new(&mut Broken, &Factory::default()));
    assert_eq!((kind(error), value), (ErrorKind::PermissionDenied, 5));
    // No space
    assert_eq!(kind(1_u32.save_binary_state(&mut &mut [0; 3][..])), ErrorKind::WriteZero);
}

/// The validation of `StateRecorder` compares the current values with the stream.
#[test]
fn the_stream_sees_the_current_values() {
    struct Validate<'a>(&'a [u8]);
    impl Read for Validate<'_> {
        fn read(&mut self, _: &mut [u8]) -> Result<usize> {
            unreachable!()
        }
        fn read_exact(&mut self, bytes: &mut [u8]) -> Result<()> {
            assert_eq!(*bytes, self.0[..bytes.len()]);
            self.0.read_exact(bytes)
        }
    }
    let mut state = Mixed { points: vec![Vec3::new(1.0, 2.0, 3.0)], text: "text".into(), ..Mixed::default() };
    state.flags[1] = true;
    state.curve.add_point(1.0, 2.0);
    let mut bytes = Vec::new();
    state.save_binary_state(&mut bytes).unwrap();
    let mut validate = Validate(&bytes);
    state.restore_binary_state(&mut StreamIn::new(&mut validate, &Factory::default())).unwrap();
    assert!(validate.0.is_empty());
}

#[test]
fn a_factory_knows_each_class_once() {
    let mut factory = factory();
    assert!(factory.register(LinearCurve::RTTI));
    static OTHER: RTTI = RTTI { name: "Other", create: LinearCurve::RTTI.create };
    assert!(factory.find_hash(OTHER.get_hash()).is_none());
    assert!(factory.register(&OTHER));
    assert_eq!(factory.find_hash(OTHER.get_hash()).unwrap().name, "Other");
}
