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
    value.restore_binary_state(&mut StreamIn::without_factory(&mut bytes))?;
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
}

#[test]
fn text_that_is_not_utf8_is_latin_1() {
    let bytes = [4, 0, 0, 0, b'B', 0xe4, b'r', 0xff];
    assert_eq!(restore::<String>(&bytes).unwrap(), "Bärÿ");
    assert_eq!(restore::<String>(&[2, 0, 0, 0, 0xc3, 0xa4]).unwrap(), "ä");
}

/// A class of an application: a material that can hold another one.
#[derive(Default)]
struct Layered(Option<Arc<dyn PhysicsMaterial>>);

impl PhysicsMaterial for Layered {}
rtti!(Layered, "Layered": dyn PhysicsMaterial);

impl BinaryState for Layered {
    fn save_binary_state(&self, _: &mut dyn std::io::Write) -> Result<()> {
        unreachable!()
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut more = false;
        more.restore_binary_state(stream)?;
        self.0 = if more { Some(restore_object(stream)?) } else { None };
        Ok(())
    }
}

#[test]
fn objects_in_objects() {
    let mut factory = Factory::default();
    assert!(factory.register(Layered::RTTI));
    let hash = Layered::RTTI.get_hash().to_le_bytes();
    let file = |levels: usize| {
        let mut bytes = [&hash[..], &[1]].concat().repeat(levels - 1);
        bytes.extend(hash);
        bytes.push(0);
        bytes
    };
    let max = StreamIn::MAX_DEPTH as usize;
    let too_deep = file(200_000);
    let mut data = &too_deep[..];
    let mut stream = StreamIn::new(&mut data, &factory);
    assert_eq!(kind(restore_object::<dyn PhysicsMaterial>(&mut stream)), ErrorKind::InvalidData);
    // The depth is 0 again after an object
    let good = file(max).repeat(2);
    let mut data = &good[..];
    let mut stream = StreamIn::new(&mut data, &factory);
    assert!(restore_object::<dyn PhysicsMaterial>(&mut stream).is_ok());
    assert!(restore_object::<dyn PhysicsMaterial>(&mut stream).is_ok());
    let one_more = file(max + 1);
    assert_eq!(
        kind(restore_object::<Layered>(&mut StreamIn::new(&mut &one_more[..], &factory))),
        ErrorKind::InvalidData
    );
    // And after an error
    let mut data = &good[..];
    let mut stream = StreamIn::new(&mut data, &factory);
    assert!(stream.nested(|_| Err::<(), _>(Error::from(ErrorKind::Other))).is_err());
    assert!(restore_object::<Layered>(&mut stream).is_ok());
}

#[test]
fn byte_arrays_larger_than_one_part() {
    let data: Vec<u8> = (0..200_000_u32).map(|i| (i % 251) as u8).collect();
    let mut bytes = Vec::new();
    data.save_binary_state(&mut bytes).unwrap();
    assert!(bytes[..4] == 200_000_u32.to_le_bytes() && bytes[4..] == data);
    for old in [0, 100_000, 300_000] {
        let mut value = vec![9_u8; old];
        value.restore_binary_state(&mut StreamIn::without_factory(&mut &bytes[..])).unwrap();
        assert!(value == data);
    }
    assert_eq!(kind(restore::<Vec<u8>>(&bytes[..150_000])), ErrorKind::UnexpectedEof);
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
    let error = value.restore_binary_state(&mut StreamIn::without_factory(&mut Broken));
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
    state.restore_binary_state(&mut StreamIn::without_factory(&mut validate)).unwrap();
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
