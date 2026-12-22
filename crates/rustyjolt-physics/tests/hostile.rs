// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Damaged data gives errors, and the validation of [`StateRecorder`].

use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::io::{ErrorKind, Read, Write};
use std::sync::Arc;

fn restore<T: BinaryState>(mut value: T, bytes: &[u8]) -> Result<T, ErrorKind> {
    value.restore_binary_state(&mut StreamIn::without_factory(&mut &*bytes)).map_err(|e| e.kind())?;
    Ok(value)
}

#[test]
fn values_that_do_not_exist() {
    let invalid = Err(ErrorKind::InvalidData);
    assert_eq!(restore(EMotionType::Static, &[2]), Ok(EMotionType::Dynamic));
    assert_eq!(restore(EMotionType::Static, &[3]), invalid.map(|()| EMotionType::Static));
    assert_eq!(restore(EMotionQuality::Discrete, &[1]), Ok(EMotionQuality::LinearCast));
    assert_eq!(restore(EMotionQuality::Discrete, &[2]), invalid.map(|()| EMotionQuality::Discrete));
    assert_eq!(restore(EAllowedDOFs::ALL, &[7]).unwrap(), !!EAllowedDOFs(7));

    assert_eq!(restore(BodyID::new(1), &[0xff; 4]), Ok(BodyID::INVALID));
    assert_eq!(restore(BodyID::INVALID, &[0xff, 0xff, 0xff, 0x7f]), Ok(BodyID::new(0x7fff_ffff)));
    assert_eq!(restore(BodyID::INVALID, &[0, 0, 0, 0x80]), invalid.map(|()| BodyID::INVALID));
    assert_eq!(restore(BodyID::INVALID, &[0; 3]), Err(ErrorKind::UnexpectedEof));
}

#[test]
fn group_filter_table_with_a_wrong_size() {
    for n in [0, 1, 2, 5, 17] {
        let table = GroupFilterTable::new(n);
        let mut bytes = Vec::new();
        table.save_binary_state(&mut bytes).unwrap();
        assert_eq!(restore(GroupFilterTable::default(), &bytes), Ok(table));
        for n in [n + 6, u32::MAX] {
            bytes[..4].copy_from_slice(&n.to_le_bytes());
            assert_eq!(restore(GroupFilterTable::default(), &bytes), Err(ErrorKind::InvalidData));
        }
    }
}

#[test]
fn objects_of_a_base_class() {
    let mut factory = Factory::default();
    for rtti in [GroupFilterTable::RTTI, PhysicsMaterialSimple::RTTI, PhysicsMaterialBase::RTTI] {
        assert!(factory.register(rtti));
    }
    let mut bytes = Vec::new();
    save_object(&PhysicsMaterialSimple { debug_name: "Stone".into(), ..Default::default() }, &mut bytes).unwrap();
    save_object(&PhysicsMaterialBase, &mut bytes).unwrap();
    save_object(&GroupFilterTable::new(3), &mut bytes).unwrap();
    save_object(&GroupFilterTable::new(3), &mut bytes).unwrap();

    let mut data = &bytes[..];
    let mut stream = StreamIn::new(&mut data, &factory);
    let names = [(); 2].map(|()| {
        let material = restore_object::<dyn PhysicsMaterial>(&mut stream).unwrap();
        material.get_debug_name().to_string()
    });
    assert_eq!(names, ["Stone", "Unknown"]);
    let group_filter = Some(restore_object::<dyn GroupFilter>(&mut stream).unwrap());
    let [a, b] =
        [0, 2].map(|sub_group_id| CollisionGroup { group_filter: group_filter.clone(), group_id: 0, sub_group_id });
    assert!(a.can_collide(&b) && !a.can_collide(&a) && a != b && a == a.clone());

    // A filter is not a material
    let error = restore_object::<dyn PhysicsMaterial>(&mut stream).err().unwrap();
    assert_eq!(error.kind(), ErrorKind::InvalidData);
}

#[test]
fn default_material_is_set_once() {
    let mine: Arc<dyn PhysicsMaterial> = Arc::new(PhysicsMaterialBase);
    assert!(set_default_physics_material(mine.clone()).is_ok());
    assert!(Arc::ptr_eq(default_physics_material(), &mine));
    assert!(set_default_physics_material(mine).is_err());
}

#[test]
fn state_recorder_reads_again_after_rewind() {
    let mut recorder = StateRecorder::default();
    assert!(recorder.is_last_part && !recorder.is_validating);
    recorder.write_all(&[1, 2, 3]).unwrap();
    let mut bytes = [0; 2];
    recorder.read_exact(&mut bytes).unwrap();
    assert_eq!(bytes, [1, 2]);

    // A write goes to the end and does not change what is read next
    recorder.write_all(&[4]).unwrap();
    recorder.read_exact(&mut bytes).unwrap();
    assert_eq!(bytes, [3, 4]);
    assert_eq!(recorder.read_exact(&mut bytes).unwrap_err().kind(), ErrorKind::UnexpectedEof);

    recorder.rewind();
    let mut all = Vec::new();
    recorder.read_to_end(&mut all).unwrap();
    assert_eq!((&all[..], recorder.get_data()), (&[1, 2, 3, 4][..], &[1, 2, 3, 4][..]));

    let copy = recorder.clone();
    assert!(recorder.is_equal(&copy));
    recorder.clear();
    assert!(!recorder.is_equal(&copy) && recorder.get_data().is_empty());
    assert_eq!(recorder.read(&mut bytes).unwrap(), 0);
}

#[test]
fn state_recorder_validates() {
    let mut recorder = StateRecorder::default();
    recorder.is_validating = true;
    7_u32.save_binary_state(&mut recorder).unwrap();
    BodyID::new(5).save_binary_state(&mut recorder).unwrap();

    let mut read = |mut number: u32, mut id: BodyID| {
        recorder.rewind();
        let mut stream = StreamIn::without_factory(&mut recorder);
        let result = number.restore_binary_state(&mut stream).and_then(|()| id.restore_binary_state(&mut stream));
        result.map(|()| (number, id)).map_err(|e| e.to_string())
    };
    assert_eq!(read(7, BodyID::new(5)), Ok((7, BodyID::new(5))));
    assert_eq!(read(0x107, BodyID::new(5)).unwrap_err(), "Mismatch reading 4 bytes at 0, offset 1: 01 -> 00");
    assert_eq!(read(7, BodyID::new(6)).unwrap_err(), "Mismatch reading 4 bytes at 4, offset 0: 06 -> 05");
}
