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

/// The table of 5 sub groups has 10 bits, so 6 bits of its second byte belong to no pair.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn setting_up_a_wrong_pair_panics() {
    let panics = |f: &dyn Fn()| std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).is_err();
    for (a, b) in [(3, 3), (5, 0), (0, 5), (100, 0), (u32::MAX, 0)] {
        assert!(panics(&|| GroupFilterTable::new(5).disable_collision(a, b)));
        assert!(panics(&|| GroupFilterTable::new(5).enable_collision(a, b)));
        assert!(panics(&|| _ = GroupFilterTable::new(5).is_collision_enabled(a, b)));
    }
    for layer in [ObjectLayer(3), OBJECT_LAYER_INVALID] {
        assert!(panics(&|| ObjectLayerPairFilterTable::new(3).enable_collision(layer, ObjectLayer(0))));
        assert!(panics(&|| ObjectLayerPairFilterTable::new(3).disable_collision(ObjectLayer(0), layer)));
    }
    let bp = BroadPhaseLayerInterfaceTable::new(2, 1);
    assert!(panics(&|| bp.clone().map_object_to_broad_phase_layer(ObjectLayer(0), BroadPhaseLayer(1))));
    assert!(panics(&|| bp.clone().map_object_to_broad_phase_layer(ObjectLayer(2), BroadPhaseLayer(0))));
    assert!(panics(&|| _ = ObjectVsBroadPhaseLayerFilterTable::new(&bp, 0, &(), 2)));
    assert!([0, 256].iter().all(|&n| panics(&|| _ = BroadPhaseLayerInterfaceMask::new(n))));
    #[cfg(not(feature = "object-layer-32"))]
    assert!(panics(&|| _ = ObjectVsBroadPhaseLayerFilterTable::new(&bp, 1, &(), 65536)));
}

/// In the simulation such a pair collides. Debug builds have an assertion for it.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_pair_that_does_not_exist_collides() {
    let collides = |f: &dyn Fn() -> bool| match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        Ok(collides) => collides && !cfg!(debug_assertions),
        Err(_) => cfg!(debug_assertions),
    };
    let mut table = GroupFilterTable::new(5);
    (1..5).for_each(|i| table.disable_collision(0, i));
    let group_filter: Option<Arc<dyn GroupFilter>> = Some(Arc::new(table));
    let group = |sub_group_id| CollisionGroup { group_filter: group_filter.clone(), group_id: 0, sub_group_id };
    assert!(!group(0).can_collide(&group(4)));
    for sub_group_id in [5, 6, CollisionGroup::INVALID_SUB_GROUP] {
        assert!(collides(&|| group(0).can_collide(&group(sub_group_id))));
        assert!(collides(&|| group(sub_group_id).can_collide(&group(0))));
    }

    let (bp, filter) = (BroadPhaseLayerInterfaceTable::new(3, 2), ObjectLayerPairFilterTable::new(3));
    let bp_filter = ObjectVsBroadPhaseLayerFilterTable::new(&bp, 2, &filter, 3);
    assert!(!filter.should_collide(ObjectLayer(0), ObjectLayer(2)));
    assert!(!bp_filter.should_collide(ObjectLayer(2), BroadPhaseLayer(1)));
    for layer in [ObjectLayer(3), OBJECT_LAYER_INVALID] {
        assert!(collides(&|| filter.should_collide(ObjectLayer(0), layer)));
        assert!(collides(&|| filter.should_collide(layer, ObjectLayer(0))));
        assert!(collides(&|| bp_filter.should_collide(layer, BroadPhaseLayer(0))));
    }
    assert!(collides(&|| bp_filter.should_collide(ObjectLayer(0), BroadPhaseLayer(2))));
    let mask = BroadPhaseLayerInterfaceMask::new(2);
    assert!(collides(&|| mask.should_collide(ObjectLayer(0), BroadPhaseLayer(2))));
}
