// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What C++ Jolt cannot do with skeletons: hostile bytes, unknown joints, empty key lists, cycles, a locked root.

use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::io::ErrorKind;
use std::sync::Arc;

fn skeleton(parents: &[i32]) -> Skeleton {
    let mut skeleton = Skeleton::default();
    for (i, &parent_joint_index) in parents.iter().enumerate() {
        let name = i.to_string();
        skeleton.joints.push(Joint { name, parent_name: String::new(), parent_joint_index });
    }
    skeleton
}

fn binary(value: &impl BinaryState) -> Vec<u8> {
    let mut bytes = Vec::new();
    value.save_binary_state(&mut bytes).unwrap();
    bytes
}

fn restore<T: BinaryState + Default>(mut bytes: &[u8]) -> Result<T, ErrorKind> {
    let mut value = T::default();
    value.restore_binary_state(&mut StreamIn::without_factory(&mut bytes)).map_err(|e| e.kind())?;
    Ok(value)
}

/// Each shorter stream and a huge number of elements give an error.
fn rejects_damage<T: BinaryState + Default>(value: &T) {
    let bytes = binary(value);
    for length in 0..bytes.len() {
        assert_eq!(restore::<T>(&bytes[..length]).err(), Some(ErrorKind::UnexpectedEof), "length {length}");
    }
    let mut huge = bytes;
    huge[..4].fill(0xff);
    assert!(restore::<T>(&huge).is_err());
}

fn animation(joint_name: &str, keyframes: Vec<Keyframe>) -> SkeletalAnimation {
    let animated_joints = vec![AnimatedJoint { joint_name: joint_name.into(), keyframes }];
    SkeletalAnimation { animated_joints, is_looping: true }
}

fn key(time: f32, x: f32) -> Keyframe {
    Keyframe { state: JointState { rotation: Quat::identity(), translation: Vec3::new(x, 0.0, 0.0) }, time }
}

#[test]
fn hostile_bytes() {
    rejects_damage(&skeleton(&[-1, 0, 1]));
    rejects_damage(&animation("0", vec![key(0.0, 1.0), key(1.0, 2.0)]));

    assert_eq!(restore::<Skeleton>(&binary(&skeleton(&[-1, 2]))).err(), Some(ErrorKind::InvalidData));
    // A cycle and another negative number are in range: C++ takes them
    assert!(restore::<Skeleton>(&binary(&skeleton(&[1, 0, -5]))).is_ok());

    let mut bytes = binary(&SkeletalAnimation::default());
    *bytes.last_mut().unwrap() = 2;
    assert_eq!(restore::<SkeletalAnimation>(&bytes).err(), Some(ErrorKind::InvalidData));
}

#[test]
fn sample_skips_what_it_cannot_set() {
    let mut pose = SkeletonPose::default();
    let keys = vec![key(1.0, 2.0)];
    // Without a skeleton
    animation("0", keys.clone()).sample(0.0, &mut pose);
    assert!(pose.joints.is_empty());

    pose.set_skeleton(Arc::new(skeleton(&[-1, 0])));
    let before = pose.joints[0].translation;
    animation("unknown", keys.clone()).sample(0.0, &mut pose);
    animation("0", Vec::new()).sample(0.0, &mut pose);
    assert!(pose.joints.iter().all(|joint| joint.translation == before));
    // The joints after a skipped one are set
    let mut mixed = animation("unknown", keys.clone());
    mixed.animated_joints.extend(animation("0", Vec::new()).animated_joints);
    mixed.animated_joints.extend(animation("1", keys).animated_joints);
    mixed.sample(0.0, &mut pose);
    assert_eq!(pose.joints[1].translation, Vec3::new(2.0, 0.0, 0.0));
    assert_eq!(animation("0", Vec::new()).get_duration(), 0.0);
    assert_eq!(SkeletalAnimation::default().get_duration(), 0.0);
}

#[test]
fn a_cycle_ends() {
    // Joints 2 and 3 are not mapped and are the parents of each other
    let low = skeleton(&[-1, 0]);
    let high = skeleton(&[-1, 2, 3, 2]);
    let identity = [Mat44::identity(); 4];
    let mut mapper = SkeletonMapper::default();
    mapper.initialize(&low, &identity, &high, &identity, &mut SkeletonMapper::default_can_map_joint);
    assert!(mapper.chains.is_empty());
    assert_eq!(mapper.unmapped.len(), 2);
}

#[test]
fn locked_root_and_no_mappings() {
    let low = skeleton(&[-1]);
    let high = skeleton(&[-1, 0]);
    let neutral = [Mat44::translation(Vec3::new(1.0, 0.0, 0.0)), Mat44::translation(Vec3::new(3.0, 0.0, 0.0))];
    let mut mapper = SkeletonMapper::default();
    // No mappings, so nothing to lock
    mapper.lock_all_translations(&high, &neutral);
    assert!(mapper.locked_translations.is_empty());

    mapper.initialize(&low, &neutral, &high, &neutral, &mut SkeletonMapper::default_can_map_joint);
    mapper.lock_translations(&high, &[true, true], &neutral);
    assert!(mapper.is_joint_translation_locked(0));
    assert_eq!(mapper.locked_translations[0].translation, Vec3::new(1.0, 0.0, 0.0));
    let mut out = [Mat44::identity(); 2];
    mapper.map(&neutral[..1], &[Mat44::identity(); 2], &mut out);
    // The root stays where its mapping puts it, and the child keeps the distance of the neutral pose
    assert_eq!(out[0].get_translation(), Vec3::new(1.0, 0.0, 0.0));
    assert_eq!(out[1].get_translation(), Vec3::new(3.0, 0.0, 0.0));
}

#[test]
fn the_first_match_wins() {
    let (low, high) = (skeleton(&[-1]), skeleton(&[-1, 0]));
    let identity = [Mat44::identity(); 2];
    let mut mapper = SkeletonMapper::default();
    mapper.initialize(&low, &identity, &high, &identity, &mut |_, _, _, _| true);
    assert_eq!(mapper.get_mapped_joint_idx(0), Some(0));
}

#[test]
fn parent_indices_after_loading() {
    let mut written = Skeleton::default();
    written.add_joint("root", "");
    assert_eq!(written.joints[0].parent_joint_index, -1);
    written.add_joint_with_parent("child", 0);
    let mut bytes = Vec::new();
    write_object(&written, EStreamType::Binary, &mut bytes).unwrap();
    let mut factory = Factory::default();
    assert!(factory.register(Skeleton::RTTI));
    let mut read = read_object::<Skeleton>(&bytes, &factory).unwrap();
    assert_eq!(read.joints[1].parent_joint_index, -1);

    // The skeleton is shared: a pose that was made before keeps the old one
    let mut pose = SkeletonPose::default();
    pose.set_skeleton(read.clone());
    Arc::make_mut(&mut read).calculate_parent_joint_indices();
    assert_eq!(read.joints[1].parent_joint_index, 0);
    assert_eq!(pose.skeleton.unwrap().joints[1].parent_joint_index, -1);
}
