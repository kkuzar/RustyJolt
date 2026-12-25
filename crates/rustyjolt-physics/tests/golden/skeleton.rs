// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the skeleton, animation, mapper.

use super::vec3;
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

fn put_bytes(o: &mut Out, mut bytes: Vec<u8>) {
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

fn bytes(i: &mut In) -> Vec<u8> {
    let length = i.u32() as usize;
    let mut bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    bytes.truncate(length);
    bytes
}

fn binary(value: &impl BinaryState) -> Vec<u8> {
    let mut bytes = Vec::new();
    value.save_binary_state(&mut bytes).unwrap();
    bytes
}

fn restore<T: BinaryState + Default>(mut bytes: &[u8]) -> T {
    let mut value = T::default();
    value.restore_binary_state(&mut StreamIn::without_factory(&mut bytes)).unwrap();
    assert!(bytes.is_empty());
    value
}

fn text(object: &impl SerializableObject) -> Vec<u8> {
    let mut bytes = Vec::new();
    write_object(object, EStreamType::Text, &mut bytes).unwrap();
    bytes
}

fn load<T: SerializableObject + HasRTTI + Clone>(name: &str) -> T {
    let path = format!("{}/../../third_party/JoltPhysics/Assets/Human/{name}.tof", env!("CARGO_MANIFEST_DIR"));
    let mut factory = Factory::default();
    assert!(factory.register(T::RTTI));
    Arc::unwrap_or_clone(read_object::<T>(&std::fs::read(path).unwrap(), &factory).unwrap())
}

fn high_detail() -> Arc<Skeleton> {
    let mut skeleton: Skeleton = load("skeleton_hd");
    skeleton.calculate_parent_joint_indices();
    Arc::new(skeleton)
}

const ANIMATIONS: [&str; 9] =
    ["dead_pose1", "dead_pose2", "dead_pose3", "dead_pose4", "neutral", "sprint", "walk", "jog_hd", "neutral_hd"];
const FIRST_HIGH_DETAIL: usize = 7;

fn sample(animation: &SkeletalAnimation, skeleton: Arc<Skeleton>, time: f32) -> SkeletonPose {
    let mut pose = SkeletonPose::default();
    pose.set_skeleton(skeleton);
    animation.sample(time, &mut pose);
    pose.calculate_joint_matrices();
    pose
}

fn name(i: u32) -> String {
    char::from(b'a' + i as u8).into()
}

/// A rotation with a translation, as `In::Transform` of the oracle records it.
fn transform(i: &mut In) -> Mat44 {
    let [x, y, z, w] = i.f32s();
    Mat44::rotation_translation(Quat::new(x, y, z, w), vec3(i))
}

fn state(i: &mut In) -> JointState {
    let [x, y, z, w] = i.f32s();
    JointState { rotation: Quat::new(x, y, z, w), translation: vec3(i) }
}

fn state_words(s: &JointState) -> [f32; 7] {
    let [x, y, z, w] = [s.rotation.get_x(), s.rotation.get_y(), s.rotation.get_z(), s.rotation.get_w()];
    [x, y, z, w, s.translation[0], s.translation[1], s.translation[2]]
}

fn matrix_words(m: Mat44) -> impl Iterator<Item = f32> {
    (0..4).flat_map(move |c| (0..4).map(move |r| m[(r, c)]))
}

fn hash(floats: impl Iterator<Item = f32>) -> u64 {
    let bytes: Vec<u8> =
        floats.flat_map(|f| if f.is_nan() { 0x7fc0_0000 } else { f.to_bits() }.to_le_bytes()).collect();
    hash_bytes(&bytes, HASH_SEED)
}

#[test]
fn skeleton() {
    let golden = Golden::load("phys.skeleton");
    golden.check("joints", |i, o| {
        let mut skeleton = Skeleton::default();
        let n = i.u32();
        for _ in 0..n {
            let joint = name(i.u32());
            let parent = if i.u32() == 0 { String::new() } else { name(i.u32()) };
            o.u32(skeleton.add_joint(&joint, &parent) as u32);
        }
        skeleton.calculate_parent_joint_indices();
        skeleton.joints.iter().for_each(|j| o.u32(j.parent_joint_index as u32));
        o.bool(skeleton.are_joints_correctly_ordered());
        (0..6).for_each(|j| o.u32(skeleton.get_joint_index(&name(j)).map_or(!0, |j| j as u32)));
        put_bytes(o, text(&skeleton));
        let parent = i.i32();
        o.u32(skeleton.add_joint_with_parent(&name(i.u32()), parent) as u32);
        o.u32(skeleton.get_joint_count() as u32);
        o.bool(skeleton.are_joints_correctly_ordered());
        let saved = binary(&skeleton);
        assert_eq!(binary(&restore::<Skeleton>(&saved)), saved);
        put_bytes(o, saved);
    });
    golden.check("pose", |i, o| {
        let mut skeleton = Skeleton::default();
        let n = i.u32();
        for j in 0..n {
            skeleton.add_joint_with_parent(&name(j), i.i32());
        }
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(Arc::new(skeleton));
        o.u32(pose.get_joint_count() as u32);
        pose.joints.iter_mut().for_each(|s| *s = state(i));
        pose.calculate_joint_matrices();
        pose.joint_matrices.iter().for_each(|&m| matrix_words(m).for_each(|f| o.f32(f)));
        let mut local = vec![Mat44::identity(); n as usize];
        pose.calculate_local_space_joint_matrices(&mut local);
        local.iter().for_each(|&m| matrix_words(m).for_each(|f| o.f32(f)));
        for m in &mut pose.joint_matrices {
            if i.u32() == 0 {
                *m = transform(i);
            }
        }
        pose.calculate_joint_states();
        pose.joints.iter().for_each(|s| o.f32s(&state_words(s)));
    });
    golden.check("resize", |i, o| {
        let (n, m) = (i.u32(), i.u32());
        let [first, second] = [n, m].map(|count| {
            let mut skeleton = Skeleton::default();
            (0..count).for_each(|j| {
                skeleton.add_joint_with_parent(&name(j), j as i32 - 1);
            });
            Arc::new(skeleton)
        });
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(first);
        pose.joints.iter_mut().for_each(|s| *s = state(i));
        pose.calculate_joint_matrices();
        pose.set_skeleton(second);
        o.u32(pose.get_joint_count() as u32);
        pose.joints.iter().for_each(|s| o.f32s(&state_words(s)));
        // New matrices are not initialized in C++
        pose.joint_matrices.iter().take(n.min(m) as usize).for_each(|&m| matrix_words(m).for_each(|f| o.f32(f)));
    });
}

#[test]
fn skeletal_animation() {
    let golden = Golden::load("phys.skeletal_animation");
    golden.check("sample", |i, o| {
        let mut skeleton = Skeleton::default();
        (0..3).for_each(|j| {
            skeleton.add_joint(&name(j), "");
        });
        let mut animation = SkeletalAnimation { is_looping: i.u32() != 0, ..Default::default() };
        let mut times = Vec::new();
        for _ in 0..i.u32() {
            let joint_name = name(i.u32());
            let mut time = if i.u32() == 0 { 0.0 } else { i.f32() };
            let mut keyframes = Vec::new();
            for _ in 0..i.u32() {
                keyframes.push(Keyframe { state: state(i), time });
                times.push(time);
                if i.u32() != 0 {
                    time += i.f32();
                }
            }
            animation.animated_joints.push(AnimatedJoint { joint_name, keyframes });
        }
        let duration = animation.get_duration();
        o.f32(duration);
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(Arc::new(skeleton));
        let key_time = if times.is_empty() { 0.0 } else { times[i.u32() as usize] };
        let (some, large) = (i.f32(), i.f32());
        for time in [0.0, key_time, some, duration, 2.0 * duration + key_time, large] {
            animation.sample(time, &mut pose);
            pose.joints.iter().for_each(|s| o.f32s(&state_words(s)));
        }
        animation.scale_joints(i.f32());
        let saved = binary(&animation);
        assert_eq!(binary(&restore::<SkeletalAnimation>(&saved)), saved);
        put_bytes(o, saved);
        o.u64(hash_bytes(&text(&animation), HASH_SEED));
        let m = transform(i);
        let mut from = JointState::default();
        from.from_matrix(m);
        o.f32s(&state_words(&from));
        matrix_words(from.to_matrix()).for_each(|f| o.f32(f));
    });

    let high = high_detail();
    let animations = ANIMATIONS.map(load::<SkeletalAnimation>);
    golden.check("files", |i, o| {
        let ragdoll = Arc::new(restore::<Skeleton>(&bytes(i)));
        let times: [f32; 9] = i.f32s();
        for (a, (animation, time)) in animations.iter().zip(times).enumerate() {
            let skeleton = if a < FIRST_HIGH_DETAIL { &ragdoll } else { &high };
            let pose = sample(animation, skeleton.clone(), time);
            o.f32(animation.get_duration());
            let states = pose.joints.iter().flat_map(state_words);
            o.u64(hash(states.chain(pose.joint_matrices.iter().copied().flat_map(matrix_words))));
            o.u64(hash_bytes(&binary(animation), HASH_SEED));
            o.u64(hash_bytes(&text(animation), HASH_SEED));
        }
    });
}

/// Everything of an initialized mapper, its maps of `pose1` and `pose2` and back.
fn put_mapper(o: &mut Out, mapper: &SkeletonMapper, pose1: &[Mat44], pose2_local: &[Mat44], hashed: bool) {
    let mut matrices = Vec::new();
    o.u32(mapper.mappings.len() as u32);
    for m in &mapper.mappings {
        o.u32s(&[m.joint_idx1 as u32, m.joint_idx2 as u32]);
        matrices.extend(matrix_words(m.joint1_to_2).chain(matrix_words(m.joint2_to_1)));
    }
    o.u32(mapper.chains.len() as u32);
    for chain in mapper.chains.iter().flat_map(|c| [&c.joint_indices1, &c.joint_indices2]) {
        o.u32(chain.len() as u32);
        chain.iter().for_each(|&j| o.u32(j as u32));
    }
    o.u32(mapper.unmapped.len() as u32);
    mapper.unmapped.iter().for_each(|u| o.u32s(&[u.joint_idx as u32, u.parent_joint_idx as u32]));
    o.u32(mapper.locked_translations.len() as u32);
    for l in &mapper.locked_translations {
        o.u32s(&[l.joint_idx as u32, l.parent_joint_idx as u32]);
        o.f32s(&[l.translation[0], l.translation[1], l.translation[2]]);
    }

    let mut pose2 = vec![Mat44::identity(); pose2_local.len()];
    mapper.map(pose1, pose2_local, &mut pose2);
    matrices.extend(pose2.iter().copied().flat_map(matrix_words));
    let mut reverse = vec![Mat44::identity(); pose1.len()];
    mapper.map_reverse(&pose2, &mut reverse);
    matrices.extend(reverse.into_iter().flat_map(matrix_words));

    if hashed {
        o.u64(hash(matrices.into_iter()));
    } else {
        o.f32s(&matrices);
    }
}

#[test]
fn skeleton_mapper() {
    let golden = Golden::load("phys.skeleton_mapper");
    golden.check("children_first", |i, o| {
        let (mut skeleton1, mut skeleton2) = (Skeleton::default(), Skeleton::default());
        let (n1, skip) = (i.u32(), i.u32());
        for j in 0..n1 {
            skeleton1.add_joint(&name(j), "");
            skeleton2.add_joint(&if j == skip { "u".into() } else { name(j) }, "");
            if j + 1 < n1 && i.u32() != 0 {
                skeleton2.add_joint(&format!("x{j}"), "");
            }
        }
        // Each joint is the child of the next one
        for skeleton in [&mut skeleton1, &mut skeleton2] {
            let count = skeleton.get_joint_count() as i32;
            for (j, joint) in (1..).zip(&mut skeleton.joints) {
                joint.parent_joint_index = if j < count { j } else { -1 };
            }
        }
        let n2 = skeleton2.get_joint_count();
        let neutral1: Vec<Mat44> = (0..n1).map(|_| transform(i)).collect();
        let neutral2: Vec<Mat44> = (0..n2).map(|_| transform(i)).collect();
        let mut mapper = SkeletonMapper::default();
        let mut can_map = SkeletonMapper::default_can_map_joint;
        mapper.initialize(&skeleton1, &neutral1, &skeleton2, &neutral2, &mut can_map);
        o.u32s(&[mapper.mappings.len() as u32, mapper.chains.len() as u32, mapper.unmapped.len() as u32]);
        mapper.unmapped.iter().for_each(|u| o.u32s(&[u.joint_idx as u32, u.parent_joint_idx as u32]));
        (0..n1 as usize).for_each(|j| o.u32(mapper.get_mapped_joint_idx(j).map_or(!0, |j| j as u32)));
    });
    golden.check("random", |i, o| {
        let (mut skeleton1, mut skeleton2) = (Skeleton::default(), Skeleton::default());
        let n1 = i.u32();
        let mut in_2 = Vec::new();
        let mut extra = 0;
        let mut extra_name = || {
            extra += 1;
            format!("x{}", extra - 1)
        };
        for j in 0..n1 {
            // The oracle draws the second number only when the first does not decide
            let parent1 = if j == 0 || i.u32() == 0 { -1 } else { i.i32() };
            skeleton1.add_joint_with_parent(&name(j), parent1);
            let mut parent2 = usize::try_from(parent1).map_or(-1, |p| in_2[p]);
            for _ in 0..i.i32() - 2 {
                parent2 = skeleton2.add_joint_with_parent(&extra_name(), parent2) as i32;
            }
            if i.u32() == 0 {
                parent2 = i.i32();
            }
            in_2.push(skeleton2.add_joint_with_parent(&name(j), parent2) as i32);
            if i.u32() == 0 {
                skeleton2.add_joint_with_parent(&extra_name(), i.i32());
            }
        }
        let n2 = skeleton2.get_joint_count();
        let (mut neutral1, mut neutral2, mut pose1, mut pose2) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for _ in 0..n1 {
            neutral1.push(transform(i));
            pose1.push(transform(i));
        }
        for _ in 0..n2 {
            neutral2.push(transform(i));
            pose2.push(transform(i));
        }
        let mut mapper = SkeletonMapper::default();
        let mut can_map = SkeletonMapper::default_can_map_joint;
        mapper.initialize(&skeleton1, &neutral1, &skeleton2, &neutral2, &mut can_map);
        match i.u32() {
            1 => mapper.lock_all_translations(&skeleton2, &neutral2),
            2 => {
                let locked: Vec<bool> =
                    skeleton2.joints.iter().map(|j| i.u32() == 0 && j.parent_joint_index >= 0).collect();
                mapper.lock_translations(&skeleton2, &locked, &neutral2);
            }
            _ => {}
        }
        put_mapper(o, &mapper, &pose1, &pose2, false);
        (0..n1 as usize).for_each(|j| o.u32(mapper.get_mapped_joint_idx(j).map_or(!0, |j| j as u32)));
        (0..n2).for_each(|j| o.bool(mapper.is_joint_translation_locked(j)));
    });

    let high = high_detail();
    let [neutral, walk, jog_hd, neutral_hd] =
        ["neutral", "walk", "jog_hd", "neutral_hd"].map(load::<SkeletalAnimation>);
    golden.check("files", |i, o| {
        let ragdoll = Arc::new(restore::<Skeleton>(&bytes(i)));
        let (t1, t2, lock) = (i.f32(), i.f32(), i.u32());
        let neutral1 = sample(&neutral, ragdoll.clone(), 0.0).joint_matrices;
        let neutral2 = sample(&neutral_hd, high.clone(), 0.0).joint_matrices;
        let pose1 = sample(&walk, ragdoll.clone(), t1).joint_matrices;
        let pose2 = sample(&jog_hd, high.clone(), t2);
        let mut mapper = SkeletonMapper::default();
        let mut can_map = SkeletonMapper::default_can_map_joint;
        mapper.initialize(&ragdoll, &neutral1, &high, &neutral2, &mut can_map);
        if lock != 0 {
            mapper.lock_all_translations(&high, &neutral2);
        }
        let mut local = vec![Mat44::identity(); pose2.get_joint_count()];
        pose2.calculate_local_space_joint_matrices(&mut local);
        put_mapper(o, &mapper, &pose1, &local, true);
    });
}
