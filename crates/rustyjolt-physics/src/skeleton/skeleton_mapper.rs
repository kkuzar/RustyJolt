// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `SkeletonMapper.h`.

use crate::Skeleton;
use rustyjolt_math::*;

/// Two joints that map 1-on-1. C++: `SkeletonMapper::Mapping`.
#[derive(Clone, Copy, Debug)]
pub struct Mapping {
    /// The joint of skeleton 1.
    pub joint_idx1: usize,
    /// The joint of skeleton 2.
    pub joint_idx2: usize,
    /// Transforms the joint from skeleton 1 to 2.
    pub joint1_to_2: Mat44,
    /// The inverse.
    pub joint2_to_1: Mat44,
}

impl Mapping {
    /// The mapping with its inverse.
    pub fn new(joint_idx1: usize, joint_idx2: usize, joint1_to_2: Mat44) -> Self {
        let mut joint2_to_1 = joint1_to_2.inversed();
        // The inverse can give another value than 1
        joint2_to_1[(3, 3)] = 1.0;
        Self { joint_idx1, joint_idx2, joint1_to_2, joint2_to_1 }
    }
}

/// Joints between two mapped joints, in both skeletons. C++: `SkeletonMapper::Chain`.
#[derive(Clone, Debug)]
pub struct Chain {
    /// The chain of skeleton 1, from the mapped joint at its start to the one at its end.
    pub joint_indices1: Vec<usize>,
    /// The chain of skeleton 2.
    pub joint_indices2: Vec<usize>,
}

/// A joint of skeleton 2 without a mapping. C++: `SkeletonMapper::Unmapped`.
#[derive(Clone, Copy, Debug)]
pub struct Unmapped {
    /// The joint.
    pub joint_idx: usize,
    /// Its parent, -1 for a root.
    pub parent_joint_idx: i32,
}

/// A joint of skeleton 2 with a fixed translation. C++: `SkeletonMapper::Locked`.
#[derive(Clone, Copy, Debug)]
pub struct Locked {
    /// The joint.
    pub joint_idx: usize,
    /// Its parent, -1 for a root.
    pub parent_joint_idx: i32,
    /// The translation in the neutral pose, in the space of the parent.
    pub translation: Vec3,
}

/// Maps poses of a low detail (ragdoll) skeleton 1 to a high detail (animation) skeleton 2 and back.
#[derive(Clone, Debug, Default)]
pub struct SkeletonMapper {
    /// The joints that map 1-on-1.
    pub mappings: Vec<Mapping>,
    /// The chains.
    pub chains: Vec<Chain>,
    /// The joints of skeleton 2 that are in no mapping and no chain.
    pub unmapped: Vec<Unmapped>,
    /// The joints of skeleton 2 with a fixed translation.
    pub locked_translations: Vec<Locked>,
}

/// The joints from `start` to `end`, if `start` is an ancestor of `end` and no joint between them is mapped. A skeleton
/// with a cycle gives `None`.
fn chain(skeleton: &Skeleton, mapped: &[bool], start: usize, end: usize) -> Option<Vec<usize>> {
    let mut chain = vec![end];
    let mut current = end;
    for _ in 0..skeleton.get_joint_count() {
        current = usize::try_from(skeleton.joints[current].parent_joint_index).ok()?;
        if current == start {
            chain.push(start);
            chain.reverse();
            return Some(chain);
        }
        if *mapped.get(current)? {
            return None;
        }
        chain.push(current);
    }
    None
}

impl SkeletonMapper {
    /// Whether the joints have the same name. C++: `sDefaultCanMapJoint`.
    pub fn default_can_map_joint(skeleton1: &Skeleton, index1: i32, skeleton2: &Skeleton, index2: i32) -> bool {
        skeleton1.joints[index1 as usize].name == skeleton2.joints[index2 as usize].name
    }

    /// Finds the mappings, chains and unmapped joints of an empty mapper. The neutral poses are in model space and have
    /// a matrix for each joint. Skeleton 2 has the hierarchy of skeleton 1 and can have more joints.
    pub fn initialize(
        &mut self,
        skeleton1: &Skeleton,
        neutral_pose1: &[Mat44],
        skeleton2: &Skeleton,
        neutral_pose2: &[Mat44],
        can_map_joint: &mut dyn FnMut(&Skeleton, i32, &Skeleton, i32) -> bool,
    ) {
        debug_assert!(self.mappings.is_empty() && self.chains.is_empty() && self.unmapped.is_empty());

        let (n1, n2) = (skeleton1.get_joint_count(), skeleton2.get_joint_count());
        debug_assert!(n1 <= n2, "Skeleton 1 should be the low detail skeleton!");
        let (mut mapped1, mut mapped2) = (vec![false; n1], vec![false; n2]);

        // Joints that map directly
        for j1 in 0..n1 {
            if let Some(j2) = (0..n2).find(|&j2| can_map_joint(skeleton1, j1 as i32, skeleton2, j2 as i32)) {
                let mut joint1_to_2 = neutral_pose1[j1].inversed() * neutral_pose2[j2];
                joint1_to_2[(3, 3)] = 1.0;
                self.mappings.push(Mapping::new(j1, j2, joint1_to_2));
                mapped1[j1] = true;
                mapped2[j2] = true;
            }
        }

        // Joint chains
        for (m1, mapping1) in self.mappings.iter().enumerate() {
            // The longest chain of skeleton 2 from this mapping to a later one, with joints between them
            let mut best: Option<(Vec<usize>, usize)> = None;
            for mapping2 in &self.mappings[m1 + 1..] {
                if let Some(chain2) = chain(skeleton2, &mapped2, mapping1.joint_idx2, mapping2.joint_idx2)
                    && chain2.len() > best.as_ref().map_or(2, |(chain, _)| chain.len())
                {
                    best = Some((chain2, mapping2.joint_idx1));
                }
            }

            // The chain must also be in skeleton 1
            if let Some((joint_indices2, end1)) = best
                && let Some(joint_indices1) = chain(skeleton1, &mapped1, mapping1.joint_idx1, end1)
            {
                joint_indices1.iter().for_each(|&j| mapped1[j] = true);
                joint_indices2.iter().for_each(|&j| mapped2[j] = true);
                self.chains.push(Chain { joint_indices1, joint_indices2 });
            }
        }

        // The joints of skeleton 2 that are left
        self.unmapped.extend(
            (0..n2)
                .filter(|&j| !mapped2[j])
                .map(|j| Unmapped { joint_idx: j, parent_joint_idx: skeleton2.joints[j].parent_joint_index }),
        );
    }

    /// Locks the translation of the joints of skeleton 2 that are true in `locked_translations` to that of the neutral
    /// pose. This removes the stretch of the ragdoll from the result of [`map`](Self::map).
    pub fn lock_translations(&mut self, skeleton2: &Skeleton, locked_translations: &[bool], neutral_pose2: &[Mat44]) {
        debug_assert!(skeleton2.are_joints_correctly_ordered());

        for (i, (joint, _)) in skeleton2.joints.iter().zip(locked_translations).enumerate().filter(|(_, (_, l))| **l) {
            let parent_joint_idx = joint.parent_joint_index;
            let translation = match usize::try_from(parent_joint_idx) {
                Ok(parent) => neutral_pose2[parent].inversed() * neutral_pose2[i].get_translation(),
                Err(_) => neutral_pose2[i].get_translation(),
            };
            self.locked_translations.push(Locked { joint_idx: i, parent_joint_idx, translation });
        }
    }

    /// Locks all joints of skeleton 2 below the first mapped joint. Does nothing without mappings.
    pub fn lock_all_translations(&mut self, skeleton2: &Skeleton, neutral_pose2: &[Mat44]) {
        debug_assert!(skeleton2.are_joints_correctly_ordered());

        // The first mapping is the top one, because parents are before their children
        let Some(root) = self.mappings.first().map(|m| m.joint_idx2) else { return };
        let mut locked: Vec<bool> = (0..skeleton2.get_joint_count()).map(|i| i == root).collect();
        for i in root + 1..locked.len() {
            if let Ok(parent) = usize::try_from(skeleton2.joints[i].parent_joint_index) {
                locked[i] = locked[parent];
            }
        }
        // The root places the whole ragdoll
        if let Some(root) = locked.get_mut(root) {
            *root = false;
        }
        self.lock_translations(skeleton2, &locked, neutral_pose2);
    }

    /// Maps a model space pose of skeleton 1 to a model space pose of skeleton 2. Joints without a mapping get their
    /// transform from the local space pose of skeleton 2, and the joints of a chain turn to its end.
    pub fn map(&self, pose1_model_space: &[Mat44], pose2_local_space: &[Mat44], pose2_model_space: &mut [Mat44]) {
        let out = pose2_model_space;
        for m in &self.mappings {
            out[m.joint_idx2] = pose1_model_space[m.joint_idx1] * m.joint1_to_2;
        }

        for c in &self.chains {
            let (start, end) = (c.joint_indices2[0], c.joint_indices2.len() - 1);

            // The end of the chain with the local space transforms
            let chain_end = c.joint_indices2[1..].iter().fold(out[start], |m, &j| m * pose2_local_space[j]);

            // Turn the start of the chain from the direction of skeleton 2 to that of skeleton 1
            let actual = chain_end.get_translation() - out[start].get_translation();
            let desired = pose1_model_space[c.joint_indices1[c.joint_indices1.len() - 1]].get_translation()
                - pose1_model_space[c.joint_indices1[0]].get_translation();
            let rotation = Quat::from_to(actual, desired);
            let turned = Mat44::rotation(rotation) * out[start].get_rotation();
            out[start].set_rotation(turned);

            // The joints between the first and the last one
            for pair in c.joint_indices2[..end].windows(2) {
                out[pair[1]] = out[pair[0]] * pose2_local_space[pair[1]];
            }
        }

        for u in &self.unmapped {
            out[u.joint_idx] = match usize::try_from(u.parent_joint_idx) {
                Ok(parent) => {
                    debug_assert!(parent < u.joint_idx, "Joints must be ordered: parents first");
                    out[parent] * pose2_local_space[u.joint_idx]
                }
                Err(_) => pose2_local_space[u.joint_idx],
            };
        }

        // A locked root stays as it is: C++ reads the matrix before the array
        for l in &self.locked_translations {
            if let Ok(parent) = usize::try_from(l.parent_joint_idx) {
                let translation = out[parent] * l.translation;
                out[l.joint_idx].set_translation(translation);
            }
        }
    }

    /// Maps a model space pose of skeleton 2 to one of skeleton 1, with the direct mappings only.
    pub fn map_reverse(&self, pose2_model_space: &[Mat44], pose1_model_space: &mut [Mat44]) {
        for m in &self.mappings {
            pose1_model_space[m.joint_idx1] = pose2_model_space[m.joint_idx2] * m.joint2_to_1;
        }
    }

    /// The joint of skeleton 2 that joint `joint1_idx` maps to. C++: `GetMappedJointIdx`.
    pub fn get_mapped_joint_idx(&self, joint1_idx: usize) -> Option<usize> {
        self.mappings.iter().find(|m| m.joint_idx1 == joint1_idx).map(|m| m.joint_idx2)
    }

    /// Whether the translation of joint `joint2_idx` is locked.
    pub fn is_joint_translation_locked(&self, joint2_idx: usize) -> bool {
        self.locked_translations.iter().any(|l| l.joint_idx == joint2_idx)
    }
}
