// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `SkeletonPose.h`.

use crate::{JointState, Skeleton};
use rustyjolt_math::*;
use std::sync::Arc;

/// An instance of a skeleton: the pose that it is in.
#[derive(Clone, Debug, Default)]
pub struct SkeletonPose {
    /// The skeleton, see [`set_skeleton`](Self::set_skeleton).
    pub skeleton: Option<Arc<Skeleton>>,
    /// An offset of the root, and so of all joints.
    /// C++: `SkeletonPose::SetRootOffset`.
    pub root_offset: RVec3,
    /// The local space state of each joint.
    /// C++: `SkeletonPose::GetJoint` is one element.
    pub joints: Vec<JointState>,
    /// The matrix of each joint, from joint space to model space.
    /// C++: `SkeletonPose::GetJointMatrix` is one element.
    pub joint_matrices: Vec<Mat44>,
}

impl SkeletonPose {
    /// Sets the skeleton and sizes the arrays to it. New matrices are the identity.
    pub fn set_skeleton(&mut self, skeleton: Arc<Skeleton>) {
        self.joints.resize(skeleton.get_joint_count(), JointState::default());
        self.joint_matrices.resize(skeleton.get_joint_count(), Mat44::identity());
        self.skeleton = Some(skeleton);
    }

    /// The number of joints.
    pub fn get_joint_count(&self) -> usize {
        self.joints.len()
    }

    /// Makes the matrices from the joint states. The parents must be before their children.
    pub fn calculate_joint_matrices(&mut self) {
        let Some(skeleton) = &self.skeleton else { return };
        for (i, (state, joint)) in self.joints.iter().zip(&skeleton.joints).enumerate() {
            self.joint_matrices[i] = state.to_matrix();

            if let Ok(parent) = usize::try_from(joint.parent_joint_index) {
                debug_assert!(parent < i, "Joints must be ordered: parents first");
                self.joint_matrices[i] = self.joint_matrices[parent] * self.joint_matrices[i];
            }
        }
    }

    /// Makes the joint states from the matrices.
    pub fn calculate_joint_states(&mut self) {
        let Some(skeleton) = &self.skeleton else { return };
        for (i, (state, joint)) in self.joints.iter_mut().zip(&skeleton.joints).enumerate() {
            let local = match usize::try_from(joint.parent_joint_index) {
                Ok(parent) => self.joint_matrices[parent].inversed() * self.joint_matrices[i],
                Err(_) => self.joint_matrices[i],
            };
            state.translation = local.get_translation();
            state.rotation = local.get_quaternion();
        }
    }

    /// Writes the local space matrices of the joint states. `matrices` has one element for each joint.
    pub fn calculate_local_space_joint_matrices(&self, matrices: &mut [Mat44]) {
        debug_assert!(matrices.len() >= self.joints.len());
        matrices.iter_mut().zip(&self.joints).for_each(|(matrix, state)| *matrix = state.to_matrix());
    }
}
