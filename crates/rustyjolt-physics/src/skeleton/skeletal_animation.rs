// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `SkeletalAnimation.h`.

use crate::SkeletonPose;
use rustyjolt_math::*;
use rustyjolt_stream::{binary_state, rtti};

/// The local space transformation of a joint, relative to its parent. C++: `SkeletalAnimation::JointState`.
#[derive(Clone, Copy, Debug)]
pub struct JointState {
    /// The rotation.
    pub rotation: Quat,
    /// The translation.
    pub translation: Vec3,
}

impl Default for JointState {
    fn default() -> Self {
        Self { rotation: Quat::identity(), translation: Vec3::zero() }
    }
}

binary_state!(JointState { rotation, translation });
rtti!(JointState, "SkeletalAnimation::JointState" { "mRotation": rotation, "mTranslation": translation });

impl JointState {
    /// Sets the state from a local space matrix.
    pub fn from_matrix(&mut self, matrix: Mat44) {
        self.rotation = matrix.get_quaternion();
        self.translation = matrix.get_translation();
    }

    /// The state as a matrix.
    pub fn to_matrix(&self) -> Mat44 {
        Mat44::rotation_translation(self.rotation, self.translation)
    }
}

/// A [`JointState`] at a time. C++: `SkeletalAnimation::Keyframe`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Keyframe {
    /// The state.
    pub state: JointState,
    /// The time in seconds.
    pub time: f32,
}

binary_state!(Keyframe { time, state });
rtti!(Keyframe, "SkeletalAnimation::Keyframe" { ..state, "mTime": time });

/// The keys of one joint. C++: `SkeletalAnimation::AnimatedJoint`.
#[derive(Clone, Debug, Default)]
pub struct AnimatedJoint {
    /// The name of the joint.
    pub joint_name: String,
    /// The keys, in the order of their times.
    pub keyframes: Vec<Keyframe>,
}

binary_state!(AnimatedJoint { joint_name, keyframes });
rtti!(AnimatedJoint, "SkeletalAnimation::AnimatedJoint" { "mJointName": joint_name, "mKeyframes": keyframes });

/// The animation of a skinned mesh.
#[derive(Clone, Debug)]
pub struct SkeletalAnimation {
    /// The joints and their keys.
    pub animated_joints: Vec<AnimatedJoint>,
    /// Whether the animation starts again after its end.
    /// C++: `SkeletalAnimation::SetIsLooping`.
    pub is_looping: bool,
}

impl Default for SkeletalAnimation {
    fn default() -> Self {
        Self { animated_joints: Vec::new(), is_looping: true }
    }
}

binary_state!(SkeletalAnimation { animated_joints, is_looping });
rtti!(SkeletalAnimation, "SkeletalAnimation" { "mAnimatedJoints": animated_joints, "mIsLooping": is_looping });

impl SkeletalAnimation {
    /// The length in seconds: the time of the last key of the first joint.
    pub fn get_duration(&self) -> f32 {
        self.animated_joints.first().and_then(|joint| joint.keyframes.last()).map_or(0.0, |key| key.time)
    }

    /// Scales the translations of all keys.
    pub fn scale_joints(&mut self, scale: f32) {
        for key in self.animated_joints.iter_mut().flat_map(|joint| &mut joint.keyframes) {
            key.state.translation *= scale;
        }
    }

    /// Sets the joints of `pose` to their state at `time`. Joints without keys, and joints that the pose does not have,
    /// are skipped.
    pub fn sample(&self, time: f32, pose: &mut SkeletonPose) {
        debug_assert!(time >= 0.0);
        let duration = self.get_duration();
        let time = if duration > 0.0 && self.is_looping { time % duration } else { time };

        for joint in &self.animated_joints {
            let keys = &joint.keyframes;
            let index = pose.skeleton.as_ref().and_then(|s| s.get_joint_index(&joint.joint_name));
            let Some(state) = index.and_then(|i| pose.joints.get_mut(i)) else { continue };
            let (Some(first), Some(last)) = (keys.first(), keys.last()) else { continue };

            // Binary search for the first key at or after `time`
            let (mut high, mut low) = (keys.len() as i32, -1);
            while high - low > 1 {
                let probe = (high + low) / 2;
                if keys[probe as usize].time < time {
                    low = probe;
                } else {
                    high = probe;
                }
            }

            *state = if low == -1 {
                first.state
            } else if high == keys.len() as i32 {
                last.state
            } else {
                let (s1, s2) = (keys[low as usize], keys[low as usize + 1]);
                let fraction = (time - s1.time) / (s2.time - s1.time);
                JointState {
                    translation: (1.0 - fraction) * s1.state.translation + fraction * s2.state.translation,
                    rotation: s1.state.rotation.slerp(s2.state.rotation, fraction),
                }
            };
        }
    }
}
