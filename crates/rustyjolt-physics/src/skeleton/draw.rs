// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `SkeletonPose::Draw`.

use crate::SkeletonPose;
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, RMat44};

/// What [`SkeletonPose::draw`] draws. C++: `SkeletonPose::DrawSettings`.
#[derive(Clone, Copy, Debug)]
pub struct SkeletonPoseDrawSettings {
    /// A line from each joint to its parent.
    pub draw_joints: bool,
    /// The axes of each joint.
    pub draw_joint_orientations: bool,
    /// The name of each joint.
    pub draw_joint_names: bool,
}

impl Default for SkeletonPoseDrawSettings {
    fn default() -> Self {
        Self { draw_joints: true, draw_joint_orientations: true, draw_joint_names: false }
    }
}

impl SkeletonPose {
    /// Draws the matrices of the joints. `offset` is the identity by default in C++.
    pub fn draw(&self, settings: &SkeletonPoseDrawSettings, renderer: &dyn DebugRenderer, offset: RMat44) {
        let Some(skeleton) = &self.skeleton else { return };
        let offset = offset * RMat44::translation(self.root_offset);

        for (joint, &matrix) in skeleton.joints.iter().zip(&self.joint_matrices) {
            let transform = offset * matrix;
            let position = transform.get_translation();

            if settings.draw_joints
                && let Ok(parent) = usize::try_from(joint.parent_joint_index)
            {
                let parent = offset * self.joint_matrices[parent].get_translation();
                renderer.draw_line(parent, position, Color::GREEN);
            }

            if settings.draw_joint_orientations {
                renderer.draw_coordinate_system(transform, 0.05);
            }

            if settings.draw_joint_names {
                renderer.draw_text_3d(position, &joint.name, Color::WHITE, 0.05);
            }
        }
    }
}
