// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What a pose draws. See `oracle/src/PhysDrawSkeleton.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use super::draw_logger::{DrawLogger, quat};
use super::vec3;
use rustyjolt_math::RMat44;
use rustyjolt_physics::*;
use rustyjolt_testkit::Golden;
use std::sync::Arc;

#[test]
fn draw_skeleton() {
    Golden::load("phys.draw_skeleton").check("pose", |i, o| {
        let mut skeleton = Skeleton::default();
        for name in ('a'..).take(i.i32() as usize) {
            skeleton.add_joint_with_parent(&format!("joint {name}"), i.i32());
        }
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(Arc::new(skeleton));
        pose.root_offset = vec3(i).into();
        for joint in &mut pose.joints {
            joint.rotation = quat(i);
            joint.translation = vec3(i);
        }
        pose.calculate_joint_matrices();
        let mut settings = SkeletonPoseDrawSettings::default();
        if i.i32() != 0 {
            settings.draw_joints = i.i32() != 0;
            settings.draw_joint_orientations = i.i32() != 0;
            settings.draw_joint_names = i.i32() != 0;
        }
        let offset = RMat44::rotation_translation(quat(i), vec3(i).into());
        let logger = DrawLogger::new();
        pose.draw(&settings, logger.dynamic(), offset);
        logger.result(o);
    });
}
