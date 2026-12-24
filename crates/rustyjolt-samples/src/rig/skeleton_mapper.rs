// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::create_rig::add_ragdoll;
use super::ragdoll_loader::{self, EConstraintOverride, read_human};
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value};
use rustyjolt_math::{Color, Mat44, RMat44, RVec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

struct Rig {
    ragdoll: Ragdoll,
    animation: Arc<SkeletalAnimation>,
    animation_skeleton: Arc<Skeleton>,
    ragdoll_to_animated: SkeletonMapper,
    animated_pose: SkeletonPose,
    ragdoll_pose: SkeletonPose,
}

impl Rig {
    fn calculate_ragdoll_pose(&mut self, time: f32) {
        // Sample new animated pose
        self.animation.sample(time, &mut self.animated_pose);
        self.animated_pose.calculate_joint_matrices();

        // Map to ragdoll pose
        self.ragdoll_to_animated.map_reverse(&self.animated_pose.joint_matrices, &mut self.ragdoll_pose.joint_matrices);
        self.ragdoll_pose.calculate_joint_states();
    }
}

/// A ragdoll that follows an animation of a skeleton with more joints.
#[derive(Default)]
pub struct SkeletonMapperTest {
    lock_translations: bool,
    time: f32,
    rig: Option<Rig>,
}

impl Sample for SkeletonMapperTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Load ragdoll
        let settings = ragdoll_loader::load("Human.tof", EMotionType::Dynamic, EConstraintOverride::Ragdoll)?;

        // Create ragdoll
        let ragdoll = add_ragdoll(&Arc::new(settings), context)?;

        // Load neutral animation for ragdoll
        let neutral_ragdoll: Arc<SkeletalAnimation> = read_human("neutral")?;

        // Load animation skeleton
        let mut animation_skeleton: Arc<Skeleton> = read_human("skeleton_hd")?;
        Arc::make_mut(&mut animation_skeleton).calculate_parent_joint_indices();

        // Load neutral animation
        let neutral_animation: Arc<SkeletalAnimation> = read_human("neutral_hd")?;

        // Load test animation
        let animation = read_human("jog_hd")?;

        // Initialize pose
        let ragdoll_skeleton = ragdoll.get_ragdoll_settings().skeleton.clone().ok_or("no skeleton")?;
        let (mut animated_pose, mut ragdoll_pose) = (SkeletonPose::default(), SkeletonPose::default());
        animated_pose.set_skeleton(animation_skeleton.clone());
        ragdoll_pose.set_skeleton(ragdoll_skeleton.clone());

        // Calculate neutral poses and initialize skeleton mapper
        neutral_ragdoll.sample(0.0, &mut ragdoll_pose);
        ragdoll_pose.calculate_joint_matrices();
        neutral_animation.sample(0.0, &mut animated_pose);
        animated_pose.calculate_joint_matrices();
        let mut ragdoll_to_animated = SkeletonMapper::default();
        ragdoll_to_animated.initialize(
            &ragdoll_skeleton,
            &ragdoll_pose.joint_matrices,
            &animation_skeleton,
            &animated_pose.joint_matrices,
            &mut SkeletonMapper::default_can_map_joint,
        );

        // Optionally lock translations (this can be used to prevent ragdolls from stretching)
        if self.lock_translations {
            ragdoll_to_animated.lock_all_translations(&animation_skeleton, &animated_pose.joint_matrices);
        }

        // Calculate initial pose and set it
        let mut rig = Rig { ragdoll, animation, animation_skeleton, ragdoll_to_animated, animated_pose, ragdoll_pose };
        rig.calculate_ragdoll_pose(self.time);
        rig.ragdoll.set_pose(&context.system, &rig.ragdoll_pose);
        self.rig = Some(rig);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let Some(rig) = &mut self.rig else { return };
        // Update time
        self.time += params.delta_time;

        // Drive the ragdoll pose and drive motors to reach it
        rig.calculate_ragdoll_pose(self.time);
        rig.ragdoll.drive_to_pose_using_motors(&context.system, &rig.ragdoll_pose);

        // Draw animated skeleton
        let draw_pose = |pose: &SkeletonPose, offset| pose.draw(&params.pose_draw_settings, &*context.renderer, offset);
        let draw_text = |position, text| context.renderer.draw_text_3d(position, text, Color::WHITE, 0.2);
        let animated = rig.animated_pose.root_offset + rig.animated_pose.joint_matrices[0].get_translation();
        draw_pose(&rig.animated_pose, RMat44::identity());
        draw_text(animated, "Animated");

        // Draw mapped skeleton
        let offset = RMat44::translation(RVec3::new(1.0, 0.0, 0.0));
        draw_pose(&rig.ragdoll_pose, offset);
        draw_text(offset * animated, "Reverse Mapped");

        // Get ragdoll pose in model space
        let mut root_offset = RVec3::zero();
        let mut pose1_model = vec![Mat44::zero(); rig.ragdoll_pose.get_joint_count()];
        rig.ragdoll.get_pose_matrices(&context.system, &mut root_offset, &mut pose1_model);

        // Get animated pose in local space
        let mut pose2_local = vec![Mat44::zero(); rig.animated_pose.get_joint_count()];
        rig.animated_pose.calculate_local_space_joint_matrices(&mut pose2_local);

        // Map ragdoll to animated pose, filling in the extra joints using the local space animated pose
        let mut pose2_world = SkeletonPose::default();
        pose2_world.set_skeleton(rig.animation_skeleton.clone());
        pose2_world.root_offset = root_offset;
        rig.ragdoll_to_animated.map(&pose1_model, &pose2_local, &mut pose2_world.joint_matrices);

        // Draw mapped pose
        draw_pose(&pose2_world, offset);
        draw_text(offset * pose2_world.joint_matrices[1].get_translation(), "Mapped");
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let value = Value::Bool(&mut self.lock_translations);
        vec![Setting { name: "Lock Translations".into(), value, restart: true }]
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}
