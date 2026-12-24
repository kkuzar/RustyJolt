// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::create_rig::add_ragdoll;
use super::ragdoll_loader::{self, EConstraintOverride, read_human};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RMat44, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

/// A ragdoll that follows an animation into a wall of boxes.
struct AnimatedRig {
    time: f32,
    ragdoll: Ragdoll,
    animation: Arc<SkeletalAnimation>,
    pose: SkeletonPose,
}

impl AnimatedRig {
    fn new(context: &SampleContext, motion_type: EMotionType, max_linear_velocity: Option<f32>) -> Result<Self, Error> {
        // Floor
        context.create_floor(200.0)?;

        // Wall
        let bodies = context.body_interface();
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.2), 0.01, None)?);
        for i in 0..3 {
            for j in i / 2..10 - (i + 1) / 2 {
                let x = -2.0 + j as f32 * 0.4 + if i & 1 != 0 { 0.2 } else { 0.0 };
                let position = RVec3::new(Real::from(x), Real::from(0.2 + i as f32 * 0.4), -2.0);
                let settings = BodyCreationSettings::new(
                    box_shape.clone(),
                    position,
                    Quat::identity(),
                    EMotionType::Dynamic,
                    layers::MOVING,
                );
                bodies.create_and_add_body(&settings, EActivation::DontActivate)?;
            }
        }

        // Bar to hit head against
        // (this should not affect a kinematic ragdoll)
        let bar = BodyCreationSettings::new(
            BoxShape::new(Vec3::new(2.0, 0.1, 0.1), 0.01, None)?,
            RVec3::new(0.0, 1.5, -2.0),
            Quat::identity(),
            EMotionType::Static,
            layers::NON_MOVING,
        );
        bodies.create_and_add_body(&bar, EActivation::DontActivate)?;

        // Load ragdoll
        let mut settings = ragdoll_loader::load("Human.tof", motion_type, EConstraintOverride::Ragdoll)?;
        if let Some(velocity) = max_linear_velocity {
            settings.parts.iter_mut().for_each(|part| part.body.max_linear_velocity = velocity);
        }

        // Create ragdoll
        let ragdoll = add_ragdoll(&Arc::new(settings), context)?;

        // Load animation
        let animation: Arc<SkeletalAnimation> = read_human("walk")?;

        // Initialize pose
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(ragdoll.get_ragdoll_settings().skeleton.clone().ok_or("no skeleton")?);

        // Position ragdoll
        animation.sample(0.0, &mut pose);
        pose.calculate_joint_matrices();
        ragdoll.set_pose(&context.system, &pose);
        Ok(Self { time: 0.0, ragdoll, animation, pose })
    }

    /// Goes to the pose of the next frame.
    fn drive(&mut self, context: &SampleContext, params: &PreUpdateParams) {
        let delta_time = params.delta_time;

        // Sample previous pose and draw it (ragdoll should have achieved this position)
        self.animation.sample(self.time, &mut self.pose);
        self.pose.calculate_joint_matrices();
        self.pose.draw(&params.pose_draw_settings, &*context.renderer, RMat44::identity());

        // Update time
        self.time += delta_time;

        // Sample new pose
        self.animation.sample(self.time, &mut self.pose);
        self.pose.calculate_joint_matrices();

        self.ragdoll.drive_to_pose_using_kinematics(&context.system, &self.pose, delta_time);
    }
}

/// A kinematic ragdoll in an animation.
#[derive(Default)]
pub struct KinematicRigTest(Option<AnimatedRig>);

/// A dynamic ragdoll that gets the velocities of an animation.
#[derive(Default)]
pub struct SoftKeyframedRigTest(Option<AnimatedRig>);

impl Sample for KinematicRigTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.0 = Some(AnimatedRig::new(context, EMotionType::Kinematic, None)?);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let Some(rig) = &mut self.0 else { return };
        rig.drive(context, params);
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.0.as_ref().map_or(Ok(()), |rig| rig.time.save_binary_state(stream))
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.0.as_mut().map_or(Ok(()), |rig| rig.time.restore_binary_state(&mut StreamIn::without_factory(stream)))
    }
}

impl Sample for SoftKeyframedRigTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    /// The maximum velocity avoids that the bodies jitter when the head hits the bar. It also limits how fast an animation
    /// can be: the ragdoll lags behind when the animation starts again. The limit does not have to be in the bodies, one can
    /// also calculate the velocities and clamp them.
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.0 = Some(AnimatedRig::new(context, EMotionType::Dynamic, Some(10.0))?);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let Some(rig) = &mut self.0 else { return };
        // Drive the ragdoll by setting velocities
        rig.drive(context, params);

        // Cancel gravity that will be applied in the next step
        rig.ragdoll.add_linear_velocity(&context.system, context.system.get_gravity() * params.delta_time);
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.0.as_ref().map_or(Ok(()), |rig| rig.time.save_binary_state(stream))
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.0.as_mut().map_or(Ok(()), |rig| rig.time.restore_binary_state(&mut StreamIn::without_factory(stream)))
    }
}
