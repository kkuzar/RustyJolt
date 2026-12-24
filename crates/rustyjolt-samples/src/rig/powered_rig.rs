// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::create_rig::add_ragdoll;
use super::ragdoll_loader::{self, EConstraintOverride, read_human};
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value};
use rustyjolt_math::{Color, RMat44, Vec3, std_max};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

const ANIMATIONS: [&str; 7] = ["neutral", "walk", "sprint", "dead_pose1", "dead_pose2", "dead_pose3", "dead_pose4"];

struct Rig {
    ragdoll: Ragdoll,
    animation: Arc<SkeletalAnimation>,
    previous_pose: SkeletonPose,
    pose: SkeletonPose,
}

/// A ragdoll with motors to the pose of an animation.
pub struct PoweredRigTest {
    animation: usize,
    /// Drive to pose using position motors (0) or position and velocity motors (1).
    motor_mode: usize,
    time: f32,
    rig: Option<Rig>,
}

impl Default for PoweredRigTest {
    fn default() -> Self {
        Self { animation: 2, motor_mode: 0, time: 0.0, rig: None }
    }
}

/// As `%.3g` of `printf`.
fn format_3g(value: f64) -> String {
    if !value.is_finite() {
        return value.to_string().to_lowercase();
    }
    let scientific = format!("{value:.2e}");
    let (digits, exponent) = scientific.split_once('e').expect("the format has an exponent");
    let exponent: i32 = exponent.parse().expect("the exponent is a number");
    let is_fixed = (-4..3).contains(&exponent);
    let fixed = format!("{value:.*}", (2 - exponent).clamp(0, 6) as usize);
    let number = if is_fixed { &*fixed } else { digits };
    let number = if number.contains('.') { number.trim_end_matches('0').trim_end_matches('.') } else { number };
    let sign = if exponent < 0 { '-' } else { '+' };
    if is_fixed { number.into() } else { format!("{number}e{sign}{:02}", exponent.abs()) }
}

impl Rig {
    /// The average and maximum distance of the joints from the last target. We drove to it in the last frame, so that is
    /// what we should have reached now.
    #[cfg_attr(feature = "double-precision", expect(clippy::useless_conversion))] // The length is `f64`
    fn measure_error(&mut self, context: &SampleContext) -> (f64, f64) {
        let (mut average, mut maximum) = (0.0, 0.0);
        let bodies = context.system.get_body_interface();
        let settings = self.ragdoll.get_ragdoll_settings().clone();
        for joint in 0..self.pose.get_joint_count() {
            let Ok(index) = usize::try_from(settings.get_constraint_index_for_body_index(joint)) else { continue };
            let constraint = self.ragdoll.with_constraint(&context.system, index, |constraint| {
                constraint.as_two_body_constraint().map(|c| (c.get_body2(), c.get_constraint_to_body2_matrix()))
            });
            let Some(Some((body2, constraint_to_body2))) = constraint else { continue };

            let target = RMat44::translation(self.pose.root_offset) * self.previous_pose.joint_matrices[joint];
            let actual = bodies.get_center_of_mass_transform(body2) * constraint_to_body2;
            let error = f64::from((target.get_translation() - actual.get_translation()).length());
            maximum = std_max(maximum, error);
            average += error;
        }
        (average / self.pose.get_joint_count() as f64, maximum)
    }
}

impl Sample for PoweredRigTest {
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

        // Load animation
        let animation: Arc<SkeletalAnimation> = read_human(ANIMATIONS[self.animation])?;

        // Initialize pose
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(ragdoll.get_ragdoll_settings().skeleton.clone().ok_or("no skeleton")?);
        let previous_pose = pose.clone();

        // Position ragdoll
        animation.sample(0.0, &mut pose);
        pose.calculate_joint_matrices();
        ragdoll.set_pose(&context.system, &pose);
        self.rig = Some(Rig { ragdoll, animation, previous_pose, pose });
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let Some(rig) = &mut self.rig else { return };
        let previous_time = self.time;

        // Update time
        self.time += params.delta_time;

        // Sample new pose
        rig.animation.sample(self.time, &mut rig.pose);

        // Place the root joint on the first body so that we draw the pose in the right place
        let (root_offset, rotation) = rig.ragdoll.get_root_transform(&context.system);
        // All the translation goes into the root offset
        let root = JointState { rotation, translation: Vec3::zero() };
        rig.pose.joints[0] = root;
        rig.pose.root_offset = root_offset;
        rig.pose.calculate_joint_matrices();
        rig.pose.draw(&params.pose_draw_settings, &*context.renderer, RMat44::identity());

        // Sample previous pose (you can also store this, but since we can scrub back in time we need to resample)
        rig.animation.sample(previous_time, &mut rig.previous_pose);
        rig.previous_pose.joints[0] = root;
        rig.previous_pose.root_offset = root_offset;
        rig.previous_pose.calculate_joint_matrices();

        let (average, maximum) = rig.measure_error(context);
        let text = format!("AvgErr: {}, MaxErr: {}", format_3g(average), format_3g(maximum));
        context.renderer.draw_text_3d(root_offset, &text, Color::WHITE, 0.1);

        let system = &context.system;
        if self.motor_mode == 0 {
            rig.ragdoll.drive_to_pose_using_motors(system, &rig.pose);
        } else {
            let (previous, pose) = (&rig.previous_pose, &rig.pose);
            rig.ragdoll.drive_to_pose_using_motors_with_velocity(system, previous, pose, params.delta_time);
        }
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let animation = Value::Choice { value: &mut self.animation, names: &ANIMATIONS };
        let motor = Value::Choice { value: &mut self.motor_mode, names: &["Position", "PositionAndVelocity"] };
        vec![
            Setting { name: "Select Animation".into(), value: animation, restart: true },
            Setting { name: "Motor".into(), value: motor, restart: false },
        ]
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}

#[cfg(test)]
mod tests {
    use super::format_3g;

    #[test]
    fn numbers_look_as_in_printf() {
        let numbers = [
            (0.0, "0"),
            (1.0, "1"),
            (0.0123456, "0.0123"),
            (0.00012999, "0.00013"),
            (0.0000123456, "1.23e-05"),
            (0.00001, "1e-05"),
            (0.0999999, "0.1"),
            (12.345, "12.3"),
            (999.6, "1e+03"),
            (123456.0, "1.23e+05"),
            (f64::NAN, "nan"),
            (f64::NEG_INFINITY, "-inf"),
        ];
        numbers.iter().for_each(|&(number, text)| assert_eq!(format_3g(number), text));
    }
}
