// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::ragdoll_loader::{self, EConstraintOverride, read_human};
use crate::random::Random;
use crate::{Error, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Color, JPH_PI, Quat, RMat44, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// The distances of the piles from the origin, the same distance along each axis.
const DISTANCES: [Real; 9] = [0.0, 1.0e3, 5.0e3, 1.0e4, 5.0e4, 1.0e5, 1.0e6, 1.0e7, 1.0e8];
/// The labels of the piles. The menu is there before the piles.
const LABELS: [&str; 9] = ["0 km", "1 km", "5 km", "10 km", "50 km", "100 km", "1000 km", "10000 km", "100000 km"];

fn origin(pile: usize) -> RVec3 {
    RVec3::replicate(DISTANCES[pile]) / Real::sqrt(3.0)
}

/// Piles of ragdolls at various distances from the origin.
pub struct BigWorldTest {
    draw_wireframe: bool,
    /// For each pile but the one at the origin, which is drawn normally.
    draw_pile: [bool; 8],
    /// The pile that the camera shows.
    pivot: usize,
    piles: Vec<Vec<Ragdoll>>,
}

impl Default for BigWorldTest {
    fn default() -> Self {
        Self { draw_wireframe: true, draw_pile: [true; 8], pivot: 0, piles: Vec::new() }
    }
}

impl Sample for BigWorldTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const PILE_SIZE: usize = 5;

        // Default terrain
        let floor = context.create_mesh_terrain()?;
        let bodies = context.body_interface();
        let shape = bodies.get_shape(floor).ok_or("no floor")?;

        // Load ragdoll
        let settings = ragdoll_loader::load("Human.tof", EMotionType::Dynamic, EConstraintOverride::Ragdoll)?;
        let settings = Arc::new(settings);

        // Load animation
        let animation: Arc<SkeletalAnimation> = read_human("dead_pose1")?;
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(settings.skeleton.clone().ok_or("no skeleton")?);
        animation.sample(0.0, &mut pose);

        // Determine rotation for each ragdoll in the pile
        let mut random = Random::default();
        let root = pose.joints[0].rotation;
        let rotation = [(); PILE_SIZE].map(|_| Quat::rotation(Vec3::axis_y(), random.range(0.0, JPH_PI)) * root);

        // Create piles at various distances
        for pile in 0..DISTANCES.len() {
            // Calculate origin for this simulation assuming we want to be 'distance' away and the same distance along each
            // coordinate axis
            let origin = origin(pile);

            // Create floor (floor at 0 was already created)
            if pile != 0 {
                let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
                let floor = BodyCreationSettings::new(shape.clone(), origin, Quat::identity(), motion, layer);
                bodies.create_and_add_body(&floor, EActivation::DontActivate)?;
            }

            // Create pile of ragdolls
            let mut ragdolls = Vec::new();
            for (i, &rotation) in rotation.iter().enumerate() {
                // Create ragdoll
                let mut ragdoll = settings.create_ragdoll(0, 0, &context.system)?;

                // Override root
                pose.joints[0] = JointState { rotation, translation: Vec3::zero() };
                pose.root_offset = origin + Vec3::new(0.0, 2.0 + 0.6 * i as f32, 0.0);
                pose.calculate_joint_matrices();

                // Drive to pose
                ragdoll.set_pose(&context.system, &pose);
                ragdoll.drive_to_pose_using_motors(&context.system, &pose);
                ragdoll.add_to_physics_system(&context.system, EActivation::Activate)?;

                ragdolls.push(ragdoll);
            }
            self.piles.push(ragdolls);
        }
        Ok(())
    }

    /// C++ also draws the shapes of the piles, as if they were at the origin.
    fn pre_physics_update(&mut self, context: &mut SampleContext, _: &crate::PreUpdateParams) {
        let locks = context.system.get_body_lock_interface();
        for (i, ragdolls) in self.piles.iter().enumerate().skip(1) {
            // Check if we need to draw this pile
            if !self.draw_pile[i - 1] {
                continue;
            }
            let color = Color::get_distinct_color(i - 1);
            let mut first = true;
            for &id in ragdolls.iter().flat_map(|ragdoll| ragdoll.get_body_ids()) {
                let Some(lock) = locks.read(id) else { continue };
                let body = lock.body();
                // Shift the transform back to the origin
                let mut transform = body.get_center_of_mass_transform();
                transform.set_translation(transform.get_translation() - origin(i));
                // Draw distance label for the first body
                if first {
                    context.renderer.draw_text_3d(transform.get_translation(), LABELS[i], color, 0.2);
                    first = false;
                }
                let wireframe = self.draw_wireframe;
                let switches = Default::default();
                let settings = ShapeDrawSettings { color, use_material_colors: false, wireframe, switches };
                body.get_shape().draw(&*context.renderer, transform, Vec3::one(), &settings);
            }
        }
    }

    fn get_camera_pivot(&self, _: &SampleContext, _heading: f32, _pitch: f32) -> RMat44 {
        RMat44::translation(self.get_draw_offset())
    }

    fn get_draw_offset(&self) -> RVec3 {
        origin(self.pivot)
    }

    fn get_status_string(&self) -> String {
        if cfg!(feature = "double-precision") {
            String::new()
        } else {
            "Use the feature double-precision for an accurate simulation!".into()
        }
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let setting = |name: String, value, restart| Setting { name, value, restart };
        // Draw in wireframe?
        let wireframe = Value::Bool(&mut self.draw_wireframe);
        let mut settings = vec![setting("Draw distant scenes in wireframe".into(), wireframe, false)];

        // Enable / disable drawing of a particular distance
        for (draw, label) in self.draw_pile.iter_mut().zip(&LABELS[1..]) {
            settings.push(setting(format!("Draw pile at {label}"), Value::Bool(draw), false));
        }

        // Goto pile at a particular distance
        settings.push(setting("Goto pile".into(), Value::Choice { value: &mut self.pivot, names: &LABELS }, true));
        settings
    }
}
