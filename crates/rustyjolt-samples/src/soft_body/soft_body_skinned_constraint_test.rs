// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::{cloth_attributes, create_cloth};
use crate::{CameraState, Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Color, JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3, sin, std_min};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

const NUM_VERTICES_X: u32 = 10;
const NUM_VERTICES_Z: u32 = 50;
const VERTEX_SPACING: f32 = 0.5;
const NUM_JOINTS: usize = 11;
const BODY_POS_Y: f32 = 20.0;

/// A cloth that follows the pose of joints.
pub struct SoftBodySkinnedConstraintTest {
    body_id: BodyID,
    time: f32,
    time_scale: f32,
    update_skinning: bool,
    enable_skin_constraints: bool,
    max_distance_multiplier: f32,
}

impl Default for SoftBodySkinnedConstraintTest {
    fn default() -> Self {
        Self {
            body_id: BodyID::default(),
            time: 0.0,
            time_scale: 1.0,
            update_skinning: true,
            enable_skin_constraints: true,
            max_distance_multiplier: 1.0,
        }
    }
}

fn get_world_space_pose(time: f32) -> [Mat44; NUM_JOINTS] {
    // Create local space pose
    let z = -0.5 * (NUM_VERTICES_Z - 1) as f32 * VERTEX_SPACING;
    let mut pose = [Mat44::translation(Vec3::new(0.0, BODY_POS_Y, z)); NUM_JOINTS];
    for (i, joint) in pose.iter_mut().enumerate().skip(1) {
        let amplitude = 0.25 * std_min(time, 2.0); // Fade effect in over time
        let rotation = Mat44::rotation_x(amplitude * sin(0.25 * JPH_PI * i as f32 + 2.0 * time));
        let length = (NUM_VERTICES_Z - 1) as f32 * VERTEX_SPACING / (NUM_JOINTS - 1) as f32;
        *joint = rotation * Mat44::translation(Vec3::new(0.0, 0.0, length));
    }

    // Convert to world space
    for i in 1..NUM_JOINTS {
        pose[i] = pose[i - 1] * pose[i];
    }

    pose
}

impl SoftBodySkinnedConstraintTest {
    fn skin_vertices(&self, context: &mut SampleContext, hard_skin_all: bool) {
        let Some(mut lock) = context.system.get_body_lock_interface().write(self.body_id) else { return };
        let mut body = lock.body();
        let com = body.as_ref().get_center_of_mass_transform();

        // Make pose relative to the center of mass of the body
        let mut pose = get_world_space_pose(self.time);
        let offset = com.inversed_rotation_translation().to_mat44();
        for m in &mut pose {
            *m = offset * *m;
        }

        let Some(mut mp) = body.get_soft_body_mut() else { return };
        mp.set_enable_skin_constraints(self.enable_skin_constraints);
        mp.set_skinned_max_distance_multiplier(self.max_distance_multiplier);
        if self.update_skinning || hard_skin_all {
            mp.skin_vertices(com, &pose, hard_skin_all).expect("the joints of the settings");
        }
    }
}

impl Sample for SoftBodySkinnedConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;

        // Where we'll place the body
        let body_translation = RVec3::new(0.0, BODY_POS_Y.into(), 0.0);

        // Make first and last row kinematic
        let inv_mass = |_, z| if z == 0 || z == NUM_VERTICES_Z - 1 { 0.0 } else { 1.0 };
        let flat = |_, _| Vec3::zero();
        let mut settings = create_cloth(
            NUM_VERTICES_X,
            NUM_VERTICES_Z,
            VERTEX_SPACING,
            inv_mass,
            flat,
            EBendType::None,
            cloth_attributes(),
        )?;

        // Make edges soft
        for e in &mut settings.edge_constraints {
            e.compliance = 1.0e-3;
        }

        // Create inverse bind matrices by moving the bind pose to the center of mass space for the body
        let mut bind_pose = get_world_space_pose(0.0);
        let offset = Mat44::translation(-Vec3::from(body_translation));
        for m in &mut bind_pose {
            *m = offset * *m;
        }
        for (i, m) in bind_pose.iter().enumerate() {
            settings.inv_bind_matrices.push(InvBind::new(i as u32, m.inversed()));
        }

        // Create skinned vertices
        let get_vertex = |x: u32, z: u32| x + z * NUM_VERTICES_X;
        for z in 0..NUM_VERTICES_Z {
            for x in 0..NUM_VERTICES_X {
                let vertex_idx = get_vertex(x, z);
                let vertex = &settings.vertices[vertex_idx as usize];
                let max_distance = if vertex.inv_mass > 0.0 { 2.0 } else { 0.0 };
                let mut skinned = Skinned::new(vertex_idx, max_distance, 0.1, 40.0);

                // Find closest joints
                let (mut closest_joint, mut prev_closest_joint) = (0, 0);
                let (mut closest_joint_dist, mut prev_closest_joint_dist) = (f32::MAX, f32::MAX);
                for (i, joint) in bind_pose.iter().enumerate() {
                    let dist = (vertex.position.z - joint.get_translation().get_z()).abs();
                    if dist < closest_joint_dist {
                        prev_closest_joint = closest_joint;
                        prev_closest_joint_dist = closest_joint_dist;
                        closest_joint = i as u32;
                        closest_joint_dist = dist;
                    } else if dist < prev_closest_joint_dist {
                        prev_closest_joint = i as u32;
                        prev_closest_joint_dist = dist;
                    }
                }
                if closest_joint_dist == 0.0 {
                    // Hard skin to closest joint
                    skinned.weights[0] = SkinWeight::new(closest_joint, 1.0);
                } else {
                    // Skin to two closest joints
                    skinned.weights[0] = SkinWeight::new(closest_joint, 1.0 / closest_joint_dist);
                    skinned.weights[1] = SkinWeight::new(prev_closest_joint, 1.0 / prev_closest_joint_dist);
                    skinned.normalize_weights();
                }

                settings.skinned_constraints.push(skinned);
            }
        }

        // Calculate the information needed for skinned constraints
        settings.calculate_skinned_constraint_normals()?;

        // Optimize the settings (note that this is the second time we call this, the first time was in
        // SoftBodyCreator::CreateCloth, this is a bit wasteful but we must do it because we added more constraints)
        settings.optimize()?;

        // Create the body
        let settings = Arc::new(settings);
        let cloth = SoftBodyCreationSettings::new(settings, body_translation, Quat::identity(), layers::MOVING);
        let bodies = context.body_interface();
        self.body_id = bodies.create_soft_body(&cloth)?;
        bodies.add_body(self.body_id, EActivation::Activate)?;

        // Initially hard skin all vertices to the pose
        self.skin_vertices(context, true);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Draw the pose pre step
        let pose = get_world_space_pose(self.time);
        for i in 1..NUM_JOINTS {
            let (from, to) = (pose[i - 1].get_translation(), pose[i].get_translation());
            context.renderer.draw_arrow(RVec3::from(from), RVec3::from(to), Color::GREEN, 0.1);
            context.renderer.draw_coordinate_system(RMat44::from(pose[i]), 0.5);
        }

        // Update time
        self.time += self.time_scale * params.delta_time;

        // Calculate skinned vertices but do not hard skin them
        self.skin_vertices(context, false);
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera.pos = RVec3::new(15.0, 30.0, 15.0);
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let time_scale = Value::Float { value: &mut self.time_scale, min: 0.0, max: 10.0, step: 0.1 };
        let multiplier = Value::Float { value: &mut self.max_distance_multiplier, min: 0.0, max: 10.0, step: 0.1 };
        vec![
            Setting { name: "Time Scale".into(), value: time_scale, restart: false },
            Setting { name: "Update Skinning".into(), value: Value::Bool(&mut self.update_skinning), restart: false },
            Setting {
                name: "Enable Skin Constraints".into(),
                value: Value::Bool(&mut self.enable_skin_constraints),
                restart: false,
            },
            Setting { name: "Max Distance Multiplier".into(), value: multiplier, restart: false },
        ]
    }
}
