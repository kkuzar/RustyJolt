// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Color, Float3, JPH_PI, Quat, RVec3, Vec3, cos, degrees_to_radians, sin};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::collections::VecDeque;
use std::sync::Arc;

const RLS_NUM_VERTICES: u32 = 10;

fn vertex(position: Float3, inv_mass: f32) -> SoftBodySharedSettingsVertex {
    SoftBodySharedSettingsVertex { position, inv_mass, ..Default::default() }
}

/// Structures of rods.
#[derive(Default)]
pub struct SoftBodyCosseratRodConstraintTest {
    time: f32,
    soft_bodies: Vec<BodyID>,
    rls_body_id: BodyID,
    rls_first_rod: u32,
    rls_last_rod: u32,
}

impl SoftBodyCosseratRodConstraintTest {
    fn add(
        &mut self,
        context: &mut SampleContext,
        settings: SoftBodySharedSettings,
        position: RVec3,
        edit: impl FnOnce(&mut SoftBodyCreationSettings),
    ) -> Result<BodyID, Error> {
        let settings = Arc::new(settings);
        let mut body = SoftBodyCreationSettings::new(settings, position, Quat::identity(), layers::MOVING);
        edit(&mut body);
        let id = context.body_interface().create_and_add_soft_body(&body, EActivation::Activate)?;
        self.soft_bodies.push(id);
        Ok(id)
    }
}

impl Sample for SoftBodyCosseratRodConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;

        // Create a hanging helix
        {
            const RADIUS: f32 = 0.5;
            const NUM_VERTICES: u32 = 128;
            const HEIGHT: f32 = 5.0;
            const NUM_CYCLES: f32 = 10.0;

            let mut helix_settings = SoftBodySharedSettings::default();
            for i in 0..NUM_VERTICES {
                let fraction = i as f32 / (NUM_VERTICES - 1) as f32;

                let alpha = NUM_CYCLES * 2.0 * JPH_PI * fraction;
                let position = Float3::new(RADIUS * sin(alpha), 0.5 * (1.0 - fraction * HEIGHT), RADIUS * cos(alpha));
                helix_settings.vertices.push(vertex(position, if i == 0 { 0.0 } else { 1.0e-2 }));

                if i > 0 {
                    helix_settings.rod_stretch_shear_constraints.push(RodStretchShear::new(i - 1, i, 0.0));
                }

                if i > 1 {
                    helix_settings.rod_bend_twist_constraints.push(RodBendTwist::new(i - 2, i - 1, 0.0));
                }
            }

            helix_settings.calculate_rod_properties()?;
            helix_settings.optimize()?;

            self.add(context, helix_settings, RVec3::new(-10.0, 10.0, 0.0), |_| {})?;
        }

        // Create a line segment fixed on both ends and rotating in world space
        {
            let mut rls_settings = SoftBodySharedSettings::default();
            for i in 0..RLS_NUM_VERTICES {
                let inv_mass = if i == 0 || i == RLS_NUM_VERTICES - 1 { 0.0 } else { 1.0e-2 };
                rls_settings.vertices.push(vertex(Float3::new(0.0, -(i as f32), 0.0), inv_mass));

                if i > 0 {
                    rls_settings.rod_stretch_shear_constraints.push(RodStretchShear::new(i - 1, i, 1.0e-5));
                }

                if i > 1 {
                    rls_settings.rod_bend_twist_constraints.push(RodBendTwist::new(i - 2, i - 1, 1.0e-5));
                }
            }

            rls_settings.calculate_rod_properties()?;
            let results = rls_settings.optimize()?;
            self.rls_first_rod = results.rod_stretch_shear_constraint_remap[0];
            // 1 less rods than vertices
            self.rls_last_rod = results.rod_stretch_shear_constraint_remap[RLS_NUM_VERTICES as usize - 2];

            let position = RVec3::new(0.0, 10.0, 0.0);
            self.rls_body_id = self.add(context, rls_settings, position, |rls| rls.update_position = false)?;
        }

        // Create a tree with a static root
        {
            // Root particle
            let mut tree_settings = SoftBodySharedSettings::default();
            tree_settings.vertices.push(vertex(Float3::new(0.0, 0.0, 0.0), 0.0));

            // Create branches
            struct Branch {
                previous_vertex: u32,
                previous_rod: Option<u32>,
                direction: Vec3,
                depth: u32,
            }
            let mut branches = VecDeque::new();
            branches.push_back(Branch { previous_vertex: 0, previous_rod: None, direction: Vec3::axis_y(), depth: 0 });
            // Take the next branch
            while let Some(branch) = branches.pop_front() {
                // Create vertex
                let previous_vertex = &tree_settings.vertices[branch.previous_vertex as usize];
                let position = (Vec3::from(previous_vertex.position) + branch.direction).store_float3();
                let inv_mass = if branch.depth > 0 { 2.0 * previous_vertex.inv_mass } else { 1.0e-3 };
                let new_vertex = tree_settings.vertices.len() as u32;
                tree_settings.vertices.push(vertex(position, inv_mass));

                // Create rod
                let new_rod = tree_settings.rod_stretch_shear_constraints.len() as u32;
                let rod = RodStretchShear::new(branch.previous_vertex, new_vertex, 0.0);
                tree_settings.rod_stretch_shear_constraints.push(rod);
                if let Some(previous_rod) = branch.previous_rod {
                    tree_settings.rod_bend_twist_constraints.push(RodBendTwist::new(previous_rod, new_rod, 0.0));
                }

                // Create sub branches
                if branch.depth < 10 {
                    for i in 0..2 {
                        // Determine new child direction
                        let angle = degrees_to_radians(-15.0 + i as f32 * 30.0);
                        let axis = if branch.depth & 1 != 0 { Vec3::axis_z() } else { Vec3::axis_x() };
                        let new_direction = Quat::rotation(axis, angle) * branch.direction;

                        // Create new branch
                        branches.push_back(Branch {
                            previous_vertex: new_vertex,
                            previous_rod: Some(new_rod),
                            direction: new_direction,
                            depth: branch.depth + 1,
                        });
                    }
                }
            }

            tree_settings.calculate_rod_properties()?;
            tree_settings.optimize()?;

            self.add(context, tree_settings, RVec3::new(10.0, 0.0, 0.0), |_| {})?;
        }

        // Create a weed like structure
        {
            // Root particle
            let mut weed_settings = SoftBodySharedSettings::default();

            const NUM_VERTICES: u32 = 64;
            const NUM_STRANDS: u32 = 50;

            let mut random = Random::default();

            for _ in 0..NUM_STRANDS {
                // Place at a random location
                let radius = random.range(0.0, 1.0);
                let theta = random.range(0.0, 2.0 * JPH_PI);
                let root_pos = Vec3::new(radius * sin(theta), 0.0, radius * cos(theta));

                // Randomize the phase of the wave
                let phase1 = random.range(0.0, 2.0 * JPH_PI);
                let phase2 = random.range(0.0, 2.0 * JPH_PI);

                let first_vertex = weed_settings.vertices.len() as u32;
                for i in 0..NUM_VERTICES {
                    // Generate a wavy pattern
                    let amplitude = 0.1 * sin(phase1 + i as f32 * 2.0 * JPH_PI / 8.0);
                    let pos = root_pos + Vec3::new(sin(phase2) * amplitude, 0.1 * i as f32, cos(phase2) * amplitude);

                    let inv_mass = if i == 0 { 0.0 } else { 0.1 };
                    weed_settings.vertices.push(vertex(pos.store_float3(), inv_mass));
                }

                let first_rod = weed_settings.rod_stretch_shear_constraints.len() as u32;
                for i in 0..NUM_VERTICES - 1 {
                    let rod = RodStretchShear::new(first_vertex + i, first_vertex + i + 1, 0.0);
                    weed_settings.rod_stretch_shear_constraints.push(rod);
                }

                for i in 0..NUM_VERTICES - 2 {
                    let bend_twist = RodBendTwist::new(first_rod + i, first_rod + i + 1, 0.0);
                    weed_settings.rod_bend_twist_constraints.push(bend_twist);
                }
            }

            weed_settings.calculate_rod_properties()?;
            weed_settings.optimize()?;

            let position = RVec3::new(20.0, 0.0, 0.0);
            self.add(context, weed_settings, position, |weed| weed.gravity_factor = 0.8)?;
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        self.time += params.delta_time;
        let locks = context.system.get_body_lock_interface();

        // Draw the soft body rods
        for &id in &self.soft_bodies {
            if let Some(lock) = locks.read(id) {
                let body = lock.body();
                let Some(mp) = body.get_soft_body() else { continue };
                let com = body.get_center_of_mass_transform();

                for r in &mp.get_settings().rod_stretch_shear_constraints {
                    let x0 = com * mp.get_vertex(r.vertex[0]).position;
                    let x1 = com * mp.get_vertex(r.vertex[1]).position;
                    context.renderer.draw_line(x0, x1, Color::WHITE);
                }
            }
        }

        // Update the end points of the rotating line segment
        if let Some(mut lock) = locks.write(self.rls_body_id) {
            let mut body = lock.body();
            let Some(mut mp) = body.get_soft_body_mut() else { return };

            let angular_velocity = degrees_to_radians(30.0);
            let r = Quat::rotation(Vec3::axis_x(), angular_velocity * self.time);

            // Rotate the end vertex
            mp.get_vertex_mut(RLS_NUM_VERTICES - 1).position =
                r * Vec3::new(0.0, -((RLS_NUM_VERTICES - 1) as f32), 0.0);

            // The rods have an inverse inertia of 0 because one of their end points has an inf mass of 0, so we need to
            // rotate the rods manually
            for rod in [self.rls_first_rod, self.rls_last_rod] {
                let bishop = mp.get_settings().rod_stretch_shear_constraints[rod as usize].bishop;
                mp.set_rod_rotation(rod, r * bishop);
                mp.set_rod_angular_velocity(rod, angular_velocity * Vec3::axis_x());
            }
        }
    }
}
