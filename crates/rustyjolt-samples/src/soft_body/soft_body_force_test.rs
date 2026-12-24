// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::{cloth_attributes, create_cloth};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers, perlin_noise3};
use rustyjolt_math::{Color, JPH_PI, Mat44, Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

/// A hanging cloth in a wind.
#[derive(Default)]
pub struct SoftBodyForceTest {
    time: f32,
    body_id: BodyID,
}

impl Sample for SoftBodyForceTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;

        const GRID_SIZE: u32 = 30;

        // Create hanging cloth
        let inv_mass = |x, z| if (x == 0 || x == GRID_SIZE - 1) && z == 0 { 0.0 } else { 1.0 };
        let flat = |_, _| Vec3::zero();
        let settings = create_cloth(GRID_SIZE, GRID_SIZE, 0.75, inv_mass, flat, EBendType::None, cloth_attributes())?;
        let cloth = SoftBodyCreationSettings::new(
            Arc::new(settings),
            RVec3::new(0.0, 15.0, 0.0),
            Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI),
            layers::MOVING,
        );
        self.body_id = context.body_interface().create_and_add_soft_body(&cloth, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        self.time += params.delta_time;

        // Apply a fluctuating force
        const MAX_FORCE: f32 = 10000.0;
        const MAX_ANGLE: f32 = degrees_to_radians(90.0);
        let strength = 0.5 * MAX_FORCE * (1.0 + perlin_noise3(0.0, 0.0, self.time / 2.0, 256, 256, 256));
        let angle = MAX_ANGLE * perlin_noise3(self.time / 10.0, 0.0, 0.0, 256, 256, 256);
        let force = Mat44::rotation_y(angle) * Vec3::new(0.0, 0.0, strength);
        context.body_interface().add_force(self.body_id, force, EActivation::Activate);

        // Draw the force
        let offset = RVec3::new(0.0, 10.0, 0.0);
        context.renderer.draw_arrow(offset, offset + 10.0 * force.normalized(), Color::GREEN, 0.1);
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}
