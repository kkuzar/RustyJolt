// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3, sin};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result as IoResult;

/// Scales a sphere while it rolls over a terrain.
#[derive(Default)]
pub struct DynamicScaledShape {
    body_id: BodyID,
    time: f32,
}

impl Sample for DynamicScaledShape {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_height_field_terrain()?;

        // Create scaled sphere
        let shape = ScaledShape::new(Shape::from(SphereShape::new(2.0, None)?), Vec3::one())?;
        let (position, motion) = (RVec3::new(0.0, 10.0, 0.0), EMotionType::Dynamic);
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::MOVING);
        self.body_id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Update time
        self.time += params.delta_time;

        // The inner shape is always the sphere of the start
        let bodies = context.body_interface();
        let Some(Shape::Scaled(shape)) = bodies.get_shape(self.body_id) else { unreachable!() };

        // Rescale the sphere
        let new_scale = 1.0 + 0.5 * sin(self.time);
        let new_shape = shape.get_inner_shape().scale_shape(Vec3::replicate(new_scale)).unwrap();
        bodies.set_shape(self.body_id, new_shape, true, EActivation::Activate).unwrap();
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}
