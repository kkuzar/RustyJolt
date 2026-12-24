// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};

/// Debris that switches between two layers.
pub struct ChangeObjectLayerTest {
    moving: BodyID,
    debris: Vec<BodyID>,
    is_debris: bool,
    time: f32,
}

impl Default for ChangeObjectLayerTest {
    fn default() -> Self {
        Self { moving: BodyID::default(), debris: Vec::new(), is_debris: true, time: 0.0 }
    }
}

/// A position above the floor and a rotation.
fn placement(random: &mut Random, size: f32) -> (RVec3, Quat) {
    let x = random.range(-size, size);
    let z = random.range(-size, size);
    (RVec3::new(Real::from(x), 2.0, Real::from(z)), Quat::random(|| random.bits()))
}

impl ChangeObjectLayerTest {
    fn update_layers(&self, context: &SampleContext) {
        let layer = if self.is_debris { layers::DEBRIS } else { layers::MOVING };
        for &id in &self.debris {
            _ = context.body_interface().set_object_layer(id, layer);
        }
    }
}

impl Sample for ChangeObjectLayerTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // A dynamic box in the MOVING layer
        let settings = BodyCreationSettings::new(
            BoxShape::new(Vec3::new(5.0, 0.1, 5.0), DEFAULT_CONVEX_RADIUS, None)?,
            RVec3::new(0.0, 1.5, 0.0),
            Quat::identity(),
            EMotionType::Dynamic,
            layers::MOVING,
        );
        self.moving = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;

        // Lots of dynamic objects in the DEBRIS layer
        let mut random = Random::default();
        for _ in 0..50 {
            let (position, rotation) = placement(&mut random, 10.0);
            let shape = BoxShape::new(Vec3::replicate(0.1), DEFAULT_CONVEX_RADIUS, None)?;
            let (motion, layer) = (EMotionType::Dynamic, layers::DEBRIS);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
            self.debris.push(context.body_interface().create_and_add_body(&settings, EActivation::Activate)?);
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        const SWITCH_TIME: f32 = 2.0;

        // Increment time
        self.time += params.delta_time;

        if self.time >= SWITCH_TIME {
            self.is_debris = !self.is_debris;
            let bodies = context.body_interface();

            // Reposition moving object
            bodies.set_position(self.moving, RVec3::new(0.0, 1.5, 0.0), EActivation::Activate);

            let mut random = Random::default();
            let layer = if self.is_debris { layers::DEBRIS } else { layers::MOVING };
            for &id in &self.debris {
                // Reposition debris
                let (position, rotation) = placement(&mut random, 7.5);
                bodies.set_position_and_rotation(id, position, rotation, EActivation::Activate);

                // And update layer
                _ = bodies.set_object_layer(id, layer);
            }

            self.time = 0.0;
        }
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)?;
        self.is_debris.save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        let mut input = StreamIn::without_factory(stream);
        self.time.restore_binary_state(&mut input)?;
        self.is_debris.restore_binary_state(&mut input)?;

        // Restore layer
        self.update_layers(context);
        Ok(())
    }
}
