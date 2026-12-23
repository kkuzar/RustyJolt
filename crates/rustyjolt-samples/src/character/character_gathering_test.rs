// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::character_base_test::{HEIGHT_STANDING, RADIUS_STANDING, standing_capsule, supporting_volume};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers, perlin_noise3};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

const NUM_CHARACTERS_X: i32 = 20;
const NUM_CHARACTERS_Y: i32 = 20;
const CHARACTER_SPEED: f32 = 6.0;
const COLLISION_TOLERANCE: f32 = 0.05;

/// Many characters that move towards the origin.
#[derive(Default)]
pub struct CharacterGatheringTest {
    characters: Vec<Character>,
}

impl Sample for CharacterGatheringTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const N: usize = 128;
        let cell_size = 1.0;
        let max_height = 5.0;

        // Create height field
        let at = |i: usize| i as f32 * 8.0 / N as f32;
        let terrain =
            (0..N * N).map(|i| max_height * perlin_noise3(at(i % N), 0.0, at(i / N), 256, 256, 256)).collect();
        let offset = -0.5 * cell_size * N as f32;
        let height_field = Arc::new(HeightFieldShapeSettings::new(
            terrain,
            Vec3::new(offset, -2.0, offset),
            Vec3::new(cell_size, 1.0, cell_size),
            N as u32,
            Vec::new(),
            Vec::new(),
        ));
        let (identity, motion) = (Quat::identity(), EMotionType::Static);
        let settings = BodyCreationSettings::with_shape_settings(
            height_field,
            RVec3::zero(),
            identity,
            motion,
            layers::NON_MOVING,
        );
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // Create characters
        let shape = standing_capsule(HEIGHT_STANDING, RADIUS_STANDING, 1.0)?;
        for y in 0..NUM_CHARACTERS_Y {
            for x in 0..NUM_CHARACTERS_X {
                let settings = CharacterSettings {
                    base: CharacterBaseSettings {
                        shape: Some(shape.clone()),
                        supporting_volume: supporting_volume(),
                        ..Default::default()
                    },
                    layer: layers::MOVING,
                    ..Default::default()
                };
                let at = |i: i32, n: i32| 5.0 * (i - n / 2) as Real;
                let position = RVec3::new(at(x, NUM_CHARACTERS_X), 2.0, at(y, NUM_CHARACTERS_Y));
                let character = Character::new(&settings, position, identity, 0, &context.system)?;
                character.add_to_physics_system(&context.system, EActivation::Activate)?;
                self.characters.push(character);
            }
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let system = &context.system;
        for character in self.characters.iter().filter(|c| c.is_supported()) {
            // Update velocity
            let current_velocity = character.get_linear_velocity(system);
            let movement_direction = -Vec3::from(character.get_position(system)).normalized();
            let mut desired_velocity = CHARACTER_SPEED * movement_direction;
            desired_velocity.set_y(current_velocity.get_y());
            let new_velocity = 0.75 * current_velocity + 0.25 * desired_velocity;
            character.set_linear_velocity(system, new_velocity);
        }
    }

    fn post_physics_update(&mut self, context: &mut SampleContext, _delta_time: f32) {
        // Fetch the new ground properties
        for character in &mut self.characters {
            character.post_simulation(&context.system, COLLISION_TOLERANCE);
        }
    }
}
