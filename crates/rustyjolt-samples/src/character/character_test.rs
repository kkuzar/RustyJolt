// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::character_base_test::{CharacterBaseTest, supporting_volume};
use crate::{CameraState, Error, InputParams, PreUpdateParams, Sample, SampleContext, Setting, layers};
use rustyjolt_debug::{CastShadow, DebugRenderer, DrawMode};
use rustyjolt_math::{Color, Quat, RMat44, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::{Arc, OnceLock};

const COLLISION_TOLERANCE: f32 = 0.05;

/// Draws a box around what touches the sensor.
#[derive(Default)]
struct Sensor(OnceLock<(Arc<dyn DebugRenderer>, BodyID)>);

/// The `Character` class in the test scene.
#[derive(Default)]
pub struct CharacterTest {
    base: CharacterBaseTest,
    sensor: Arc<Sensor>,
    character: Option<Character>,
}

impl CharacterTest {
    fn character(&self) -> &Character {
        self.character.as_ref().expect("initialize made it")
    }

    fn handle_input(&mut self, context: &SampleContext) {
        let system = &context.system;
        let base = &self.base;
        let character = self.character.as_mut().expect("initialize made it");

        // Cancel movement in opposite direction of normal when touching something we can't walk up
        let mut movement_direction = base.control_input;
        let ground_state = character.get_ground_state();
        if ground_state == EGroundState::OnSteepGround || ground_state == EGroundState::NotSupported {
            let normal = character.get_ground_normal();
            let normal = Vec3::new(normal.get_x(), 0.0, normal.get_z());
            let dot = normal.dot(movement_direction);
            if dot < 0.0 {
                movement_direction -= (dot * normal) / normal.length_sq();
            }
        }

        // Stance switch
        if base.switch_stance {
            let stances = base.stances();
            let standing = character.get_shape().ptr_eq(&stances.standing);
            let shape = if standing { &stances.crouching } else { &stances.standing };
            let max_penetration = 1.5 * system.get_physics_settings().penetration_slop;
            character.set_shape(system, shape.clone(), max_penetration);
        }

        if base.control_movement_during_jump.0 || character.is_supported() {
            // Update velocity
            let current_velocity = character.get_linear_velocity(system);
            let mut desired_velocity = base.character_speed.0 * movement_direction;
            if !desired_velocity.is_near_zero(1.0e-12) || current_velocity.get_y() < 0.0 || !character.is_supported() {
                desired_velocity.set_y(current_velocity.get_y());
            }
            let mut new_velocity = 0.75 * current_velocity + 0.25 * desired_velocity;

            // Jump
            if base.jump && ground_state == EGroundState::OnGround {
                new_velocity += Vec3::new(0.0, base.jump_speed.0, 0.0);
            }

            character.set_linear_velocity(system, new_velocity);
        }
    }
}

impl ContactListener for Sensor {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _manifold: &ContactManifold,
        _settings: &mut ContactSettings,
    ) {
        let (renderer, sensor) = self.0.get().expect("set in initialize");
        let other = if body1.get_id() == *sensor {
            body2
        } else if body2.get_id() == *sensor {
            body1
        } else {
            return;
        };
        renderer.draw_box(&other.get_world_space_bounds(), Color::GREEN, CastShadow::Off, DrawMode::Wireframe);
    }

    fn on_contact_persisted(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        // Same behavior as contact added
        self.on_contact_added(context, body1, body2, manifold, settings);
    }
}

impl Sample for CharacterTest {
    fn initialize(&mut self, context: &mut SampleContext) -> std::result::Result<(), Error> {
        self.base.initialize(context)?;
        _ = self.sensor.0.set((context.renderer.clone(), self.base.sensor_body));

        // Create 'player' character
        let settings = CharacterSettings {
            base: CharacterBaseSettings {
                max_slope_angle: degrees_to_radians(45.0),
                shape: Some(self.base.stances().standing.clone()),
                supporting_volume: supporting_volume(),
                ..Default::default()
            },
            layer: layers::MOVING,
            friction: 0.5,
            ..Default::default()
        };
        let character = Character::new(&settings, RVec3::zero(), Quat::identity(), 0, &context.system)?;
        character.add_to_physics_system(&context.system, EActivation::Activate)?;
        self.character = Some(character);
        Ok(())
    }

    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.sensor.clone())
    }

    fn process_input(&mut self, _context: &mut SampleContext, params: &InputParams) {
        self.base.process_input(params);
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let position = self.character().get_position(&context.system);
        self.base.pre_physics_update(context, params, position);
        self.handle_input(context);

        // Draw state of character
        let character = self.character();
        let transform = character.get_world_transform(&context.system);
        let velocity = character.get_linear_velocity(&context.system);
        self.base.draw_character_state(context, character.base(), transform, velocity);
    }

    fn post_physics_update(&mut self, context: &mut SampleContext, _delta_time: f32) {
        // Fetch the new ground properties
        let character = self.character.as_mut().expect("initialize made it");
        character.post_simulation(&context.system, COLLISION_TOLERANCE);
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        CharacterBaseTest::get_initial_camera(camera);
    }

    fn get_camera_pivot(&self, _context: &SampleContext, heading: f32, pitch: f32) -> RMat44 {
        self.base.get_camera_pivot(heading, pitch)
    }

    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        self.base.settings()
    }

    fn save_input_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_input_state(stream)
    }

    fn restore_input_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_input_state(stream)
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.character().save_state(stream)?;
        self.character().get_shape().ptr_eq(&self.base.stances().standing).save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let character = self.character.as_mut().expect("initialize made it");
        character.restore_state(stream)?;
        let stances = self.base.stances();
        let mut standing = character.get_shape().ptr_eq(&stances.standing);
        standing.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        let shape = if standing { &stances.standing } else { &stances.crouching };
        character.set_shape(&context.system, shape.clone(), f32::MAX);
        Ok(())
    }
}
