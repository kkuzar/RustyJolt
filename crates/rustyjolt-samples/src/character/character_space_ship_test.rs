// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::character_base_test::{
    HEIGHT_STANDING, RADIUS_STANDING, camera_behind, control_input, draw_character_shape, standing_capsule,
    supporting_volume,
};
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3, cos, sin};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::{Arc, Mutex, PoisonError};

const CHARACTER_SPEED: f32 = 6.0;
const JUMP_SPEED: f32 = 4.0;

/// The linear and angular velocity of the ship, which the character does not feel.
#[derive(Default)]
struct Dampeners(Mutex<(Vec3, Vec3)>);

/// A character on a fast space ship.
#[derive(Default)]
pub struct CharacterSpaceShipTest {
    character: Option<CharacterVirtual>,
    space_ship: BodyID,
    space_ship_previous_transform: RMat44Value,
    velocity: Arc<Dampeners>,
    time: f32,
    desired_velocity: Vec3,
    jump: bool,
    was_jump: bool,
}

/// `RMat44` has no default.
struct RMat44Value(RMat44);

impl Default for RMat44Value {
    fn default() -> Self {
        Self(RMat44::identity())
    }
}

impl CharacterContactListener for Dampeners {
    fn on_adjust_body_velocity(
        &self,
        _character: &CharacterVirtual,
        _body2: BodyRef,
        linear_velocity: &mut Vec3,
        angular_velocity: &mut Vec3,
    ) {
        // Cancel out velocity of space ship (= engage inertial dampeners!)
        let (linear, angular) = *self.0.lock().unwrap_or_else(PoisonError::into_inner);
        *linear_velocity -= linear;
        *angular_velocity -= angular;
    }
}

impl CharacterSpaceShipTest {
    fn character(&self) -> &CharacterVirtual {
        self.character.as_ref().expect("initialize made it")
    }

    fn update_ship_velocity(&self, context: &SampleContext) {
        // Make it a rocky ride...
        let linear = Vec3::new(sin(self.time), 0.0, cos(self.time)) * 50.0;
        let angular = Vec3::new(sin(2.0 * self.time), 1.0, cos(2.0 * self.time)) * 0.5;
        *self.velocity.0.lock().unwrap_or_else(PoisonError::into_inner) = (linear, angular);
        context.body_interface().set_linear_and_angular_velocity(self.space_ship, linear, angular);
    }
}

impl Sample for CharacterSpaceShipTest {
    fn initialize(&mut self, context: &mut SampleContext) -> std::result::Result<(), Error> {
        // Dimensions of our space ship
        let (height, ring_height, radius) = (2.0, 0.2, 100.0);
        let ship_position = RVec3::new(-25.0, 15.0, 0.0);

        // Create floor for reference
        context.create_floor(200.0)?;

        // Create 'player' character
        let settings = CharacterVirtualSettings {
            base: CharacterBaseSettings {
                shape: Some(standing_capsule(HEIGHT_STANDING, RADIUS_STANDING, 1.0)?),
                supporting_volume: supporting_volume(),
                ..Default::default()
            },
            ..Default::default()
        };
        let position = ship_position + Vec3::new(0.0, height, 0.0);
        let mut character = CharacterVirtual::new(&settings, position, Quat::identity(), 0, &context.system)?;
        character.set_listener(Some(self.velocity.clone()));
        self.character = Some(character);

        // Create the space ship
        let mut compound = StaticCompoundShapeSettings::default();
        let square = |x: f32| x * x;
        let mut h = ring_height;
        while h < height {
            let ring_radius = (square(radius) - square(radius - height - ring_height + h)).sqrt();
            let ring = CylinderShape::new(h, ring_radius, DEFAULT_CONVEX_RADIUS, None)?;
            compound.base.add_shape(Vec3::zero(), Quat::identity(), Shape::from(ring), 0);
            h += ring_height;
        }
        let (motion, layer) = (EMotionType::Kinematic, layers::MOVING);
        let settings = BodyCreationSettings::new(compound.create()?, ship_position, Quat::identity(), motion, layer);
        let bodies = context.body_interface();
        self.space_ship = bodies.create_and_add_body(&settings, EActivation::Activate)?;
        self.space_ship_previous_transform.0 = bodies.get_center_of_mass_transform(self.space_ship);
        Ok(())
    }

    fn process_input(&mut self, context: &mut SampleContext, params: &InputParams) {
        let input = control_input(params);

        // Calculate the desired velocity in local space to the ship based on the camera forward
        let transform = context.body_interface().get_center_of_mass_transform(self.space_ship);
        let forward = transform.get_rotation().multiply_3x3_transposed(params.camera.forward);
        let forward = Vec3::new(forward.get_x(), 0.0, forward.get_z()).normalized_or(Vec3::axis_x());
        let input = Quat::from_to(Vec3::axis_x(), forward) * input;

        // Smooth the player input in local space to the ship
        self.desired_velocity = 0.25 * input * CHARACTER_SPEED + 0.75 * self.desired_velocity;

        // Check actions
        self.jump = params.keyboard.is_key_pressed_and_triggered(Key::RControl, &mut self.was_jump);
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        self.time += params.delta_time;

        // Update the character so it stays relative to the space ship
        let transform = context.body_interface().get_center_of_mass_transform(self.space_ship);
        let previous = self.space_ship_previous_transform.0;
        let system = &context.system;
        let character = self.character.as_mut().expect("initialize made it");
        let position = transform * previous.inversed() * character.get_position();
        character.set_position(system, position);

        // Update the character rotation and its up vector to match the new up vector of the ship
        character.set_up(transform.get_axis_y());
        character.set_rotation(system, transform.get_quaternion());

        // Draw character pre update (the sim is also drawn pre update). The position already matches
        // the new position of the ship
        draw_character_shape(context, character.get_shape(), character.get_center_of_mass_transform());

        // Determine new character velocity
        let up = character.get_up();
        let current_vertical_velocity = character.get_linear_velocity().dot(previous.get_axis_y()) * up;
        let ground_velocity = character.get_ground_velocity();
        let mut new_velocity;
        if character.get_ground_state() == EGroundState::OnGround // If on ground
            && (current_vertical_velocity.get_y() - ground_velocity.get_y()) < 0.1
        // And not moving away from ground
        {
            // Assume velocity of ground when on ground
            new_velocity = ground_velocity;

            // Jump
            if self.jump {
                new_velocity += JUMP_SPEED * up;
            }
        } else {
            new_velocity = current_vertical_velocity;
        }

        // Gravity always acts relative to the ship
        let gravity = transform.multiply_3x3(system.get_gravity());
        new_velocity += gravity * params.delta_time;

        // Transform player input to world space
        new_velocity += transform.multiply_3x3(self.desired_velocity);

        // Update character velocity
        character.set_linear_velocity(new_velocity);

        // Update the character position
        let broad_phase_layer = system.get_default_broad_phase_layer_filter(layers::MOVING);
        let object_layer = system.get_default_layer_filter(layers::MOVING);
        let filters = CharacterFilters {
            broad_phase_layer: &broad_phase_layer,
            object_layer: &object_layer,
            ..Default::default()
        };
        character.set_debug_renderer(Some(context.renderer.clone()), params.draw_switches);
        character.extended_update(system, params.delta_time, gravity, &ExtendedUpdateSettings::default(), &filters);

        // Update previous transform
        self.space_ship_previous_transform.0 = transform;

        self.update_ship_velocity(context);
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        // The local space offset, look down the x axis and slightly down
        camera.pos = RVec3::zero();
        camera.forward = Vec3::new(10.0, -2.0, 0.0).normalized();
    }

    fn get_camera_pivot(&self, _context: &SampleContext, heading: f32, pitch: f32) -> RMat44 {
        camera_behind(self.character().get_position(), heading, pitch)
    }

    fn save_input_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.desired_velocity.save_binary_state(stream)?;
        self.jump.save_binary_state(stream)
    }

    fn restore_input_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        let stream = &mut StreamIn::without_factory(stream);
        self.desired_velocity.restore_binary_state(stream)?;
        self.jump.restore_binary_state(stream)
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.character().save_state(stream)?;
        self.time.save_binary_state(stream)?;
        self.space_ship_previous_transform.0.save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.character.as_mut().expect("initialize made it").restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.time.restore_binary_state(stream)?;
        self.space_ship_previous_transform.0.restore_binary_state(stream)?;
        self.update_ship_velocity(context);
        Ok(())
    }
}
