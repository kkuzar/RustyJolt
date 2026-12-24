// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::character_base_test::{
    HEIGHT_STANDING, RADIUS_STANDING, control_input, draw_character_shape, standing_capsule, supporting_volume,
};
use crate::random::Random;
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RMat44, RVec3, Vec3, cos, sin};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::{Arc, OnceLock, Weak};

const PLANET_RADIUS: f32 = 20.0;
const CHARACTER_SPEED: f32 = 6.0;
const JUMP_SPEED: f32 = 4.0;

/// Pulls the bodies to the center of the planet, and keeps the spheres from pushing the character.
#[derive(Default)]
struct Planet(OnceLock<Weak<PhysicsSystem>>);

/// A character that walks on a planet.
#[derive(Default)]
pub struct CharacterPlanetTest {
    planet: Arc<Planet>,
    character: Option<CharacterVirtual>,
    desired_velocity: Vec3,
    desired_velocity_world: Vec3,
    jump: bool,
    was_jump: bool,
}

impl PhysicsStepListener for Planet {
    fn on_step(&self, context: &StepListenerContext) {
        let Some(system) = self.0.get().and_then(Weak::upgrade) else {
            return;
        };

        // Use the length of the global gravity vector
        let gravity = context.gravity.length();

        for id in system.get_active_bodies(EBodyType::RigidBody) {
            if let Some(body) = context.step.body(id) {
                // Apply gravity towards the center of the planet
                let position = body.get_position();
                let mass = 1.0 / body.get_inverse_mass();
                let force = -gravity * mass * Vec3::from(position).normalized();
                context.body_interface().add_force(id, force, EActivation::DontActivate);
            }
        }
    }
}

impl CharacterContactListener for Planet {
    fn on_contact_added(
        &self,
        _character: &CharacterVirtual,
        _contact: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        // We don't want the spheres to push the player character
        settings.can_push_character = false;
    }
}

impl CharacterPlanetTest {
    fn character(&self) -> &CharacterVirtual {
        self.character.as_ref().expect("initialize made it")
    }
}

impl Sample for CharacterPlanetTest {
    fn initialize(&mut self, context: &mut SampleContext) -> std::result::Result<(), Error> {
        let bodies = context.body_interface();

        // Create planet
        let planet = BodyCreationSettings::new(
            SphereShape::new(PLANET_RADIUS, None)?,
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Static,
            layers::NON_MOVING,
        );
        bodies.create_and_add_body(&planet, EActivation::DontActivate)?;

        // Create spheres
        let mut sphere = BodyCreationSettings::new(
            SphereShape::new(0.5, None)?,
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Dynamic,
            layers::MOVING,
        );
        sphere.gravity_factor = 0.0; // We do our own gravity
        sphere.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        sphere.mass_properties_override.mass = 10.0;
        sphere.angular_damping = 0.5;
        let mut random = Random::default();
        for _ in 0..200 {
            let theta = random.range(0.0, JPH_PI);
            let phi = random.range(0.0, 2.0 * JPH_PI);
            sphere.position = RVec3::from(1.1 * PLANET_RADIUS * Vec3::unit_spherical(theta, phi));
            bodies.create_and_add_body(&sphere, EActivation::Activate)?;
        }

        // Register to receive OnStep callbacks to apply gravity
        _ = self.planet.0.set(Arc::downgrade(&context.system));
        context.system.add_step_listener(self.planet.clone());

        // Create 'player' character
        let settings = CharacterVirtualSettings {
            base: CharacterBaseSettings {
                shape: Some(standing_capsule(HEIGHT_STANDING, RADIUS_STANDING, 1.0)?),
                supporting_volume: supporting_volume(),
                ..Default::default()
            },
            ..Default::default()
        };
        let position = RVec3::from(Vec3::new(0.0, PLANET_RADIUS, 0.0));
        let mut character = CharacterVirtual::new(&settings, position, Quat::identity(), 0, &context.system)?;
        character.set_listener(Some(self.planet.clone()));
        self.character = Some(character);
        Ok(())
    }

    fn process_input(&mut self, _context: &mut SampleContext, params: &InputParams) {
        // Smooth the player input
        self.desired_velocity = 0.25 * control_input(params) * CHARACTER_SPEED + 0.75 * self.desired_velocity;

        // Convert player input to world space
        let up = self.character().get_up();
        let right = params.camera.forward.cross(up).normalized_or(Vec3::axis_z());
        let forward = up.cross(right).normalized_or(Vec3::axis_x());
        self.desired_velocity_world = right * self.desired_velocity.get_z() + forward * self.desired_velocity.get_x();

        // Check actions
        self.jump = params.keyboard.is_key_pressed_and_triggered(Key::RControl, &mut self.was_jump);
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let system = &context.system;
        let character = self.character.as_mut().expect("initialize made it");

        // Calculate up vector based on position on planet surface
        let old_up = character.get_up();
        let up = Vec3::from(character.get_position()).normalized();
        character.set_up(up);

        // Rotate capsule so it points up relative to the planet surface
        character.set_rotation(system, (Quat::from_to(old_up, up) * character.get_rotation()).normalized());

        // Draw character pre update (the sim is also drawn pre update)
        draw_character_shape(context, character.get_shape(), character.get_center_of_mass_transform());

        // Determine new character velocity
        let current_vertical_velocity = character.get_linear_velocity().dot(up) * up;
        let ground_velocity = character.get_ground_velocity();
        let mut new_velocity;
        if character.get_ground_state() == EGroundState::OnGround // If on ground
            && (current_vertical_velocity - ground_velocity).dot(up) < 0.1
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

        // Apply gravity
        let gravity = -up * system.get_gravity().length();
        new_velocity += gravity * params.delta_time;

        // Apply player input
        new_velocity += self.desired_velocity_world;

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
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera.pos = RVec3::new(0.0, 0.5, 0.0);
        camera.forward = Vec3::new(1.0, -0.3, 0.0).normalized();
    }

    fn get_camera_pivot(&self, _context: &SampleContext, heading: f32, pitch: f32) -> RMat44 {
        // The center of the character + distance behind based on the heading and pitch of the camera
        let forward = Vec3::new(cos(pitch) * cos(heading), sin(pitch), cos(pitch) * sin(heading));
        let character = self.character();
        let position = character.get_position() - 5.0 * (character.get_rotation() * forward);
        RMat44::rotation_translation(character.get_rotation(), position)
    }

    fn save_input_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.desired_velocity.save_binary_state(stream)?;
        self.desired_velocity_world.save_binary_state(stream)?;
        self.jump.save_binary_state(stream)
    }

    fn restore_input_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        let stream = &mut StreamIn::without_factory(stream);
        self.desired_velocity.restore_binary_state(stream)?;
        self.desired_velocity_world.restore_binary_state(stream)?;
        self.jump.restore_binary_state(stream)
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.character().save_state(stream)?;

        // Save character up, it's not stored by default but we use it to update the rotation of the character
        self.character().get_up().save_binary_state(stream)
    }

    fn restore_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        let character = self.character.as_mut().expect("initialize made it");
        character.restore_state(stream)?;
        let mut up = character.get_up();
        up.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        character.set_up(up);
        Ok(())
    }
}
