// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::character_base_test::{CharacterBaseTest, draw_character_shape, draw_padded_character, supporting_volume};
use crate::{CameraState, Error, InputParams, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_debug::{CastShadow, DebugRenderer, DrawMode};
use rustyjolt_math::{Color, Quat, RMat44, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

/// What the callbacks and the sample share.
#[derive(Default)]
struct Shared {
    /// True when the player is pressing movement controls.
    allow_sliding: bool,
    /// Track active contacts for debugging purposes.
    active_contacts: Vec<ContactKey>,
    player_can_push_other_characters: bool,
    other_characters_can_push_player: bool,
}

/// The listener of all characters.
struct Listener {
    renderer: Arc<dyn DebugRenderer>,
    player: CharacterID,
    sensor_body: BodyID,
    conveyor_belt_body: BodyID,
    ramp_blocks: Vec<BodyID>,
    shared: Mutex<Shared>,
}

/// The test configuration settings, with their values in C++.
struct Configuration {
    back_face_mode: usize,
    up_rotation_x: f32,
    up_rotation_z: f32,
    max_slope_angle: f32,
    max_strength: f32,
    character_padding: f32,
    penetration_recovery_speed: f32,
    predictive_contact_distance: f32,
    enable_walk_stairs: bool,
    enable_stick_to_floor: bool,
    enhanced_internal_edge_removal: bool,
    create_inner_body: bool,
    enable_character_inertia: bool,
    player_can_push_other_characters: bool,
    other_characters_can_push_player: bool,
}

impl Default for Configuration {
    fn default() -> Self {
        Self {
            back_face_mode: 1,
            up_rotation_x: 0.0,
            up_rotation_z: 0.0,
            max_slope_angle: 45.0,
            max_strength: 100.0,
            character_padding: 0.02,
            penetration_recovery_speed: 1.0,
            predictive_contact_distance: 0.1,
            enable_walk_stairs: true,
            enable_stick_to_floor: true,
            enhanced_internal_edge_removal: false,
            create_inner_body: false,
            enable_character_inertia: true,
            player_can_push_other_characters: true,
            other_characters_can_push_player: true,
        }
    }
}

/// The `CharacterVirtual` class in the test scene.
#[derive(Default)]
pub struct CharacterVirtualTest {
    base: CharacterBaseTest,
    configuration: Configuration,
    character: Option<CharacterVirtual>,
    listener: Option<Arc<Listener>>,
    /// Smoothed value of the player input.
    desired_velocity: Vec3,
}

impl Listener {
    fn shared(&self) -> MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn contact_common(
        &self,
        character: &CharacterVirtual,
        contact: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        // Draw a box around the character when it enters the sensor
        if contact.key.body_b == self.sensor_body {
            let com = character.get_center_of_mass_transform();
            let bounds = character.get_shape().get_world_space_bounds_r(com, Vec3::one());
            self.renderer.draw_box(&bounds, Color::GREEN, CastShadow::Off, DrawMode::Wireframe);
        }

        // Dynamic boxes on the ramp go through all permutations
        if let Some(index) = self.ramp_blocks.iter().position(|&id| id == contact.key.body_b) {
            settings.can_push_character = index & 1 != 0;
            settings.can_receive_impulses = index & 2 != 0;
        }

        // If we encounter an object that can push the player, enable sliding
        if character.get_id() == self.player
            && settings.can_push_character
            && contact.motion_type_b != EMotionType::Static
        {
            self.shared().allow_sliding = true;
        }
    }

    fn character_contact_common(
        &self,
        character: &CharacterVirtual,
        contact: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        let is_player = character.get_id() == self.player;
        let other_is_player = contact.character_b.as_ref().is_some_and(|other| other.get_id() == self.player);

        // Characters can only be pushed in their own update
        let mut shared = self.shared();
        settings.can_push_character = if shared.player_can_push_other_characters {
            shared.other_characters_can_push_player || other_is_player
        } else {
            shared.other_characters_can_push_player && is_player
        };

        // If the player can be pushed by the other virtual character, we allow sliding
        if is_player && settings.can_push_character {
            shared.allow_sliding = true;
        }
    }

    fn added(&self, character: &CharacterVirtual, key: ContactKey) {
        if character.get_id() == self.player {
            let mut shared = self.shared();
            debug_assert!(!shared.active_contacts.contains(&key), "an add that should have been a persisted contact");
            shared.active_contacts.push(key);
        }
    }

    fn persisted(&self, character: &CharacterVirtual, key: ContactKey) {
        if character.get_id() == self.player {
            debug_assert!(
                self.shared().active_contacts.contains(&key),
                "a persisted contact that should have been an add"
            );
        }
    }

    fn removed(&self, character: &CharacterVirtual, key: ContactKey) {
        if character.get_id() == self.player {
            let mut shared = self.shared();
            let index = shared.active_contacts.iter().position(|&c| c == key);
            debug_assert!(index.is_some(), "a remove of a contact that has not been added");
            if let Some(index) = index {
                shared.active_contacts.remove(index);
            }
        }
    }
}

impl CharacterContactListener for Listener {
    fn on_contact_validate(&self, character: &CharacterVirtual, contact: &CharacterContact) -> bool {
        // Only accept back facing contacts if the surface normal (which was flipped) points outside of a cone of
        // 30 degrees from the up axis (to prevent being able to stand on upside down faces)
        !contact.is_back_facing_contact || contact.surface_normal.dot(character.get_up()) < 0.866025
    }

    fn on_adjust_body_velocity(
        &self,
        _character: &CharacterVirtual,
        body2: BodyRef,
        linear_velocity: &mut Vec3,
        _angular_velocity: &mut Vec3,
    ) {
        // Apply artificial velocity to the character when standing on the conveyor belt
        if body2.get_id() == self.conveyor_belt_body {
            *linear_velocity += Vec3::new(0.0, 0.0, 2.0);
        }
    }

    fn on_contact_added(
        &self,
        character: &CharacterVirtual,
        contact: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        self.contact_common(character, contact, settings);
        self.added(character, contact.key);
    }

    fn on_contact_persisted(
        &self,
        character: &CharacterVirtual,
        contact: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        self.contact_common(character, contact, settings);
        self.persisted(character, contact.key);
    }

    fn on_contact_removed(&self, character: &CharacterVirtual, body_id2: BodyID, sub_shape_id2: SubShapeID) {
        self.removed(character, ContactKey::body(body_id2, sub_shape_id2));
    }

    fn on_character_contact_added(
        &self,
        character: &CharacterVirtual,
        contact: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        self.character_contact_common(character, contact, settings);
        self.added(character, contact.key);
    }

    fn on_character_contact_persisted(
        &self,
        character: &CharacterVirtual,
        contact: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        self.character_contact_common(character, contact, settings);
        self.persisted(character, contact.key);
    }

    fn on_character_contact_removed(
        &self,
        character: &CharacterVirtual,
        other_character_id: CharacterID,
        sub_shape_id2: SubShapeID,
    ) {
        self.removed(character, ContactKey::character(other_character_id, sub_shape_id2));
    }

    fn on_contact_solve(
        &self,
        character: &CharacterVirtual,
        _body_id2: BodyID,
        _sub_shape_id2: SubShapeID,
        _contact_position: RVec3,
        contact_normal: Vec3,
        contact_velocity: Vec3,
        _contact_material: &PhysicsMaterialRef,
        _character_velocity: Vec3,
        new_character_velocity: &mut Vec3,
    ) {
        // Ignore callbacks for other characters than the player
        if character.get_id() != self.player {
            return;
        }

        // Don't allow the player to slide down static not-too-steep surfaces when not actively moving and when not on a
        // moving platform
        if !self.shared().allow_sliding
            && contact_velocity.is_near_zero(1.0e-12)
            && !character.is_slope_too_steep(contact_normal)
        {
            *new_character_velocity = Vec3::zero();
        }
    }
}

impl CharacterVirtualTest {
    fn character(&self) -> &CharacterVirtual {
        self.character.as_ref().expect("initialize made it")
    }

    fn listener(&self) -> &Listener {
        self.listener.as_ref().expect("initialize made it")
    }

    fn handle_input(&mut self, context: &SampleContext, delta_time: f32) {
        let system = &context.system;
        let (base, configuration) = (&self.base, &self.configuration);
        let listener = self.listener.as_ref().expect("initialize made it");
        let character = self.character.as_mut().expect("initialize made it");

        let player_controls_horizontal_velocity = base.control_movement_during_jump.0 || character.is_supported();
        if player_controls_horizontal_velocity {
            // Smooth the player input
            let speed = base.character_speed.0;
            self.desired_velocity = if configuration.enable_character_inertia {
                0.25 * base.control_input * speed + 0.75 * self.desired_velocity
            } else {
                base.control_input * speed
            };

            // True if the player intended to move
            listener.shared().allow_sliding = !base.control_input.is_near_zero(1.0e-12);
        } else {
            // While in air we allow sliding
            listener.shared().allow_sliding = true;
        }

        // Update the character rotation and its up vector to match the up vector set by the user settings
        let up_x = degrees_to_radians(configuration.up_rotation_x);
        let up_z = degrees_to_radians(configuration.up_rotation_z);
        let up_rotation = Quat::euler_angles(Vec3::new(up_x, 0.0, up_z));
        character.set_up(up_rotation.rotate_axis_y());
        character.set_rotation(system, up_rotation);

        // A cheaper way to update the character's ground velocity, the platforms that the character is standing on may
        // have changed velocity
        character.update_ground_velocity(system);

        // Determine new basic velocity
        let up = character.get_up();
        let current_vertical_velocity = character.get_linear_velocity().dot(up) * up;
        let ground_velocity = character.get_ground_velocity();
        let mut new_velocity;
        let moving_towards_ground = (current_vertical_velocity.get_y() - ground_velocity.get_y()) < 0.1;
        if character.get_ground_state() == EGroundState::OnGround // If on ground
            && if configuration.enable_character_inertia {
                moving_towards_ground // Inertia enabled: And not moving away from ground
            } else {
                // Inertia disabled: And not on a slope that is too steep
                !character.is_slope_too_steep(character.get_ground_normal())
            }
        {
            // Assume velocity of ground when on ground
            new_velocity = ground_velocity;

            // Jump
            if base.jump && moving_towards_ground {
                new_velocity += base.jump_speed.0 * up;
            }
        } else {
            new_velocity = current_vertical_velocity;
        }

        // Gravity
        new_velocity += (up_rotation * system.get_gravity()) * delta_time;

        if player_controls_horizontal_velocity {
            // Player input
            new_velocity += up_rotation * self.desired_velocity;
        } else {
            // Preserve horizontal velocity
            new_velocity += character.get_linear_velocity() - current_vertical_velocity;
        }

        character.set_linear_velocity(new_velocity);

        // Stance switch
        if base.switch_stance {
            let stances = base.stances();
            let standing = character.get_shape().ptr_eq(&stances.standing);
            let shape = if standing { &stances.crouching } else { &stances.standing };
            let broad_phase_layer = system.get_default_broad_phase_layer_filter(layers::MOVING);
            let object_layer = system.get_default_layer_filter(layers::MOVING);
            let filters = CharacterFilters {
                broad_phase_layer: &broad_phase_layer,
                object_layer: &object_layer,
                ..Default::default()
            };
            if character.set_shape(system, shape, 1.5 * system.get_physics_settings().penetration_slop, &filters) {
                let inner = if standing { &stances.inner_crouching } else { &stances.inner_standing };
                character.set_inner_body_shape(system, inner);
            }
        }
    }
}

impl Sample for CharacterVirtualTest {
    fn initialize(&mut self, context: &mut SampleContext) -> std::result::Result<(), Error> {
        self.base.initialize(context)?;

        // Create 'player' character
        let configuration = &self.configuration;
        let settings = CharacterVirtualSettings {
            base: CharacterBaseSettings {
                max_slope_angle: degrees_to_radians(configuration.max_slope_angle),
                shape: Some(self.base.stances().standing.clone()),
                supporting_volume: supporting_volume(),
                enhanced_internal_edge_removal: configuration.enhanced_internal_edge_removal,
                ..Default::default()
            },
            max_strength: configuration.max_strength,
            back_face_mode: [EBackFaceMode::IgnoreBackFaces, EBackFaceMode::CollideWithBackFaces]
                [configuration.back_face_mode],
            character_padding: configuration.character_padding,
            penetration_recovery_speed: configuration.penetration_recovery_speed,
            predictive_contact_distance: configuration.predictive_contact_distance,
            inner_body_shape: configuration.create_inner_body.then(|| self.base.stances().inner_standing.clone()),
            inner_body_layer: layers::MOVING,
            ..Default::default()
        };
        let mut character = CharacterVirtual::new(&settings, RVec3::zero(), Quat::identity(), 0, &context.system)?;
        character.set_character_vs_character_collision(Some(self.base.character_vs_character.clone()));
        self.base.character_vs_character.add(character.get_handle().clone());

        // Install contact listener for all characters
        let listener = Arc::new(Listener {
            renderer: context.renderer.clone(),
            player: character.get_id(),
            sensor_body: self.base.sensor_body,
            conveyor_belt_body: self.base.conveyor_belt_body,
            ramp_blocks: self.base.ramp_blocks.clone(),
            shared: Mutex::default(),
        });
        for other in
            [&mut self.base.animated_character_virtual, &mut self.base.animated_character_virtual_with_inner_body]
                .into_iter()
                .flatten()
        {
            other.set_listener(Some(listener.clone()));
        }
        character.set_listener(Some(listener.clone()));
        self.character = Some(character);
        self.listener = Some(listener);

        // Draw labels on ramp blocks
        let yes_no = |yes: bool| if yes { "True" } else { "False" };
        for (i, &block) in self.base.ramp_blocks.iter().enumerate() {
            let label = format!("PushesPlayer: {}\nPushable: {}", yes_no(i & 1 != 0), yes_no(i & 2 != 0));
            context.set_body_label(block, label);
        }
        Ok(())
    }

    fn process_input(&mut self, _context: &mut SampleContext, params: &InputParams) {
        self.base.process_input(params);
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        {
            let mut shared = self.listener().shared();
            shared.player_can_push_other_characters = self.configuration.player_can_push_other_characters;
            shared.other_characters_can_push_player = self.configuration.other_characters_can_push_player;
        }
        let position = self.character().get_position();
        self.base.pre_physics_update(context, params, position);
        self.handle_input(context, params.delta_time);

        // Draw character pre update (the sim is also drawn pre update)
        let character = self.character.as_mut().expect("initialize made it");
        let com = character.get_center_of_mass_transform();
        let world_transform = character.get_world_transform();
        draw_character_shape(context, character.get_shape(), com);
        draw_padded_character(context, character.get_shape(), character.get_character_padding(), com);

        // Remember old position
        let old_position = character.get_position();

        // Settings for our update function
        let mut update_settings = ExtendedUpdateSettings::default();
        let up = character.get_up();
        update_settings.stick_to_floor_step_down = if self.configuration.enable_stick_to_floor {
            -up * update_settings.stick_to_floor_step_down.length()
        } else {
            Vec3::zero()
        };
        update_settings.walk_stairs_step_up = if self.configuration.enable_walk_stairs {
            up * update_settings.walk_stairs_step_up.length()
        } else {
            Vec3::zero()
        };

        // Update the character position
        let system = &context.system;
        let broad_phase_layer = system.get_default_broad_phase_layer_filter(layers::MOVING);
        let object_layer = system.get_default_layer_filter(layers::MOVING);
        let filters = CharacterFilters {
            broad_phase_layer: &broad_phase_layer,
            object_layer: &object_layer,
            ..Default::default()
        };
        let gravity = -up * system.get_gravity().length();
        character.set_debug_renderer(Some(context.renderer.clone()), params.draw_switches);
        character.extended_update(system, params.delta_time, gravity, &update_settings, &filters);

        if cfg!(debug_assertions) {
            // Our contact list is in sync with that of the character. A compound shape can be non convex, so we may
            // detect more contacts than the character reports: it only reports the ones that it slides along.
            let shared = self.listener.as_ref().expect("initialize made it").shared();
            let mut num_contacts = 0;
            for c in character.get_active_contacts().iter().filter(|c| c.had_collision) {
                debug_assert!(shared.active_contacts.contains(&c.key));
                num_contacts += 1;
            }
            if self.base.shape_type == 3
            /* Compound */
            {
                debug_assert!(num_contacts >= shared.active_contacts.len());
            } else {
                debug_assert!(num_contacts == shared.active_contacts.len());
            }
        }

        // Calculate effective velocity
        let velocity = Vec3::from(character.get_position() - old_position) / params.delta_time;

        // Draw state of character
        let character = self.character();
        self.base.draw_character_state(context, character.base(), world_transform, velocity);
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
        let c = &mut self.configuration;
        let slider = |value, min, max, step| Value::Float { value, min, max, step };
        let setting = |name: &str, value, restart| Setting { name: name.into(), value, restart };
        let mut settings = self.base.settings();
        // The shape type is the first of the configuration, which follows the movement
        let shape_type = settings.pop();
        settings.extend([
            setting("Enable Character Inertia", Value::Bool(&mut c.enable_character_inertia), false),
            setting(
                "Player Can Push Other Virtual Characters",
                Value::Bool(&mut c.player_can_push_other_characters),
                false,
            ),
            setting(
                "Other Virtual Characters Can Push Player",
                Value::Bool(&mut c.other_characters_can_push_player),
                false,
            ),
        ]);
        settings.extend(shape_type);
        settings.extend([
            setting(
                "Back Face Mode",
                Value::Choice { value: &mut c.back_face_mode, names: &["Ignore", "Collide"] },
                true,
            ),
            setting("Up Rotation X (degrees)", slider(&mut c.up_rotation_x, -90.0, 90.0, 1.0), false),
            setting("Up Rotation Z (degrees)", slider(&mut c.up_rotation_z, -90.0, 90.0, 1.0), false),
            setting("Max Slope Angle (degrees)", slider(&mut c.max_slope_angle, 0.0, 90.0, 1.0), true),
            setting("Max Strength (N)", slider(&mut c.max_strength, 0.0, 500.0, 1.0), true),
            setting("Character Padding", slider(&mut c.character_padding, 0.01, 0.5, 0.01), true),
            setting("Penetration Recovery Speed", slider(&mut c.penetration_recovery_speed, 0.0, 1.0, 0.05), true),
            setting("Predictive Contact Distance", slider(&mut c.predictive_contact_distance, 0.01, 1.0, 0.01), true),
            setting("Enable Walk Stairs", Value::Bool(&mut c.enable_walk_stairs), false),
            setting("Enable Stick To Floor", Value::Bool(&mut c.enable_stick_to_floor), false),
            setting("Enhanced Internal Edge Removal", Value::Bool(&mut c.enhanced_internal_edge_removal), true),
            setting("Create Inner Body", Value::Bool(&mut c.create_inner_body), true),
        ]);
        settings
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
        self.character().get_shape().ptr_eq(&self.base.stances().standing).save_binary_state(stream)?;
        let shared = self.listener().shared();
        shared.allow_sliding.save_binary_state(stream)?;
        self.desired_velocity.save_binary_state(stream)?;
        shared.active_contacts.save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let character = self.character.as_mut().expect("initialize made it");
        character.restore_state(stream)?;
        let stances = self.base.stances();
        let mut standing = character.get_shape().ptr_eq(&stances.standing);
        standing.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        let shape = if standing { &stances.standing } else { &stances.crouching };
        character.set_shape(&context.system, shape, f32::MAX, &CharacterFilters::default());
        let inner = if standing { &stances.inner_standing } else { &stances.inner_crouching };
        character.set_inner_body_shape(&context.system, inner);

        let listener = self.listener.as_ref().expect("initialize made it");
        let mut shared = listener.shared();
        let stream = &mut StreamIn::without_factory(stream);
        shared.allow_sliding.restore_binary_state(stream)?;
        self.desired_velocity.restore_binary_state(stream)?;
        shared.active_contacts.restore_binary_state(stream)
    }
}
