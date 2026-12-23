// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `CharacterVirtualTests`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::common::{Approx, assert_approx};
use crate::logging_character_contact_listener::{EType, LoggingCharacterContactListener};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::{IndexedTriangle, Plane, Triangle};
use rustyjolt_math::{Float3, JPH_PI, Quat, RMat44, RVec3, Real, Vec3, cos, degrees_to_radians, sin, tan};
use rustyjolt_physics::*;
use std::ops::Deref;
use std::sync::{Arc, Mutex};

/// The listener of a `Character` of C++: it logs, and stops the sliding of a character that does not want to move.
#[derive(Default)]
struct Listener {
    log: LoggingCharacterContactListener,
    horizontal_speed: Mutex<Vec3>,
}

impl Deref for Listener {
    type Target = LoggingCharacterContactListener;

    fn deref(&self) -> &Self::Target {
        &self.log
    }
}

impl CharacterContactListener for Listener {
    fn on_contact_validate(&self, character: &CharacterVirtual, contact: &CharacterContact) -> bool {
        self.log.on_contact_validate(character, contact)
    }

    fn on_character_contact_validate(&self, character: &CharacterVirtual, contact: &CharacterContact) -> bool {
        self.log.on_character_contact_validate(character, contact)
    }

    fn on_contact_added(&self, ch: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        self.log.on_contact_added(ch, c, s);
    }

    fn on_contact_persisted(&self, ch: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        self.log.on_contact_persisted(ch, c, s);
    }

    fn on_contact_removed(&self, character: &CharacterVirtual, body: BodyID, sub_shape: SubShapeID) {
        self.log.on_contact_removed(character, body, sub_shape);
    }

    fn on_character_contact_added(
        &self,
        ch: &CharacterVirtual,
        c: &CharacterContact,
        s: &mut CharacterContactSettings,
    ) {
        self.log.on_character_contact_added(ch, c, s);
    }

    fn on_character_contact_persisted(
        &self,
        ch: &CharacterVirtual,
        c: &CharacterContact,
        s: &mut CharacterContactSettings,
    ) {
        self.log.on_character_contact_persisted(ch, c, s);
    }

    fn on_character_contact_removed(&self, ch: &CharacterVirtual, other: CharacterID, sub_shape: SubShapeID) {
        self.log.on_character_contact_removed(ch, other, sub_shape);
    }

    fn on_contact_solve(
        &self,
        character: &CharacterVirtual,
        _: BodyID,
        _: SubShapeID,
        _: RVec3,
        contact_normal: Vec3,
        contact_velocity: Vec3,
        _: &PhysicsMaterialRef,
        _: Vec3,
        new_character_velocity: &mut Vec3,
    ) {
        // Don't allow sliding if the character doesn't want to move
        if self.horizontal_speed.lock().unwrap().is_near_zero(1.0e-12)
            && contact_velocity.is_near_zero(1.0e-12)
            && !character.is_slope_too_steep(contact_normal)
        {
            *new_character_velocity = Vec3::zero();
        }
    }
}

/// The class `Character` of C++.
struct Character<'a> {
    context: &'a PhysicsTestContext,
    initial_position: RVec3,
    height_standing: f32,
    radius_standing: f32,
    settings: CharacterVirtualSettings,
    update_settings: ExtendedUpdateSettings,
    /// Character movement settings (update to control the movement of the character).
    horizontal_speed: Vec3,
    /// The character jumps when it is not 0, and it goes back to 0.
    jump_speed: f32,
    character: Option<CharacterVirtual>,
    character_vs_character: Arc<CharacterVsCharacterCollisionSimple>,
    effective_velocity: Vec3,
    listener: Arc<Listener>,
}

impl<'a> Character<'a> {
    fn new(context: &'a PhysicsTestContext) -> Self {
        Self {
            context,
            initial_position: RVec3::zero(),
            height_standing: 1.35,
            radius_standing: 0.3,
            settings: CharacterVirtualSettings::default(),
            update_settings: ExtendedUpdateSettings::default(),
            horizontal_speed: Vec3::zero(),
            jump_speed: 0.0,
            character: None,
            character_vs_character: Arc::default(),
            effective_velocity: Vec3::zero(),
            listener: Arc::default(),
        }
    }

    fn create(&mut self) {
        let capsule = CapsuleShape::new(0.5 * self.height_standing, self.radius_standing, None).unwrap();
        let offset = Vec3::new(0.0, 0.5 * self.height_standing + self.radius_standing, 0.0);
        let shape = RotatedTranslatedShape::new(offset, Quat::identity(), capsule.into()).unwrap();
        self.settings.base.shape = Some(shape.into());

        // Accept contacts that touch the lower sphere of the capsule
        self.settings.base.supporting_volume = Plane::new(Vec3::axis_y(), -self.height_standing);

        let system = &self.context.system;
        let mut character =
            CharacterVirtual::new(&self.settings, self.initial_position, Quat::identity(), 0, system).unwrap();
        character.set_listener(Some(self.listener.clone()));
        character.set_character_vs_character_collision(Some(self.character_vs_character.clone()));
        self.character = Some(character);
    }

    fn character(&self) -> &CharacterVirtual {
        self.character.as_ref().unwrap()
    }

    fn character_mut(&mut self) -> &mut CharacterVirtual {
        self.character.as_mut().unwrap()
    }

    fn ground_state(&self) -> EGroundState {
        self.character().get_ground_state()
    }

    fn position(&self) -> RVec3 {
        self.character().get_position()
    }

    /// Step the character and the world.
    fn step(&mut self) {
        let context = self.context;
        context.simulate_single_step();

        // Determine new basic velocity
        let (horizontal_speed, jump_speed) = (self.horizontal_speed, self.jump_speed);
        let character = self.character.as_mut().unwrap();
        let current_vertical_velocity = Vec3::new(0.0, character.get_linear_velocity().get_y(), 0.0);
        let ground_velocity = character.get_ground_velocity();
        let mut new_velocity;
        if character.get_ground_state() == EGroundState::OnGround
            && (current_vertical_velocity.get_y() - ground_velocity.get_y()) < 0.1
        {
            // Assume velocity of ground when on ground, and jump
            new_velocity = ground_velocity;
            new_velocity += Vec3::new(0.0, jump_speed, 0.0);
            self.jump_speed = 0.0;
        } else {
            new_velocity = current_vertical_velocity;
        }

        let system = &context.system;
        let delta_time = context.delta_time;
        new_velocity += system.get_gravity() * delta_time;

        // Player input
        new_velocity += horizontal_speed;

        character.set_linear_velocity(new_velocity);

        let start_pos = character.get_position();

        *self.listener.horizontal_speed.lock().unwrap() = horizontal_speed;
        let broad_phase_layer = system.get_default_broad_phase_layer_filter(layers::MOVING);
        let object_layer = system.get_default_layer_filter(layers::MOVING);
        let filters = CharacterFilters {
            broad_phase_layer: &broad_phase_layer,
            object_layer: &object_layer,
            ..Default::default()
        };
        character.extended_update(system, delta_time, system.get_gravity(), &self.update_settings, &filters);

        self.effective_velocity = Vec3::from(character.get_position() - start_pos) / delta_time;
    }

    /// Simulate a longer period of time.
    fn simulate(&mut self, time: f32) {
        for _ in 0..(time / self.context.delta_time).round() as u32 {
            self.step();
        }
    }

    fn num_contacts(&self) -> usize {
        self.character().get_active_contacts().len()
    }

    fn has_collided_with(&self, body: BodyID) -> bool {
        self.character().has_collided_with(body)
    }

    fn radius_and_padding(&self) -> f32 {
        self.radius_standing + self.settings.character_padding
    }
}

/// `CreateBox` of C++ with its default arguments.
fn create_box(
    c: &PhysicsTestContext,
    position: RVec3,
    rotation: Quat,
    motion_type: EMotionType,
    layer: ObjectLayer,
    half_extent: Vec3,
) -> BodyID {
    let quality = EMotionQuality::Discrete;
    c.create_box(position, rotation, motion_type, quality, layer, half_extent, EActivation::Activate)
}

fn create_static_box(c: &PhysicsTestContext, position: RVec3, rotation: Quat, half_extent: Vec3) -> BodyID {
    create_box(c, position, rotation, EMotionType::Static, layers::NON_MOVING, half_extent)
}

fn static_body(c: &PhysicsTestContext, shape: impl Into<Shape>, position: RVec3, rotation: Quat) -> BodyID {
    let settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Static, layers::NON_MOVING);
    c.create_body(&settings, EActivation::DontActivate)
}

// CPP: CharacterVirtualTests::TestFallingAndJumping
#[test]
fn falling_and_jumping() {
    let c = PhysicsTestContext::default();
    c.create_floor();

    let mut character = Character::new(&c);
    character.initial_position = RVec3::new(0.0, 2.0, 0.0);
    character.create();

    // After 1 step we should still be in air
    character.step();
    assert_eq!(character.ground_state(), EGroundState::InAir);

    // After some time we should be on the floor
    character.simulate(1.0);
    assert_eq!(character.ground_state(), EGroundState::OnGround);
    assert_approx!(character.position(), RVec3::zero());
    assert_approx!(character.effective_velocity, Vec3::zero());

    // Jump
    character.jump_speed = 1.0;
    character.step();
    let velocity = Vec3::new(0.0, 1.0 + c.delta_time * c.system.get_gravity().get_y(), 0.0);
    assert_approx!(character.position(), RVec3::from(velocity * c.delta_time));
    assert_approx!(character.effective_velocity, velocity);
    assert_eq!(character.ground_state(), EGroundState::InAir);

    // After some time we should be on the floor again
    character.simulate(1.0);
    assert_eq!(character.ground_state(), EGroundState::OnGround);
    assert_approx!(character.position(), RVec3::zero());
    assert_approx!(character.effective_velocity, Vec3::zero());
}

// CPP: CharacterVirtualTests::TestMovingOnSlope
#[test]
fn moving_on_slope() {
    const FLOOR_HALF_HEIGHT: f32 = 1.0;
    const MOVEMENT_TIME: f32 = 1.5;

    // Iterate various slope angles
    let mut slope_angle = degrees_to_radians(5.0);
    while slope_angle < degrees_to_radians(85.0) {
        let c = PhysicsTestContext::default();
        let slope_rotation = Quat::rotation(Vec3::axis_z(), slope_angle);
        create_static_box(&c, RVec3::zero(), slope_rotation, Vec3::new(100.0, FLOOR_HALF_HEIGHT, 100.0));

        // Create character so that it is touching the slope
        let mut character = Character::new(&c);
        let radius_and_padding = character.radius_and_padding();
        let height = (radius_and_padding + FLOOR_HALF_HEIGHT) / cos(slope_angle) - radius_and_padding;
        character.initial_position = RVec3::new(0.0, Real::from(height), 0.0);
        character.create();

        // Determine if the slope is too steep for the character
        let too_steep = slope_angle > character.settings.base.max_slope_angle;
        let expected_ground_state = if too_steep { EGroundState::OnSteepGround } else { EGroundState::OnGround };

        let gravity = c.system.get_gravity();
        let time_step = c.delta_time;
        let slope_normal = slope_rotation.rotate_axis_y();

        // Calculate expected position after 1 time step
        let mut position_after_1_step = character.initial_position;
        if too_steep {
            // Apply 1 frame of gravity and cancel movement in the slope normal direction
            let mut velocity = gravity * time_step;
            velocity -= velocity.dot(slope_normal) * slope_normal;
            position_after_1_step += velocity * time_step;
        }

        // After 1 step we should be on the slope
        character.step();
        assert_eq!(character.ground_state(), expected_ground_state);
        assert_approx!(character.position(), position_after_1_step, 1.0e-5);

        // Cancel any velocity to make the calculation below easier
        character.character_mut().set_linear_velocity(Vec3::zero());

        let start_pos = character.position();

        // Start moving in X direction
        character.horizontal_speed = Vec3::new(2.0, 0.0, 0.0);
        character.simulate(MOVEMENT_TIME);
        assert_eq!(character.ground_state(), expected_ground_state);

        // Calculate resulting translation
        let translation = Vec3::from(character.position() - start_pos);

        // Calculate expected translation
        let mut expected_translation = Vec3::zero();
        if too_steep {
            // If too steep, we're just falling. Integrate using an Euler integrator.
            let mut velocity = Vec3::zero();
            for _ in 0..(MOVEMENT_TIME / time_step).round() as u32 {
                velocity += gravity * time_step;
                expected_translation += velocity * time_step;
            }
        } else {
            // Every frame we apply 1 delta time * gravity which gets reset on the next update
            expected_translation = (character.horizontal_speed + gravity * time_step) * MOVEMENT_TIME;
        }

        // Cancel movement in slope direction
        expected_translation -= expected_translation.dot(slope_normal) * slope_normal;

        assert_approx!(translation, expected_translation, 1.0e-4);
        slope_angle += degrees_to_radians(10.0);
    }
}

// CPP: CharacterVirtualTests::TestStickToFloor
#[test]
fn stick_to_floor() {
    const FLOOR_HALF_HEIGHT: f32 = 1.0;
    const MOVEMENT_TIME: f32 = 1.5;
    let slope_angle = degrees_to_radians(45.0);

    for stick_to_floor in [true, false] {
        // Create sloped floor
        let c = PhysicsTestContext::default();
        let slope_rotation = Quat::rotation(Vec3::axis_z(), slope_angle);
        let half_extent = Vec3::new(100.0, FLOOR_HALF_HEIGHT, 100.0);
        let floor = create_static_box(&c, RVec3::zero(), slope_rotation, half_extent);

        // Create character so that it is touching the slope
        let mut character = Character::new(&c);
        let radius_and_padding = character.radius_and_padding();
        let height = (radius_and_padding + FLOOR_HALF_HEIGHT) / cos(slope_angle) - radius_and_padding;
        character.initial_position = RVec3::new(0.0, Real::from(height), 0.0);
        character.update_settings.stick_to_floor_step_down =
            if stick_to_floor { Vec3::new(0.0, -0.5, 0.0) } else { Vec3::zero() };
        character.create();
        let id = character.character().get_id();
        let listener = character.listener.clone();

        // After 1 step we should be on the slope
        character.step();
        assert_eq!(character.ground_state(), EGroundState::OnGround);
        assert_eq!(listener.get_entry_count(), 2);
        assert!(listener.contains(EType::ValidateBody, id, floor));
        assert!(listener.contains(EType::AddBody, id, floor));
        listener.clear();

        // Cancel any velocity to make the calculation below easier
        character.character_mut().set_linear_velocity(Vec3::zero());

        let start_pos = character.position();

        let time_step = c.delta_time;
        let num_steps = (MOVEMENT_TIME / time_step).round() as u32;

        for _ in 0..num_steps {
            // Start moving down the slope at a speed high enough so that gravity will not keep us on the floor
            character.horizontal_speed = Vec3::new(-10.0, 0.0, 0.0);
            character.step();

            if stick_to_floor {
                // Should stick to floor
                assert_eq!(character.ground_state(), EGroundState::OnGround);

                // Should have received callbacks
                assert_eq!(listener.get_entry_count(), 2);
                assert!(listener.contains(EType::ValidateBody, id, floor));
                assert!(listener.contains(EType::PersistBody, id, floor));
                listener.clear();
            } else {
                // Should be off ground
                assert_eq!(character.ground_state(), EGroundState::InAir);

                // Remove callbacks
                assert_eq!(listener.get_entry_count(), 1);
                assert!(listener.contains(EType::RemoveBody, id, floor));
            }
        }

        // Calculate resulting translation
        let translation = Vec3::from(character.position() - start_pos);

        // Calculate expected translation
        let mut expected_translation;
        if stick_to_floor {
            // We should stick to the floor, so the vertical translation follows the slope perfectly
            expected_translation = character.horizontal_speed * MOVEMENT_TIME;
            expected_translation.set_y(expected_translation.get_x() * tan(slope_angle));
        } else {
            // If too steep, we're just falling. Integrate using an Euler integrator.
            let mut velocity = character.horizontal_speed;
            expected_translation = Vec3::zero();
            let gravity = c.system.get_gravity();
            for _ in 0..num_steps {
                velocity += gravity * time_step;
                expected_translation += velocity * time_step;
            }
        }

        assert_approx!(translation, expected_translation, 1.0e-4);
    }
}

/// Tests that a character gets projected onto another character when `stick_to_floor` is called.
// CPP: CharacterVirtualTests::TestStickToFloorCharacter
#[test]
fn stick_to_floor_character() {
    let ctx = PhysicsTestContext::default();

    const RADIUS: f32 = 0.3;
    const HALF_HEIGHT: f32 = 0.6;
    const HEIGHT: f32 = 2.0 * (HALF_HEIGHT + RADIUS);
    let mut s = CharacterVirtualSettings::default();
    let capsule = CapsuleShape::new(HALF_HEIGHT, RADIUS, None).unwrap();
    let offset = Vec3::new(0.0, 0.5 * HEIGHT, 0.0);
    s.base.shape = Some(RotatedTranslatedShape::new(offset, Quat::identity(), capsule.into()).unwrap().into());
    s.base.supporting_volume = Plane::new(Vec3::axis_y(), -RADIUS);
    let cvc = Arc::new(CharacterVsCharacterCollisionSimple::default());
    let new = |s: &CharacterVirtualSettings, position| {
        CharacterVirtual::new(s, position, Quat::identity(), 0, &ctx.system).unwrap()
    };
    let y = Real::from(HEIGHT + 2.0 * s.character_padding + 0.05);
    let a = new(&s, RVec3::new(0.0, y, 0.0)); // 5 cm above B's head
    s.id = CharacterID::next_character_id();
    let b = new(&s, RVec3::zero()); // Below A
    s.id = CharacterID::next_character_id();
    let c = new(&s, RVec3::new(Real::from(0.61_f32), y, 0.0)); // 1 cm beside A, should not affect A
    let mut characters = [a, b, c];
    for ch in &mut characters {
        cvc.add(ch.get_handle().clone());
        ch.set_character_vs_character_collision(Some(cvc.clone()));
        ch.set_listener(Some(Arc::new(LoggingCharacterContactListener::default())));
    }

    let [a, ..] = &mut characters;
    a.stick_to_floor(&ctx.system, Vec3::new(0.0, -0.5, 0.0), &CharacterFilters::default());

    let expected = RVec3::new(0.0, Real::from(HEIGHT + 2.0 * s.character_padding), 0.0);
    assert_approx!(a.get_position(), expected, 1.0e-6);
}

// CPP: CharacterVirtualTests::TestWalkStairs
#[test]
fn walk_stairs() {
    const STEP_HEIGHT: f32 = 0.3;
    const NUM_STEPS: u32 = 10;

    // Create stairs from triangles
    let mut triangles = Vec::new();
    for i in 0..NUM_STEPS {
        // Start of step
        let base = Vec3::new(0.0, STEP_HEIGHT * i as f32, STEP_HEIGHT * i as f32);

        // Left side
        let b1 = base + Vec3::new(2.0, 0.0, 0.0);
        let s1 = b1 + Vec3::new(0.0, STEP_HEIGHT, 0.0);
        let p1 = s1 + Vec3::new(0.0, 0.0, STEP_HEIGHT);

        // Right side
        let width = Vec3::new(-4.0, 0.0, 0.0);
        let b2 = b1 + width;
        let s2 = s1 + width;
        let p2 = p1 + width;

        for [v1, v2, v3] in [[s1, b1, s2], [b1, b2, s2], [s1, p2, p1], [s1, s2, p2]] {
            triangles.push(Triangle::new(v1, v2, v3, 0, 0));
        }
    }

    let mesh = MeshShapeSettings::new(&triangles, Vec::new()).create().unwrap();

    // Stair stepping is very delta time sensitive, so test various update frequencies
    for frequency in [60.0_f32, 120.0, 240.0, 360.0] {
        let time_step = 1.0 / frequency;

        let c = PhysicsTestContext::new(time_step, 1);
        c.create_floor();
        static_body(&c, mesh.clone(), RVec3::zero(), Quat::identity());

        // Create character so that it is touching the slope
        let mut character = Character::new(&c);
        character.initial_position = RVec3::new(0.0, 0.0, -2.0); // Start in front of the stairs
        character.update_settings.walk_stairs_step_up = Vec3::zero(); // No stair walking
        character.create();

        // Start moving towards the stairs
        character.horizontal_speed = Vec3::new(0.0, 0.0, 4.0);
        character.simulate(1.0);

        // We should have gotten stuck at the start of the stairs (can't move up)
        assert_eq!(character.ground_state(), EGroundState::OnGround);
        let radius_and_padding = character.radius_and_padding();
        assert_approx!(character.position(), RVec3::new(0.0, 0.0, Real::from(-radius_and_padding)), 1.1e-2);

        // Enable stair walking
        character.update_settings.walk_stairs_step_up = Vec3::new(0.0, 0.4, 0.0);

        // Calculate time it should take to move up the stairs at constant speed
        let movement_time = (NUM_STEPS as f32 * STEP_HEIGHT + radius_and_padding) / character.horizontal_speed.get_z();
        // In practice there is a bit of slowdown while stair stepping, so add a bit of slack
        let max_steps = (1.5 * (movement_time / time_step).round()) as u32;

        // Step until we reach the top of the stairs
        let mut last_position = character.position();
        let mut reached_goal = false;
        let goal = NUM_STEPS as f32 * STEP_HEIGHT;
        for _ in 0..max_steps {
            character.step();

            // We should always be on the floor during stair stepping
            assert_eq!(character.ground_state(), EGroundState::OnGround);

            // Check position progression
            let position = character.position();
            assert!(position.get_x().abs() <= 1.0e-6, "{position:?}"); // No movement in X
            assert!(position.get_z() > last_position.get_z()); // Always moving forward
            assert!(position.get_z() < Real::from(goal)); // No movement beyond stairs
            if position.get_y() > Real::from(goal - 1.0e-3) {
                reached_goal = true;
                break;
            }

            last_position = position;
        }
        assert!(reached_goal);
    }
}

// CPP: CharacterVirtualTests::TestRotatingPlatform
#[test]
fn rotating_platform() {
    const FLOOR_HALF_HEIGHT: f32 = 1.0;
    const FLOOR_HALF_WIDTH: f32 = 10.0;
    const CHARACTER_POSITION: f32 = 0.9 * FLOOR_HALF_WIDTH;
    const ANGULAR_VELOCITY: f32 = 2.0 * JPH_PI;

    let c = PhysicsTestContext::default();

    let half_extent = Vec3::new(FLOOR_HALF_WIDTH, FLOOR_HALF_HEIGHT, FLOOR_HALF_WIDTH);
    let platform = create_box(&c, RVec3::zero(), Quat::identity(), EMotionType::Kinematic, layers::MOVING, half_extent);
    c.step(platform, |b| b.set_allow_sleeping(false));

    // Create character so that it is touching the box
    let mut character = Character::new(&c);
    character.initial_position = RVec3::new(Real::from(CHARACTER_POSITION), Real::from(FLOOR_HALF_HEIGHT), 0.0);
    character.create();

    // Step to ensure the character is on the box
    character.step();
    assert_eq!(character.ground_state(), EGroundState::OnGround);

    // Set the box to rotate a full circle per second
    c.step(platform, |b| b.set_angular_velocity(Vec3::new(0.0, ANGULAR_VELOCITY, 0.0)));

    // Rotate and check that character stays on the box
    for t in 0..60 {
        character.step();
        assert_eq!(character.ground_state(), EGroundState::OnGround);

        // The ground velocity is updated at the end of the step, so the character is 1 step behind the platform
        let rotation = Quat::rotation(Vec3::axis_y(), t as f32 * c.delta_time * ANGULAR_VELOCITY);
        let expected_position = RMat44::rotation(rotation) * character.initial_position;
        assert_approx!(character.position(), expected_position, 1.0e-4);
    }
}

// CPP: CharacterVirtualTests::TestMovingPlatformUp
#[test]
fn moving_platform_up() {
    const FLOOR_HALF_HEIGHT: f32 = 1.0;
    const FLOOR_HALF_WIDTH: f32 = 10.0;
    const LINEAR_VELOCITY: f32 = 0.5;

    let c = PhysicsTestContext::default();

    let half_extent = Vec3::new(FLOOR_HALF_WIDTH, FLOOR_HALF_HEIGHT, FLOOR_HALF_WIDTH);
    let platform = create_box(&c, RVec3::zero(), Quat::identity(), EMotionType::Kinematic, layers::MOVING, half_extent);
    c.step(platform, |b| b.set_allow_sleeping(false));

    // Create character so that it is touching the box
    let mut character = Character::new(&c);
    character.initial_position = RVec3::new(0.0, Real::from(FLOOR_HALF_HEIGHT), 0.0);
    character.create();

    // Step to ensure the character is on the box
    character.step();
    assert_eq!(character.ground_state(), EGroundState::OnGround);

    let velocity = |v: f32| c.step(platform, |b| b.set_linear_velocity(Vec3::new(0.0, v, 0.0)));
    let follow = |character: &mut Character| {
        for _ in 0..60 {
            character.step();
            assert_eq!(character.ground_state(), EGroundState::OnGround);
            let box_position = c.read(platform, |b| b.get_position());
            let expected_position = box_position + Vec3::from(character.initial_position);
            assert_approx!(character.position(), expected_position, 1.0e-2);
        }
    };

    // Set the box to move up
    velocity(LINEAR_VELOCITY);
    follow(&mut character);

    // Stop box
    velocity(0.0);
    character.simulate(0.5);

    // Set the box to move down
    velocity(-LINEAR_VELOCITY);
    follow(&mut character);
}

// CPP: CharacterVirtualTests::TestContactPointLimit
#[test]
fn contact_point_limit() {
    let ctx = PhysicsTestContext::default();
    let floor = ctx.create_floor();

    // Create character at the origin
    let mut character = Character::new(&ctx);
    character.initial_position = RVec3::new(0.0, 1.0, 0.0);
    character.update_settings.stick_to_floor_step_down = Vec3::zero();
    character.update_settings.walk_stairs_step_up = Vec3::zero();
    character.create();

    // Radius including padding
    let character_radius = character.radius_and_padding();

    // Create a half cylinder with caps for testing contact point limit
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let mut add = |a: u32, b: u32, c: u32| triangles.push(IndexedTriangle::new(a, b, c, 0, 0));

    // The half cylinder
    const POS_SEGMENTS: u32 = 2;
    const ANGLE_SEGMENTS: u32 = 768;
    const CYLINDER_LENGTH: f32 = 2.0;
    for pos in 0..POS_SEGMENTS {
        for angle in 0..ANGLE_SEGMENTS {
            let start = vertices.len() as u32;

            let radius = character_radius + 0.01;
            let angle_rad = (-0.5 + angle as f32 / ANGLE_SEGMENTS as f32) * JPH_PI;
            let (s, c) = (sin(angle_rad), cos(angle_rad));
            let x = CYLINDER_LENGTH * (-0.5 + pos as f32 / (POS_SEGMENTS - 1) as f32);
            let y = if angle == 0 || angle == ANGLE_SEGMENTS - 1 { 0.5 } else { (1.0 - c) * radius };
            let z = s * radius;
            vertices.push(Float3::new(x, y, z));

            if pos > 0 && angle > 0 {
                add(start, start - 1, start - ANGLE_SEGMENTS);
                add(start - 1, start - ANGLE_SEGMENTS - 1, start - ANGLE_SEGMENTS);
            }
        }
    }

    // Add end caps
    let end = ANGLE_SEGMENTS * (POS_SEGMENTS - 1);
    for angle in 0..ANGLE_SEGMENTS - 1 {
        add(0, angle + 1, angle);
        add(end, end + angle, end + angle + 1);
    }

    // Create test body
    let mesh = MeshShapeSettings::from_indexed(vertices, triangles, Vec::new()).create().unwrap();
    let cylinder_id = static_body(&ctx, mesh, character.initial_position, Quat::identity());

    // End positions that can be reached by character
    let half_length = 0.5 * Real::from(CYLINDER_LENGTH);
    let pos_end = RVec3::new(half_length - Real::from(character_radius), 1.0, 0.0);
    let neg_end = RVec3::new(-half_length + Real::from(character_radius), 1.0, 0.0);

    let max_num_hits = |character: &Character| character.character().get_max_num_hits() as usize;
    let exceeded = |character: &Character| character.character().get_max_hits_exceeded();

    // Move towards each cap and test if we hit the end
    for (speed, end) in [(CYLINDER_LENGTH, pos_end), (-CYLINDER_LENGTH, neg_end)] {
        character.horizontal_speed = Vec3::new(speed, 0.0, 0.0);
        for _ in 0..60 {
            character.step();
            assert!(exceeded(&character));
            assert!(character.num_contacts() <= max_num_hits(&character));
            assert_eq!(character.character().get_ground_body_id(), cylinder_id);
            assert!(character.character().get_ground_normal().dot(Vec3::axis_y()) > 0.999);
        }
        assert_approx!(character.position(), end, 1.0e-4);
    }

    // Turn off contact point reduction
    character.character_mut().set_hit_reduction_cos_max_angle(-1.0);

    // Move towards positive cap and test that we did not reach the end
    character.horizontal_speed = Vec3::new(CYLINDER_LENGTH, 0.0, 0.0);
    for _ in 0..60 {
        character.step();
        assert!(exceeded(&character));
        assert_eq!(character.num_contacts(), max_num_hits(&character));
    }
    let cur_pos = character.position();
    assert!((pos_end - cur_pos).length() > 0.01);

    // Move towards negative cap and test that we got stuck
    character.horizontal_speed = Vec3::new(-CYLINDER_LENGTH, 0.0, 0.0);
    for _ in 0..60 {
        character.step();
        assert!(exceeded(&character));
        assert_eq!(character.num_contacts(), max_num_hits(&character));
    }
    assert!(cur_pos.is_close(character.position(), 1.0e-6));

    // Now teleport the character next to the half cylinder
    character.character_mut().set_position(&ctx.system, RVec3::new(0.0, 0.0, 1.0));

    // Move in positive X and check that we did not exceed max hits and that we were able to move unimpeded
    character.horizontal_speed = Vec3::new(CYLINDER_LENGTH, 0.0, 0.0);
    for _ in 0..60 {
        character.step();
        assert!(!exceeded(&character));
        assert_eq!(character.num_contacts(), 1); // We should only hit the floor
        assert_eq!(character.character().get_ground_body_id(), floor);
        assert!(character.character().get_ground_normal().dot(Vec3::axis_y()) > 0.999);
    }
    assert_approx!(character.position(), RVec3::new(Real::from(CYLINDER_LENGTH), 0.0, 1.0), 1.0e-4);
}

// CPP: CharacterVirtualTests::TestStairWalkAlongWall
#[test]
fn stair_walk_along_wall() {
    // Stair stepping is very delta time sensitive, so test various update frequencies
    for frequency in [60.0_f32, 120.0, 240.0, 360.0] {
        let c = PhysicsTestContext::new(1.0 / frequency, 1);
        c.create_floor();

        let mut character = Character::new(&c);
        character.create();

        // Create a wall
        const WALL_HALF_THICKNESS: f32 = 0.05;
        let padding = character.character().get_character_padding();
        let z = Real::from(-character.radius_standing - padding - WALL_HALF_THICKNESS);
        let shape = BoxShape::new(Vec3::new(50.0, 1.0, WALL_HALF_THICKNESS), DEFAULT_CONVEX_RADIUS, None).unwrap();
        static_body(&c, shape, RVec3::new(0.0, 1.0, z), Quat::identity());

        // Stair walking must not trigger along the wall and add speed
        character.horizontal_speed = Vec3::new(5.0, 0.0, -1.0);
        character.simulate(1.0);

        assert_eq!(character.ground_state(), EGroundState::OnGround);
        assert_approx!(character.position(), RVec3::new(5.0, 0.0, 0.0), 1.0e-2);
    }
}

/// The floor and a box that is intersecting with the character.
fn intersecting_context() -> PhysicsTestContext {
    let c = PhysicsTestContext::default();
    c.create_floor();
    create_static_box(&c, RVec3::new(-0.5, 0.5, 0.0), Quat::identity(), Vec3::replicate(0.5));
    c
}

// CPP: CharacterVirtualTests::TestInitiallyIntersecting
#[test]
fn initially_intersecting() {
    let c = intersecting_context();

    // Try various penetration recovery values
    for penetration_recovery in [0.0, 0.5, 0.75, 1.0] {
        let mut character = Character::new(&c);
        character.settings.penetration_recovery_speed = penetration_recovery;
        character.create();
        assert_approx!(character.position(), RVec3::zero());

        // Total radius of character
        let radius_and_padding = character.radius_and_padding();

        let mut x = 0.0_f32;
        for _ in 0..3 {
            // Calculate expected position
            x += penetration_recovery * (radius_and_padding - x);

            // Step character and check that it matches expected recovery
            character.step();
            assert_approx!(character.position(), RVec3::new(Real::from(x), 0.0, 0.0));
        }
    }
}

// CPP: CharacterVirtualTests::TestInitiallyIntersecting2
#[test]
fn initially_intersecting2() {
    let c = intersecting_context();

    // Create two very steep sloped floors that are initially intersecting with the character
    const SIZE: f32 = 1.0;
    const THICKNESS: f32 = 0.1;
    let slope_angle = degrees_to_radians(75.0);
    let shape: Shape = BoxShape::new(Vec3::new(SIZE, THICKNESS, SIZE), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    for angle in [slope_angle, -slope_angle] {
        static_body(&c, shape.clone(), RVec3::zero(), Quat::rotation(Vec3::axis_z(), angle));
    }

    let mut character = Character::new(&c);
    character.create();
    assert_approx!(character.position(), RVec3::zero());

    // Allow the character to step and see that it gets driven upwards
    let mut y: Real = 0.0;
    for _ in 0..10 {
        character.step();
        let new_y = character.position().get_y();
        assert!(new_y >= y);
        y = new_y;
    }
    assert!(character.position().get_x().abs() < 1.0e-3);
    assert!(y > 0.5);
    assert!(character.position().get_z().abs() < 1.0e-3);

    // When moving along the two sloped floors, we are not stuck and fall back on the floor when we've passed them
    character.horizontal_speed = 2.0 * Vec3::axis_x();
    const NUM_STEPS: u32 = 60; // 1 second
    let starting_position = character.position();
    for _ in 0..NUM_STEPS {
        character.step();
    }
    let mut expected_position = starting_position + character.horizontal_speed * NUM_STEPS as f32 * c.delta_time;
    expected_position.set_y(0.0);
    assert_approx!(character.position(), expected_position, 0.05);
}

// CPP: CharacterVirtualTests::TestCharacterVsCharacter
#[test]
fn character_vs_character() {
    let c = PhysicsTestContext::default();
    let floor_id = c.create_floor();

    // Create characters with different radii and padding
    let mut character1 = Character::new(&c);
    character1.initial_position = RVec3::zero();
    character1.radius_standing = 0.2;
    character1.settings.character_padding = 0.04;
    character1.create();

    let mut character2 = Character::new(&c);
    character2.initial_position = RVec3::new(1.0, 0.0, 0.0);
    character2.radius_standing = 0.3;
    character2.settings.character_padding = 0.03;
    character2.create();

    // Make both collide
    character1.character_vs_character.add(character2.character().get_handle().clone());
    character2.character_vs_character.add(character1.character().get_handle().clone());
    let id2 = character2.character().get_id();

    // Add a box behind character 2, we should never hit this
    let box_extent = Vec3::new(0.1, 1.0, 1.0);
    let add_box = |position| {
        let (rotation, activation) = (Quat::identity(), EActivation::DontActivate);
        let (quality, layer) = (EMotionQuality::Discrete, layers::NON_MOVING);
        c.create_box(position, rotation, EMotionType::Static, quality, layer, box_extent, activation)
    };
    add_box(RVec3::new(1.5, 0.0, 0.0));

    // Move character 1 towards character 2 so that in 1 step it will hit both character 2 and the box
    character1.horizontal_speed = Vec3::new(600.0, 0.0, 0.0);
    character1.step();

    // Character 1 should have stopped at character 2
    let character1_radius = character1.radius_and_padding();
    let character2_radius = character2.radius_and_padding();
    let separation = character1_radius + character2_radius;
    let expected_colliding_with_character = character2.initial_position - Vec3::new(separation, 0.0, 0.0);
    assert_approx!(character1.position(), expected_colliding_with_character);
    assert_eq!(character1.num_contacts(), 2);
    assert!(character1.has_collided_with(floor_id));
    assert!(character1.character().has_collided_with_character(id2));

    // Move character 1 back to its initial position
    let reset = |character1: &mut Character| {
        let position = character1.initial_position;
        character1.character_mut().set_position(&c.system, position);
        character1.character_mut().set_linear_velocity(Vec3::zero());
    };
    reset(&mut character1);

    // Now move slowly so that we will detect the collision during the normal collide shape step
    character1.horizontal_speed = Vec3::new(1.0, 0.0, 0.0);
    character1.step();
    assert_eq!(character1.num_contacts(), 1);
    assert!(character1.has_collided_with(floor_id));
    character1.simulate(1.0);

    // Character 1 should have stopped at character 2
    assert_approx!(character1.position(), expected_colliding_with_character);
    assert_eq!(character1.num_contacts(), 2);
    assert!(character1.has_collided_with(floor_id));
    assert!(character1.character().has_collided_with_character(id2));
    reset(&mut character1);

    // Add a box in between the characters
    let box_position = RVec3::new(0.5, 0.0, 0.0);
    let box_id = add_box(box_position);

    // Move character 1 so that it will step through both the box and the character in 1 time step
    character1.horizontal_speed = Vec3::new(600.0, 0.0, 0.0);
    character1.step();

    // Expect that it ends up at the box
    let expected_colliding_with_box = box_position - Vec3::new(character1_radius + box_extent.get_x(), 0.0, 0.0);
    assert_approx!(character1.position(), expected_colliding_with_box);
    assert_eq!(character1.num_contacts(), 2);
    assert!(character1.has_collided_with(floor_id));
    assert!(character1.has_collided_with(box_id));
    reset(&mut character1);

    // Now move slowly so that we will detect the collision during the normal collide shape step
    character1.horizontal_speed = Vec3::new(1.0, 0.0, 0.0);
    character1.step();
    assert_eq!(character1.num_contacts(), 1);
    assert!(character1.has_collided_with(floor_id));
    character1.simulate(1.0);

    // Expect that it ends up at the box
    assert_approx!(character1.position(), expected_colliding_with_box);
    assert_eq!(character1.num_contacts(), 2);
    assert!(character1.has_collided_with(floor_id));
    assert!(character1.has_collided_with(box_id));
}
