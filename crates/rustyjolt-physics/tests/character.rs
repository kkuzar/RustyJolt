// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What C++ leaves undefined or does not report for `Character`.

#[allow(dead_code)] // Only its world
#[path = "common/scene.rs"]
mod scene;

use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

fn settings() -> CharacterSettings {
    let mut settings = CharacterSettings { layer: ObjectLayer(1), ..Default::default() };
    settings.base.shape = Some(SphereShape::new(0.5, None).unwrap().into());
    settings
}

fn character(settings: &CharacterSettings, system: &PhysicsSystem) -> Result<Character, CreateBodyError> {
    Character::new(settings, RVec3::zero(), Quat::identity(), 7, system)
}

#[test]
fn a_character_that_cannot_be_made_is_an_error() {
    let system = scene::system([1, 16, 16]);
    assert!(matches!(character(&CharacterSettings::default(), &system), Err(CreateBodyError::Shape(_))));
    let no_mass = CharacterSettings { mass: 0.0, ..settings() };
    assert!(matches!(character(&no_mass, &system), Err(CreateBodyError::Mass(_))));
    let first = character(&settings(), &system).unwrap();
    assert!(matches!(character(&settings(), &system), Err(CreateBodyError::Full)));
    first.add_to_physics_system(&system, EActivation::Activate).unwrap();
    first.destroy(&system);
    assert_eq!(system.get_num_bodies(), 0);
}

/// C++ asserts or reads a body that is gone.
#[test]
fn a_character_without_its_body_does_nothing() {
    let system = scene::system([4, 16, 16]);
    let mut character = character(&settings(), &system).unwrap();
    assert_eq!(character.get_character_settings(&system).unwrap().mass, 80.0);
    system.get_body_interface().destroy_body(character.get_body_id());

    assert!(character.get_character_settings(&system).is_none());
    character.post_simulation(&system, 0.1);
    assert_eq!(character.get_ground_state(), EGroundState::InAir);
    assert!(character.set_shape(&system, SphereShape::new(1.0, None).unwrap().into(), 0.0));
    assert_eq!(character.get_position(&system), RVec3::zero());
    character.set_linear_velocity(&system, Vec3::axis_x());
    character.destroy(&system);
}
