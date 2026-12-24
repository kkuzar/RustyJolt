// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A character walks over the floor and up a step.

mod common;

use common::*;
use rustyjolt::math::{Quat, RVec3, Vec3};
use rustyjolt::physics::*;

fn main() {
    let world = World::new();
    // A step of 0.3 m, 3 m in front of the character
    world.add_box(Vec3::new(5.0, 0.15, 5.0), RVec3::new(0.0, 0.15, 8.0));

    // A capsule of 1.95 m. The origin of a character is at its feet.
    let capsule = CapsuleShape::new(0.675, 0.3, None).unwrap();
    let shape = RotatedTranslatedShape::new(Vec3::new(0.0, 0.975, 0.0), Quat::identity(), capsule.into()).unwrap();
    let settings = CharacterVirtualSettings {
        base: CharacterBaseSettings { shape: Some(shape.into()), ..Default::default() },
        ..Default::default()
    };
    let mut character = CharacterVirtual::new(&settings, RVec3::zero(), Quat::identity(), 0, &world.system).unwrap();

    let gravity = world.system.get_gravity();
    for _ in 0..180 {
        // The application decides the velocity: 2 m/s forward, and it falls when it does not stand on the ground
        let mut velocity = Vec3::new(0.0, 0.0, 2.0);
        if character.get_ground_state() != EGroundState::OnGround {
            velocity += Vec3::new(0.0, character.get_linear_velocity()[1], 0.0) + gravity * DELTA_TIME;
        }
        character.set_linear_velocity(velocity);

        // `extended_update` also walks up stairs and stays on the floor when it goes down
        let (update, filters) = (ExtendedUpdateSettings::default(), CharacterFilters::default());
        character.extended_update(&world.system, DELTA_TIME, gravity, &update, &filters);
        world.step();
    }

    let position = character.get_position();
    println!("The character is at {position:?}");
    assert!(character.get_ground_state() == EGroundState::OnGround);
    assert!((position[1] - 0.3).abs() < 0.05 && position[2] > 5.0);
    character.destroy(&world.system);
}
