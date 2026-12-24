// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Saves the state of a world, goes on, goes back and gets the same result again, bit for bit.

mod common;

use common::*;
use rustyjolt::math::{Quat, RVec3};
use rustyjolt::physics::*;

fn main() {
    let world = World::new();
    let balls = [0.0, 0.3, -0.2].map(|x| {
        let position = RVec3::new(x, 2.0 + 5.0 * x.abs(), 0.0);
        let shape = SphereShape::new(0.5, None).unwrap();
        world.add(&BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING))
    });
    let run = || {
        for _ in 0..60 {
            world.step();
        }
        balls.map(|id| world.system.get_body_interface().get_position_and_rotation(id))
    };
    let start = run();

    // The state has what the simulation changes: not the shapes, and not which bodies exist
    let mut state = StateRecorder::default();
    world.system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    let saved = state.get_data().len();

    let first = run();
    world.system.restore_state(&mut state, None).unwrap();
    let second = run();
    println!("Saved {saved} bytes. The balls are at {first:?}");
    assert_ne!(start, first);
    assert_eq!(first, second);
}
