// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with contacts against the traces of C++, for each number of threads.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the traces
mod scene;

use rustyjolt_testkit::Trace;

fn check(name: &str) {
    let golden = Trace::load(name);
    for num_threads in [1, 2, 4, 8, 13] {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads)) {
            panic!("{name} with {num_threads} threads: {error}");
        }
    }
}

macro_rules! scenes {
    ($($name:ident: $scene:expr;)*) => {
        $(#[test]
        fn $name() {
            check($scene);
        })*
    };
}

scenes! {
    add_remove: "AddRemove";
    body_limit: "BodyLimit";
    cache_limit: "CacheLimit";
    contact_limit: "ContactLimit";
    friction: "Friction";
    hello_world: "HelloWorld";
    kinematic: "Kinematic";
    large_island: "LargeIsland";
    locked_dofs: "LockedDofs";
    pair_queue_limit: "PairQueueLimit";
    pyramid: "Pyramid";
    resting: "Resting";
    restitution: "Restitution";
    sensor: "Sensor";
    sleep_wake: "SleepWake";
    stack: "Stack";
    zero_position_steps: "ZeroPositionSteps";
}
