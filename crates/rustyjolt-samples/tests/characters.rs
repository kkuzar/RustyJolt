// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! In its own process: only one [`Runner`] in a process can have characters.

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_debug::DebugRendererRecorder;
use rustyjolt_samples::*;
use std::sync::Arc;

/// The switches of the menu "Draw Character Virtual" reach each character, also after `restart`.
#[test]
fn the_characters_draw_their_supporting_volumes() {
    // The bytes of the first frame, and of the start after it
    let drawn = |class, supporting_volume| {
        let create = find(class).unwrap().create().unwrap();
        let pool = JobSystemThreadPool::new(Some(0)).unwrap();
        let renderer = Arc::new(DebugRendererRecorder::new());
        let mut runner = Runner::new(create, pool.job_system(), renderer.clone()).map_err(|e| e.to_string()).unwrap();
        runner.draw_switches.supporting_volume = supporting_volume;
        runner.step(Keyboard::default(), |_| ());
        renderer.end_frame();
        let runner = runner.restart().map_err(|e| e.to_string()).unwrap();
        assert_eq!(runner.draw_switches.supporting_volume, supporting_volume);
        renderer.take_bytes().len()
    };
    let growth = |class| drawn(class, true) - drawn(class, false);
    let one = growth("CharacterPlanetTest");
    assert!(one > 0);
    for (class, count) in [("CharacterSpaceShipTest", 1), ("CharacterTest", 2), ("CharacterVirtualTest", 3)] {
        assert_eq!(growth(class), count * one, "{class}");
    }
}
