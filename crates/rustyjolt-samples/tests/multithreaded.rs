// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `MultithreadedTest` has no golden file, because C++ does not give the same result twice.

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_debug::DebugRendererRecorder;
use rustyjolt_physics::EPhysicsUpdateError;
use rustyjolt_samples::{Keyboard, Port, Runner, find};
use std::sync::Arc;
use std::time::{Duration, Instant};

#[test]
fn multithreaded_runs_without_errors_and_removes_its_bodies() {
    let Some(Port::NoGolden(Some(create), _)) = find("MultithreadedTest").map(|entry| entry.port) else {
        panic!("the sample is not there");
    };
    // 4 threads, this one included
    let pool = JobSystemThreadPool::new(Some(3)).unwrap();
    let renderer = Arc::new(DebugRendererRecorder::new());
    let mut runner = Runner::new(create, pool.job_system(), renderer.clone()).unwrap_or_else(|e| panic!("{e}"));

    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(5) {
        assert_eq!(runner.step(Keyboard::default(), |_| ()), EPhysicsUpdateError::NONE);
        renderer.end_frame();
        renderer.take_bytes();
    }

    let system = runner.context().system.clone();
    assert!(system.get_num_bodies() > 1, "the threads added nothing");
    drop(runner);
    assert_eq!(system.get_num_bodies(), 1, "only the floor stays");
}
