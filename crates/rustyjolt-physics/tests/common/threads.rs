// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Without this check, a test with many threads can run on one and still pass.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::{Barrier, JobSystem};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Tests that this number of jobs can run at once.
pub fn check_threads(jobs: &Arc<dyn JobSystem>, num_threads: usize) {
    let running = Arc::new(AtomicU32::new(0));
    let all_ran_at_once = Arc::new(AtomicU32::new(0));
    let barrier = Barrier::new(jobs);
    let counters = (running, all_ran_at_once.clone());
    let start = Instant::now();
    barrier.create_jobs("Meet", num_threads, 0, move |_| {
        let (running, all_ran_at_once) = counters;
        running.fetch_add(1, Relaxed);
        while running.load(Relaxed) < num_threads as u32 {
            if start.elapsed() > Duration::from_secs(10) {
                return;
            }
            std::thread::yield_now();
        }
        all_ran_at_once.fetch_add(1, Relaxed);
    });
    assert!(barrier.wait().is_ok());
    assert_eq!(all_ran_at_once.load(Relaxed), num_threads as u32);
}
