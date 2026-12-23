// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of the states of the update of a soft body. The data has cells instead of locks, so that loom reports each
//! access that only the lock would make safe: then a thread could also wait for the lock.
#![cfg(loom)]

use loom::{cell::Cell, model::Builder, thread};
use rustyjolt_core::sync::Arc;
use std::ops::Range;

#[path = "../src/soft_body/update/states.rs"]
mod states;

use states::{EStatus, States, VERTEX_COLLISION_BATCH, Work};

struct Model {
    states: States,
    /// If a batch of vertices was collided.
    batches: Vec<Cell<bool>>,
    sensors: Vec<Cell<bool>>,
    /// The number of iterations that each parallel group did.
    groups: Vec<Cell<u32>>,
    num_iterations: u32,
    num_finished: Cell<u32>,
    is_done: Cell<bool>,
}

impl Work for Model {
    fn collide_vertices(&self, vertices: Range<u32>) {
        // The last batch is not full
        assert!(vertices.end < self.batches.len() as u32 * VERTEX_COLLISION_BATCH);
        assert!(!self.batches[(vertices.start / VERTEX_COLLISION_BATCH) as usize].replace(true));
    }

    fn collide_sensor(&self, sensor: u32) {
        assert!(self.batches.iter().all(Cell::get));
        assert!(!self.sensors[sensor as usize].replace(true));
    }

    fn start(&self) {
        assert!(self.batches.iter().chain(&self.sensors).all(Cell::get));
    }

    fn process_group(&self, group: u32, next_iteration: u32) {
        let cell = &self.groups[group as usize];
        cell.set(cell.get() + 1);
        assert_eq!(cell.get(), next_iteration);
    }

    fn finish_iteration(&self, next_iteration: u32, is_last: bool) {
        assert!(self.groups.iter().all(|g| g.get() == next_iteration));
        self.num_finished.set(self.num_finished.get() + 1);
        assert_eq!(self.num_finished.get(), next_iteration);
        assert_eq!(is_last, next_iteration == self.num_iterations);
        self.is_done.set(is_last);
    }
}

impl Model {
    fn new(num_batches: u32, num_sensors: u32, num_groups: u32, num_iterations: u32) -> Self {
        let cells = |n: u32| (0..n).map(|_| Cell::new(false)).collect();
        let states = States::new(num_batches * VERTEX_COLLISION_BATCH - 1, num_groups, num_iterations);
        states.set_num_sensors(num_sensors);
        Self {
            states,
            batches: cells(num_batches),
            sensors: cells(num_sensors),
            groups: (0..num_groups).map(|_| Cell::new(0)).collect(),
            num_iterations,
            num_finished: Cell::new(0),
            is_done: Cell::new(false),
        }
    }

    /// Stops when there is no work. This must not lose any: the thread that makes new work goes on.
    fn run(&self) {
        loop {
            match self.states.advance(self) {
                EStatus::DidWork => {}
                EStatus::NoWork => break,
                EStatus::Done => {
                    assert!(self.is_done.get());
                    break;
                }
            }
        }
    }
}

fn check(num_batches: u32, num_sensors: u32, num_groups: u32, num_iterations: u32) {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(4);
    builder.check(move || {
        let model = Arc::new(Model::new(num_batches, num_sensors, num_groups, num_iterations));
        let other = {
            let model = model.clone();
            thread::spawn(move || model.run())
        };
        model.run();
        other.join().unwrap();
        assert!(model.is_done.get());
        assert_eq!(model.num_finished.get(), num_iterations);
    });
}

#[test]
fn collisions() {
    check(2, 0, 1, 1);
}

#[test]
fn sensors() {
    check(1, 2, 1, 1);
}

#[test]
fn iterations_of_parallel_groups() {
    check(1, 0, 2, 2);
}

#[test]
fn iterations_without_parallel_groups() {
    check(1, 0, 0, 3);
}
