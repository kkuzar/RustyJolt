// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use crate::BodyPair;
use rustyjolt_core::sync::AtomicU64;

/// The pairs that wait for the narrow phase. Each job writes its own queue and reads all.
#[derive(Default)]
pub struct BodyPairQueues {
    /// The place of the next write and the next read of each queue.
    indices: Box<[[super::step_world::Padded; 2]]>,
    /// A [`BodyPair`] in one word, so that a reader never gets half of one.
    pairs: Box<[AtomicU64]>,
    capacity: u32,
}

impl BodyPairQueues {
    /// `max_in_flight_body_pairs` is divided over the queues. It must be at least `num_queues`.
    pub fn new(num_queues: u32, max_in_flight_body_pairs: u32) -> Self {
        todo!()
    }

    /// Adds a pair to the queue of a job. False when it is full: then the job processes the pair itself.
    pub fn push(&self, queue: u32, pair: BodyPair) -> bool {
        todo!()
    }

    /// Takes a pair, first from the queue of this job.
    pub fn pop(&self, queue: u32) -> Option<BodyPair> {
        todo!()
    }

    /// If a queue has pairs.
    pub fn has_work(&self) -> bool {
        todo!()
    }
}
