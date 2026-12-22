// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::step_world::Padded;
use crate::{BodyID, BodyPair};
use rustyjolt_core::sync::{AtomicU64, Ordering::*};

/// The place of the next write and of the next read of a queue. They only increase: the place in the ring buffer is the
/// rest of a division by the capacity.
type Indices = [Padded; 2];

/// The pairs that wait for the narrow phase: a ring buffer for each job. Only that job writes it, and all jobs read it.
#[derive(Default)]
pub struct BodyPairQueues {
    indices: Box<[Indices]>,
    /// A [`BodyPair`] in one word, so that a reader never gets half of one.
    pairs: Box<[AtomicU64]>,
    /// The number of pairs in a queue. It can be 0.
    capacity: u32,
}

impl BodyPairQueues {
    /// `max_in_flight_body_pairs` is divided over the queues.
    pub fn new(num_queues: u32, max_in_flight_body_pairs: u32) -> Self {
        let capacity = max_in_flight_body_pairs / num_queues;
        Self {
            indices: (0..num_queues).map(|_| Indices::default()).collect(),
            pairs: (0..num_queues * capacity).map(|_| AtomicU64::new(0)).collect(),
            capacity,
        }
    }

    /// The number of queues.
    pub fn num_queues(&self) -> u32 {
        self.indices.len() as u32
    }

    fn slot(&self, queue: u32, index: u32) -> &AtomicU64 {
        &self.pairs[(queue * self.capacity + index % self.capacity) as usize]
    }

    /// Adds a pair to the queue of the job that calls it. False when it is full: then the job handles the pair itself.
    pub fn push(&self, queue: u32, pair: BodyPair) -> bool {
        let [write, read] = &self.indices[queue as usize];
        let index = write.0.load(Relaxed);
        // Acquire: a reader that took the old pair has read it before this function writes the new one
        if index.wrapping_sub(read.0.load(Acquire)) >= self.capacity {
            return false;
        }
        self.slot(queue, index).store(pair.get_u64(), Relaxed);
        write.0.store(index.wrapping_add(1), Release);
        true
    }

    /// Takes a pair. It starts with `queue`, which becomes the queue that had the pair. `None` when all are empty.
    pub fn pop(&self, queue: &mut u32) -> Option<BodyPair> {
        let first = *queue;
        loop {
            let [write, read] = &self.indices[*queue as usize];
            let index = read.0.load(Relaxed);
            if index >= write.0.load(Acquire) {
                *queue = (*queue + 1) % self.num_queues();
                if *queue == first {
                    return None;
                }
                continue;
            }
            // Another reader can take it now, and then the writer can replace it. In that case the exchange fails.
            let pair = self.slot(*queue, index).load(Relaxed);
            if read.0.compare_exchange(index, index.wrapping_add(1), Release, Relaxed).is_ok() {
                return Some(BodyPair { body_a: BodyID::new(pair as u32), body_b: BodyID::new((pair >> 32) as u32) });
            }
        }
    }

    /// The number of pairs in a queue. It can be too high while others read.
    pub fn len(&self, queue: u32) -> u32 {
        let [write, read] = &self.indices[queue as usize];
        let read = read.0.load(Relaxed); // First, or it could be more than `write`
        write.0.load(Relaxed).saturating_sub(read)
    }
}
