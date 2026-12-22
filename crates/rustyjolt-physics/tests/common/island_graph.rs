// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Random contacts and constraints between bodies, equal to those of `oracle/src/PhysIslands.cpp`.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;

/// A contact or constraint between two bodies, at least one is dynamic.
#[derive(Clone, Copy)]
pub struct Item {
    pub bodies: [u32; 2],
    pub is_contact: bool,
    is_vehicle: bool,
}

/// Body 0 is static, body 1 is kinematic, the others are dynamic.
pub struct Graph {
    pub contacts: Vec<Item>,
    pub constraints: Vec<Item>,
    /// Body indices of the active bodies.
    pub active: Vec<u32>,
    active_index: Vec<u32>,
}

fn shuffle<T>(random: &mut Random, v: &mut [T]) {
    for i in (1..v.len()).rev() {
        v.swap(i, random.bits() as usize % (i + 1));
    }
}

impl Graph {
    pub fn new(random: &mut Random, island_sizes: &[u32], kind: u32) -> Self {
        let mut first = 2;
        let mut items = Vec::new();
        for &size in island_sizes {
            let (style, few, hub) = (random.bits() % 5, 2 + random.bits() % 7, random.bits().is_multiple_of(4));
            let num_bodies = [1, few, size / 4 + 1, size / 2 + 1, size + 1][style as usize].min(size + 1);
            for i in 0..size {
                // The first items connect all bodies
                let connect = i + 1 < num_bodies;
                let [r1, r2, r3] = [(); 3].map(|()| random.bits());
                let body1 = match connect {
                    _ if hub => 0,
                    true => i - r1 % (i + 1).min(8),
                    false => r1 % num_bodies,
                };
                let body2 = if connect { i + 1 } else { r2 % num_bodies };
                let not_dynamic = !connect && (body1 == body2 || r3.is_multiple_of(8));
                let mut bodies = [first + body1, if not_dynamic { (r3 >> 3) % 2 } else { first + body2 }];
                if (r3 >> 10).is_multiple_of(2) {
                    bodies.reverse();
                }
                let is_contact = kind == 1 || (kind == 0 && (r3 >> 4).is_multiple_of(2));
                items.push(Item { bodies, is_contact, is_vehicle: !is_contact && (r3 >> 5).is_multiple_of(32) });
            }
            first += num_bodies;
        }
        shuffle(random, &mut items);
        let mut active: Vec<u32> = (1..first).collect();
        shuffle(random, &mut active);
        let mut active_index = vec![u32::MAX; first as usize];
        (0..).zip(&active).for_each(|(i, &b)| active_index[b as usize] = i);
        let (contacts, constraints) = items.into_iter().partition(|item| item.is_contact);
        Self { contacts, constraints, active, active_index }
    }

    /// The index in the active list of each dynamic body.
    fn dynamic(&self, item: &Item) -> [Option<u32>; 2] {
        item.bodies.map(|b| (b > 1).then(|| self.active_index[b as usize]))
    }

    /// Links item number `i`: first the contacts, then the constraints. The result is for `finalize`.
    pub fn link(&self, builder: &IslandBuilder, i: usize) -> u32 {
        let contact = self.contacts.get(i);
        let bodies = self.dynamic(contact.unwrap_or_else(|| &self.constraints[i - self.contacts.len()]));
        if let [Some(a), Some(b)] = bodies {
            builder.link_bodies(a, b);
        }
        let link = bodies[0].or(bodies[1]).unwrap();
        if contact.is_some() {
            builder.link_contact(i as u32, link);
        }
        link
    }

    pub fn finalize(&self, builder: &IslandBuilder, constraint_links: &[u32]) -> Islands {
        builder.finalize(self.active.iter().copied(), constraint_links, self.contacts.len() as u32)
    }

    pub fn split(&self, islands: &Islands, splitter: &LargeIslandSplitter, island: u32, steps: [u32; 2]) {
        let masks = splitter.masks();
        let assign = |indices: &[AtomicU32], items: &[Item]| -> Vec<(u32, u32)> {
            let indices = indices.iter().map(|i| i.load(Relaxed));
            let split = |i: u32| {
                let item = &items[i as usize];
                let [body1, body2] = self.dynamic(item);
                if item.is_vehicle {
                    masks.assign_to_non_parallel_split(body1.or(body2))
                } else {
                    masks.assign_split(body1, body2)
                }
            };
            indices.map(|i| (i, split(i))).collect()
        };
        let contacts = assign(islands.contacts(island), &self.contacts);
        let constraints = assign(islands.constraints(island), &self.constraints);
        let callbacks = contacts.iter().filter(|(i, _)| i % 3 == 0).count() as u32;
        splitter.split_island(island, &contacts, &constraints, steps[0], steps[1], callbacks);
    }
}
