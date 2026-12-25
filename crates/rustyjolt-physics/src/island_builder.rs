// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::{
    quick_sort,
    sync::{AtomicU32, Ordering::Relaxed},
};
use std::ops::Range;

/// Keeps track of connected bodies and builds islands. Bodies are named by their index in the list of active bodies.
///
/// All accesses are relaxed: the dependencies between the jobs make the links visible to [`Self::finalize`].
// `proofs/lean/UnionFind.lean` is a model of this code: change both.
pub struct IslandBuilder {
    /// For each body a body with a lower index in the same island, or itself.
    body_links: Box<[AtomicU32]>,
    contact_links: Box<[AtomicU32]>,
}

impl IslandBuilder {
    /// C++ `Init` and `PrepareContactConstraints`.
    pub fn new(max_active_bodies: u32, max_contacts: u32) -> Self {
        Self {
            body_links: (0..max_active_bodies).map(AtomicU32::new).collect(),
            contact_links: (0..max_contacts).map(|_| AtomicU32::new(u32::MAX)).collect(),
        }
    }

    /// Forgets all links between bodies, for a step that ends without [`Self::finalize`].
    pub fn reset(&self) {
        (0..).zip(&self.body_links).for_each(|(i, link)| link.store(i, Relaxed));
    }

    fn lowest_body_index(&self, mut index: u32) -> u32 {
        loop {
            let link_to = self.body_links[index as usize].load(Relaxed);
            if link_to == index {
                return index;
            }
            index = link_to;
        }
    }

    /// Puts two bodies in one island. Does nothing when one of them is not active.
    pub fn link_bodies(&self, first: u32, second: u32) {
        let links = &self.body_links;
        let (Some(first_link), Some(second_link)) = (links.get(first as usize), links.get(second as usize)) else {
            return;
        };
        let (mut first, mut second) = (first, second);
        let lowest = loop {
            first = self.lowest_body_index(first);
            second = self.lowest_body_index(second);
            if first == second {
                break first;
            }
            // Link the highest to the lowest. The end of a chain points to itself; if not, another thread was faster.
            let (low, high) = if first < second { (first, &mut second) } else { (second, &mut first) };
            match links[*high as usize].compare_exchange_weak(*high, low, Relaxed, Relaxed) {
                Ok(_) => break low,
                Err(link_to) => *high = link_to,
            }
        };
        // Keep the chains short: point directly to the lowest index, unless another thread found a lower one
        for link in [first_link, second_link] {
            let mut current = link.load(Relaxed);
            while lowest < current {
                match link.compare_exchange_weak(current, lowest, Relaxed, Relaxed) {
                    Ok(_) => break,
                    Err(v) => current = v,
                }
            }
        }
    }

    /// Links a contact to its first dynamic body, which must be active. Every contact needs this in every step.
    pub fn link_contact(&self, contact: u32, body: u32) {
        self.contact_links[contact as usize].store(body, Relaxed);
    }

    /// Builds the islands and prepares the links for the next step. `active_bodies` gives the body index of each active
    /// body, `constraint_links` the first dynamic body of each active constraint (C++ `LinkConstraint`).
    pub fn finalize(
        &self,
        active_bodies: impl ExactSizeIterator<Item = u32> + Clone,
        constraint_links: &[u32],
        num_contacts: u32,
    ) -> Islands {
        profile!("IslandBuilder::Finalize");
        // Links go to lower indices, so the island of the other body is known
        let mut num_islands = 0;
        let mut island_of: Vec<u32> = Vec::with_capacity(active_bodies.len());
        for (i, link) in (0..).zip(&self.body_links[..active_bodies.len()]) {
            let link_to = link.load(Relaxed);
            if link_to == i {
                island_of.push(num_islands);
                num_islands += 1;
            } else {
                debug_assert!(link_to < i);
                island_of.push(island_of[link_to as usize]);
                link.store(i, Relaxed);
            }
        }

        let (bodies, body_ends) = group(active_bodies.zip(island_of.iter().copied()), num_islands);
        let island = |body: u32| island_of[body as usize];
        let links = constraint_links.iter().map(|&body| island(body));
        let (constraints, constraint_ends) = group((0..).zip(links), num_islands);
        let contact_links = &self.contact_links[..num_contacts as usize];
        let links = contact_links.iter().map(|link| island(link.load(Relaxed)));
        let (contacts, contact_ends) = group((0..).zip(links), num_islands);
        if cfg!(debug_assertions) {
            // A contact that is not linked in the next step gives a panic
            contact_links.iter().for_each(|link| link.store(u32::MAX, Relaxed));
        }

        // The largest first: this gives the jobs a better chance to end at the same time
        let mut sorted: Vec<u32> = (0..num_islands).collect();
        if num_contacts > 0 || !constraint_links.is_empty() {
            let size = |i| range(&constraint_ends, i).len() + range(&contact_ends, i).len();
            let sizes: Vec<usize> = (0..num_islands as usize).map(size).collect();
            quick_sort(&mut sorted, |&a, &b| sizes[a as usize] > sizes[b as usize]);
        }

        Islands {
            bodies,
            body_ends,
            constraints: constraints.into_iter().map(AtomicU32::new).collect(),
            constraint_ends,
            contacts: contacts.into_iter().map(AtomicU32::new).collect(),
            contact_ends,
            sorted,
            num_position_steps: (0..num_islands).map(|_| AtomicU32::new(0)).collect(),
        }
    }
}

/// Groups pairs of an item and its island by island, without a change of the order in an island. Returns the items and
/// the end of each island.
fn group(items: impl Iterator<Item = (u32, u32)> + Clone, num_islands: u32) -> (Vec<u32>, Vec<u32>) {
    // Count each island in the element of the next, so that the sums are the starts
    let mut ends = vec![0; num_islands as usize + 1];
    items.clone().for_each(|(_, island)| ends[island as usize + 1] += 1);
    for island in 1..ends.len() {
        ends[island] += ends[island - 1];
    }
    // Each start moves to the end of its island
    let mut grouped = vec![0; ends[num_islands as usize] as usize];
    for (item, island) in items {
        let at = &mut ends[island as usize];
        grouped[*at as usize] = item;
        *at += 1;
    }
    ends.pop();
    (grouped, ends)
}

#[inline]
fn range(ends: &[u32], island: usize) -> Range<usize> {
    let begin = if island == 0 { 0 } else { ends[island - 1] };
    begin as usize..ends[island] as usize
}

/// The islands of one step, those with most contacts and constraints first.
pub struct Islands {
    bodies: Vec<u32>,
    body_ends: Vec<u32>,
    constraints: Vec<AtomicU32>,
    constraint_ends: Vec<u32>,
    contacts: Vec<AtomicU32>,
    contact_ends: Vec<u32>,
    /// The place in the lists above for each island.
    sorted: Vec<u32>,
    num_position_steps: Vec<AtomicU32>,
}

impl Islands {
    /// C++ `GetNumIslands`.
    #[expect(clippy::len_without_is_empty, reason = "nothing needs it")]
    pub fn len(&self) -> u32 {
        self.sorted.len() as u32
    }

    /// The body indices in an island.
    #[inline]
    pub fn bodies(&self, island: u32) -> &[u32] {
        &self.bodies[range(&self.body_ends, self.sorted[island as usize] as usize)]
    }

    /// The indices of the constraints in an island. The job that solves the velocities stores them in sorted order.
    #[inline]
    pub fn constraints(&self, island: u32) -> &[AtomicU32] {
        &self.constraints[range(&self.constraint_ends, self.sorted[island as usize] as usize)]
    }

    /// The indices of the contacts in an island. The job that solves the velocities stores them in sorted order.
    #[inline]
    pub fn contacts(&self, island: u32) -> &[AtomicU32] {
        &self.contacts[range(&self.contact_ends, self.sorted[island as usize] as usize)]
    }

    /// The number of position iterations for an island that is not split.
    pub fn set_num_position_steps(&self, island: u32, steps: u32) {
        self.num_position_steps[island as usize].store(steps, Relaxed);
    }

    /// See [`Self::set_num_position_steps`].
    pub fn num_position_steps(&self, island: u32) -> u32 {
        self.num_position_steps[island as usize].load(Relaxed)
    }
}
