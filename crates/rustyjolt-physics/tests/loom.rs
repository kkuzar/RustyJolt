// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model checks of the memory orderings:
//! `RUSTFLAGS="--cfg loom" cargo test --profile loom -p rustyjolt-physics --test 'loom*'`
#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_core::sync::{Arc, AtomicU32, Ordering::Relaxed};
use rustyjolt_physics::*;

/// Runs `f` with every order of the threads that takes a running thread off the CPU at most `preemptions` times.
fn check(preemptions: usize, f: impl Fn() + Sync + Send + 'static) {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(preemptions);
    builder.max_branches = 100_000;
    builder.check(f);
}

/// Two threads link `links`; then the bodies must form `islands`.
fn check_links(num_bodies: u32, links: [&'static [(u32, u32)]; 2], islands: &'static [&'static [u32]]) {
    check(3, move || {
        let builder = Arc::new(IslandBuilder::new(num_bodies, 0));
        let link = |links: &[(u32, u32)], builder: &IslandBuilder| {
            links.iter().for_each(|&(a, b)| builder.link_bodies(a, b));
        };
        let thread = {
            let builder = builder.clone();
            thread::spawn(move || link(links[0], &builder))
        };
        link(links[1], &builder);
        thread.join().unwrap();
        let result = builder.finalize(0..num_bodies, &[], 0);
        assert_eq!(result.len() as usize, islands.len());
        (0..).zip(islands).for_each(|(i, bodies)| assert_eq!(result.bodies(i), *bodies));
    });
}

/// Both threads want to change the link of the same body.
#[test]
fn link_one_body_to_two() {
    check_links(3, [&[(0, 2)], &[(2, 1)]], &[&[0, 1, 2]]);
}

/// The ends of two chains are linked while they become longer.
#[test]
fn link_chains() {
    check_links(5, [&[(3, 4), (1, 3)], &[(2, 4), (0, 2)]], &[&[0, 1, 2, 3, 4]]);
}

/// The same pair from both sides, and a body that stays alone.
#[test]
fn link_twice() {
    check_links(4, [&[(1, 3)], &[(3, 1), (0, 1)]], &[&[0, 1, 3], &[2]]);
}

/// One island of 128 contacts: 2 batches in split 0 and one batch with all others.
struct World {
    splitter: LargeIslandSplitter,
    /// One word for each batch, changed without synchronization. A value that is too low is an old value.
    words: [AtomicU32; 3],
}

impl World {
    const VELOCITY_STEPS: u32 = 1;

    fn new() -> Arc<Self> {
        let builder = IslandBuilder::new(1, 128);
        (0..128).for_each(|c| builder.link_contact(c, 0));
        let splitter = LargeIslandSplitter::new(&builder.finalize(0..1, &[], 128), 1, 16);
        Arc::new(Self { splitter, words: [(); 3].map(|()| AtomicU32::new(0)) })
    }

    fn split(&self) {
        let contacts: Vec<_> = (0..128).map(|c| (c, if c < 32 { 0 } else { 31 })).collect();
        self.splitter.split_island(0, &contacts, &[], Self::VELOCITY_STEPS, 1, 0);
    }

    /// Takes batches until there is none and returns how often a batch was the final one. It does not wait: see
    /// `check_solve`.
    fn solve(&self) -> u32 {
        let mut num_final = 0;
        loop {
            match self.splitter.fetch_next_batch() {
                Fetch::Batch(batch) => {
                    let (words, number, iteration) = (&self.words, batch.batch as usize, batch.iteration);
                    assert_eq!(batch.contacts.len(), if number < 2 { 16 } else { 96 });
                    assert_eq!(batch.contacts[0].load(Relaxed), 16 * number as u32, "old index");
                    assert_eq!(words[number].load(Relaxed), iteration);
                    if number == 2 {
                        assert_eq!([0, 1].map(|w| words[w].load(Relaxed)), [iteration + 1; 2], "old split");
                    } else {
                        assert_eq!(words[2].load(Relaxed), iteration, "old iteration");
                    }
                    words[number].store(iteration + 1, Relaxed);
                    num_final += u32::from(self.splitter.mark_batch_processed(batch));
                }
                Fetch::Waiting => return num_final,
                Fetch::Done => {
                    self.words.iter().for_each(|w| assert_eq!(w.load(Relaxed), Self::VELOCITY_STEPS + 1, "too early"));
                    return num_final;
                }
            }
        }
    }
}

/// Two threads execute two iterations. One takes batches while the other still makes them, or both start together.
fn check_solve(split_before: bool) {
    let num_done = std::sync::Arc::new(std::sync::atomic::AtomicU32::new(0));
    let done = num_done.clone();
    check(2, move || {
        let world = World::new();
        if split_before {
            world.split();
        }
        let thread = {
            let world = world.clone();
            thread::spawn(move || world.solve())
        };
        if !split_before {
            world.split();
        }
        let num_final = world.solve() + thread.join().unwrap() + world.solve();
        // Loom does not know that a `fetch_add` comes directly after the value that it reads. So it can place the addition
        // of a thread that comes too late after the store of the next split, and then nobody continues.
        // `island_threads.rs` checks that the real program always ends.
        if matches!(world.splitter.fetch_next_batch(), Fetch::Done) {
            assert_eq!(num_final, 1);
            done.fetch_add(1, Relaxed);
        }
    });
    assert!(num_done.load(Relaxed) > 0, "no execution came to the end");
}

#[test]
fn fetch_and_mark() {
    check_solve(true);
}

#[test]
fn fetch_during_split() {
    check_solve(false);
}
