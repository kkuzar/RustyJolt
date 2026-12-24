// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Many threads build and split islands. `loom.rs` checks the memory orderings.

#[path = "common/island_graph.rs"]
mod island_graph;

use island_graph::Graph;
use rustyjolt_core::sync::{AtomicBool, AtomicU32, Ordering::Relaxed};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::thread;

const THREADS: usize = 8;
const FREE: u32 = u32::MAX;

fn parallel(f: impl Fn(u32) + Sync) {
    thread::scope(|s| {
        for t in 0..THREADS as u32 {
            let f = &f;
            s.spawn(move || f(t));
        }
    });
}

fn words(n: usize, v: u32) -> Vec<AtomicU32> {
    (0..n).map(|_| AtomicU32::new(v)).collect()
}

/// Tells the other threads that this one panics, because they would wait for its batch forever.
struct Guard<'a>(&'a AtomicBool);

impl Drop for Guard<'_> {
    fn drop(&mut self) {
        if thread::panicking() {
            self.0.store(true, Relaxed);
        }
    }
}

/// Everything about the islands, to compare.
fn all(islands: &Islands) -> Vec<[Vec<u32>; 3]> {
    let load = |v: &[AtomicU32]| v.iter().map(|v| v.load(Relaxed)).collect();
    (0..islands.len())
        .map(|i| [islands.bodies(i).to_vec(), load(islands.constraints(i)), load(islands.contacts(i))])
        .collect()
}

/// Runs all batches of one phase with all threads. No two threads may have one dynamic body at the same time, and each
/// item is executed once per iteration.
///
/// Returns a value for each body that depends on the order of its items.
fn solve(
    graph: &Graph,
    splitter: &LargeIslandSplitter,
    num_iterations: u32,
    other_work: impl Fn() -> bool + Sync,
) -> Vec<u32> {
    let values = words(graph.active.len() + 2, 1);
    let owners = words(graph.active.len() + 2, FREE);
    let counts = [&graph.contacts, &graph.constraints].map(|items| words(items.len(), 0));
    let batches = words(splitter.max_batches() as usize, FREE);
    let num_final = AtomicU32::new(0);
    let failed = AtomicBool::new(false);
    parallel(|t| {
        let _guard = Guard(&failed);
        loop {
            let batch = match splitter.fetch_next_batch() {
                Fetch::Batch(batch) => batch,
                Fetch::Waiting if failed.load(Relaxed) => break,
                Fetch::Waiting => {
                    if !other_work() {
                        thread::yield_now();
                    }
                    continue;
                }
                Fetch::Done => break,
            };
            // The number belongs to these items
            let first = batch.contacts.first().or(batch.constraints.first()).unwrap();
            let id = first.load(Relaxed) * 2 + u32::from(batch.contacts.is_empty());
            let old = batches[batch.batch as usize].swap(id, Relaxed);
            assert_eq!(old, if batch.iteration == 0 { FREE } else { id });
            assert_eq!(batch.is_last_iteration, batch.iteration + 1 == num_iterations);

            let kinds =
                [(batch.contacts, &graph.contacts, &counts[0]), (batch.constraints, &graph.constraints, &counts[1])];
            let mut taken = Vec::new();
            for (indices, items, counts) in kinds {
                for i in indices.iter().map(|i| i.load(Relaxed) as usize) {
                    assert_eq!(counts[i].fetch_add(1, Relaxed), batch.iteration, "wrong iteration");
                    for body in items[i].bodies.into_iter().filter(|&b| b > 1) {
                        let old = owners[body as usize].swap(t, Relaxed);
                        assert!(old == FREE || old == t, "two threads have one body");
                        taken.push(body);
                    }
                    let dynamic = items[i].bodies.map(|b| (b > 1).then(|| &values[b as usize]));
                    let sum = dynamic.iter().flatten().fold(i as u32, |sum, v| sum.wrapping_add(v.load(Relaxed)));
                    dynamic
                        .iter()
                        .flatten()
                        .for_each(|v| v.store(sum.wrapping_mul(0x9e37_79b1).rotate_left(9), Relaxed));
                }
            }
            taken.iter().for_each(|&body| owners[body as usize].store(FREE, Relaxed));
            num_final.fetch_add(splitter.mark_batch_processed(batch).into(), Relaxed);
        }
    });
    let num_large = (0..).take_while(|&i| splitter.is_large_island(i)).count() as u32;
    assert_eq!(num_final.into_inner(), if num_iterations == 0 { 0 } else { num_large });
    let num_items: usize = [&graph.contacts, &graph.constraints].map(|items| items.len()).iter().sum();
    let executed = counts.iter().flatten().map(|c| c.load(Relaxed)).filter(|&c| c > 0).inspect(|&c| {
        assert_eq!(c, num_iterations);
    });
    assert_eq!(executed.count(), if num_iterations == 0 { 0 } else { num_items });
    values.into_iter().map(AtomicU32::into_inner).collect()
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn threads_give_the_islands_of_one_thread() {
    let mut random = Random::default();
    for round in 0..200 {
        let sizes: Vec<u32> = (0..20).map(|_| random.bits() % 300).collect();
        let graph = Graph::new(&mut random, &sizes, round % 3);
        let num_items = graph.contacts.len() + graph.constraints.len();
        let builder = IslandBuilder::new(graph.active.len() as u32, graph.contacts.len() as u32);
        let build = |threads: usize| {
            let links = words(num_items, FREE);
            parallel(|t| {
                (0..num_items)
                    .filter(|i| i % threads == t as usize)
                    .for_each(|i| links[i].store(graph.link(&builder, i), Relaxed));
            });
            let links: Vec<u32> = links[graph.contacts.len()..].iter().map(|l| l.load(Relaxed)).collect();
            all(&graph.finalize(&builder, &links))
        };
        assert!(build(1) == build(THREADS));
    }
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn each_item_is_solved_once_per_iteration() {
    let mut random = Random::default();
    for round in 0..150 {
        let graph = Graph::new(&mut random, &[2000, 700, 300, 129, 128], round % 3);
        let builder = IslandBuilder::new(graph.active.len() as u32, graph.contacts.len() as u32);
        let num_items = graph.contacts.len() + graph.constraints.len();
        let links: Vec<u32> = (0..num_items).map(|i| graph.link(&builder, i)).collect();
        let islands = graph.finalize(&builder, &links[graph.contacts.len()..]);
        // The size of the batches does not change the results: 16 in C++, 32 in the step
        let results = [16, 32].map(|batch_size| {
            let splitter = LargeIslandSplitter::new(&islands, graph.active.len() as u32, batch_size);

            // As in the velocity phase: the threads split the islands and take batches at the same time
            let next = AtomicU32::new(0);
            let (velocity_steps, position_steps) = (4, round % 4);
            let velocity = solve(&graph, &splitter, velocity_steps + 1, || {
                let island = next.fetch_add(1, Relaxed);
                let is_large = splitter.is_large_island(island);
                if is_large {
                    graph.split(&islands, &splitter, island, [velocity_steps, position_steps]);
                }
                is_large
            });
            splitter.prepare_for_solve_positions();
            [velocity, solve(&graph, &splitter, position_steps, || false)]
        });
        assert!(results[0] == results[1]);
    }
}

/// The iteration has 16 bits in the status and must not start again at 0.
#[test]
fn too_many_steps_end() {
    let builder = IslandBuilder::new(1, 128);
    (0..128).for_each(|c| builder.link_contact(c, 0));
    let splitter = LargeIslandSplitter::new(&builder.finalize(0..1, &[], 128), 1, 32);
    let contacts: Vec<_> = (0..128).map(|c| (c, 31)).collect();
    splitter.split_island(0, &contacts, &[], u32::MAX, u32::MAX, 0);
    for _ in 0..2 {
        let mut num_batches = 0;
        while let Fetch::Batch(batch) = splitter.fetch_next_batch() {
            num_batches += 1;
            assert_eq!(splitter.mark_batch_processed(batch), num_batches == 65535);
        }
        assert_eq!(num_batches, 65535);
        splitter.prepare_for_solve_positions();
    }
}

#[test]
fn reset_removes_the_links() {
    let builder = IslandBuilder::new(3, 0);
    builder.link_bodies(0, 2);
    builder.reset();
    assert_eq!(builder.finalize(5..8, &[], 0).len(), 3);
    builder.link_bodies(0, 2);
    let islands = builder.finalize(5..8, &[], 0);
    assert_eq!((islands.bodies(0), islands.bodies(1)), (&[5, 7][..], &[6][..]));
    islands.set_num_position_steps(1, 3);
    assert_eq!([0, 1].map(|i| islands.num_position_steps(i)), [0, 3]);
}
