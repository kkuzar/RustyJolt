// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[path = "../common/island_graph.rs"]
mod island_graph;

use island_graph::Graph;
use rustyjolt_core::{
    hash_combine,
    sync::{AtomicU32, Ordering::Relaxed},
};
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out, Random};

fn hash_list(hash: &mut u64, list: &[AtomicU32]) {
    hash_combine(hash, &(list.len() as u32));
    list.iter().for_each(|v| hash_combine(hash, &v.load(Relaxed)));
}

fn put_islands(o: &mut Out, islands: &Islands) {
    let mut hash = 0;
    for island in 0..islands.len() {
        let bodies = islands.bodies(island);
        hash_combine(&mut hash, &(bodies.len() as u32));
        bodies.iter().for_each(|b| hash_combine(&mut hash, b));
        hash_list(&mut hash, islands.constraints(island));
        hash_list(&mut hash, islands.contacts(island));
    }
    o.u32(islands.len());
    o.u64(hash);
}

/// Random links, also with bodies that are not active, in two steps with one builder.
fn links(i: &mut In, o: &mut Out) {
    let mut random = Random::new(i.u32());
    let max_bodies = [0, 1, 33, 500, 5000][i.u32() as usize];
    let builder = IslandBuilder::new(max_bodies, 2 * max_bodies);
    for _ in 0..2 {
        let num_bodies = if max_bodies == 0 { 0 } else { 1 + random.bits() % max_bodies };
        let num_links = random.bits() % (num_bodies + 1);
        let [num_constraints, num_contacts] = [(); 2].map(|()| {
            let none = random.bits().is_multiple_of(3);
            if none { 0 } else { random.bits() % (2 * num_bodies + 1) }
        });
        for _ in 0..num_links {
            let first = random.bits() % num_bodies;
            let mut second = random.bits() % num_bodies;
            match random.bits() % 16 {
                0 => second = u32::MAX,
                kind @ 1..8 => second = (first + kind).min(num_bodies - 1),
                _ => {}
            }
            if random.bits().is_multiple_of(2) {
                builder.link_bodies(second, first);
            } else {
                builder.link_bodies(first, second);
            }
        }
        let constraints: Vec<u32> = (0..num_constraints).map(|_| random.bits() % num_bodies).collect();
        (0..num_contacts).for_each(|c| builder.link_contact(c, random.bits() % num_bodies));
        let active: Vec<u32> = (0..num_bodies).map(|_| random.bits() & 0x7f_ffff).collect();
        put_islands(o, &builder.finalize(active.iter().copied(), &constraints, num_contacts));
    }
}

fn build(graph: &Graph) -> Islands {
    let builder = IslandBuilder::new(graph.active.len() as u32, graph.contacts.len() as u32);
    let num_items = graph.contacts.len() + graph.constraints.len();
    let links: Vec<u32> = (0..num_items).map(|i| graph.link(&builder, i)).collect();
    graph.finalize(&builder, &links[graph.contacts.len()..])
}

#[test]
fn islands() {
    let g = Golden::load("physics.islands");
    g.check("links", links);
    g.check("graph", |i, o| {
        let mut random = Random::new(i.u32());
        let mut sizes: Vec<u32> = (0..i.u32()).map(|_| random.bits() % 12).collect();
        sizes.push([0, 127, 128, 129, 2000][i.u32() as usize]);
        put_islands(o, &build(&Graph::new(&mut random, &sizes, i.u32())));
    });
}

#[test]
fn island_splitter() {
    Golden::load("physics.island_splitter").check("split", |i, o| {
        const SIZES: [u32; 5] = [127, 128, 129, 300, 2000];
        let mut random = Random::new(i.u32());
        let sizes = [0, 5, SIZES[i.u32() as usize], SIZES[i.u32() as usize]];
        let graph = Graph::new(&mut random, &sizes, i.u32());
        let steps = i.u32s::<2>();
        let islands = build(&graph);
        let splitter = LargeIslandSplitter::new(&islands, graph.active.len() as u32, 16);
        let num_large = (0..islands.len()).filter(|&i| splitter.is_large_island(i)).count() as u32;
        o.u32(num_large);

        let (mut hash, mut num_batches, mut num_split) = (0, 0, 0);
        for _ in 0..2 {
            // Random operations of a few threads
            let mut taken: Vec<SplitBatch> = Vec::new();
            let mut done = false;
            while !done {
                let operation = random.bits() % 16;
                if operation == 0 && num_split < num_large {
                    graph.split(&islands, &splitter, num_split, steps);
                    hash_combine(&mut hash, &splitter.num_on_contact_solved_callbacks(num_split));
                    num_split += 1;
                } else if operation < 9 {
                    match splitter.fetch_next_batch() {
                        Fetch::Waiting => hash_combine(&mut hash, &0_u32),
                        Fetch::Batch(batch) => {
                            assert!(batch.batch < splitter.max_batches());
                            [1, batch.island, (batch.iteration == 0).into()]
                                .iter()
                                .for_each(|v: &u32| hash_combine(&mut hash, v));
                            hash_list(&mut hash, batch.constraints);
                            hash_list(&mut hash, batch.contacts);
                            taken.push(batch);
                            num_batches += 1;
                        }
                        Fetch::Done => {
                            hash_combine(&mut hash, &2_u32);
                            done = true;
                        }
                    }
                } else if !taken.is_empty() {
                    let batch = taken.remove(random.bits() as usize % taken.len());
                    hash_combine(&mut hash, &u32::from(batch.is_last_iteration));
                    let is_final = splitter.mark_batch_processed(batch);
                    hash_combine(&mut hash, &u32::from(is_final));
                }
                (0..num_large).for_each(|island| hash_combine(&mut hash, &splitter.status(island)));
            }
            o.u32(num_batches);
            o.u64(hash);
            splitter.prepare_for_solve_positions();
        }
    });
}
