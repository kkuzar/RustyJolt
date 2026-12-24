// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the code with the results of the Lean models in `proofs/`. The format is described in `Vectors.lean`.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_physics::{Fetch, IslandBuilder, LargeIslandSplitter};

fn numbers(text: &str) -> Vec<u32> {
    text.split_whitespace().map(|n| n.parse().unwrap()).collect()
}

#[test]
fn large_island_splitter_is_equal_to_the_model() {
    let text = include_str!("../../../proofs/vectors/large_island_splitter.txt");
    let mut num_cases = 0;
    for case in text.split("case ").skip(1) {
        let mut lines = case.lines();
        let [batch_size, num_contacts, before] = numbers(lines.next().unwrap())[..] else { panic!("wrong line") };
        let items: Vec<([Option<u32>; 2], bool)> = lines.next().unwrap()["items ".len()..]
            .split(' ')
            .map(|item| {
                let (body1, body2) = item.trim_end_matches('!').split_once(',').unwrap();
                ([body1, body2].map(|body| body.parse().ok()), item.ends_with('!'))
            })
            .collect();
        let splits = numbers(&lines.next().unwrap()["splits ".len()..]);

        // All bodies are in one island. A larger island of one more body and `before` contacts can come first
        let num_bodies = items.iter().flat_map(|(bodies, _)| bodies).flatten().max().unwrap() + 1;
        let builder = IslandBuilder::new(num_bodies + 1, num_contacts + before);
        (1..num_bodies).for_each(|body| builder.link_bodies(0, body));
        (0..num_contacts).for_each(|contact| builder.link_contact(contact, 0));
        (0..before).for_each(|contact| builder.link_contact(num_contacts + contact, num_bodies));
        let links = vec![0; items.len() - num_contacts as usize];
        let islands = builder.finalize(0..num_bodies + 1, &links, num_contacts + before);
        let splitter = LargeIslandSplitter::new(&islands, num_bodies + 1, batch_size);
        let island = u32::from(before > 0);
        assert!(splitter.is_large_island(island));

        let masks = splitter.masks();
        let assigned: Vec<(u32, u32)> = (0..)
            .zip(&items)
            .map(|(i, &([body1, body2], non_parallel))| {
                let split = if non_parallel {
                    masks.assign_to_non_parallel_split(body1.or(body2))
                } else {
                    masks.assign_split(body1, body2)
                };
                (i, split)
            })
            .collect();
        assert_eq!(assigned.iter().map(|&(_, split)| split).collect::<Vec<_>>(), splits);

        let (contacts, constraints) = assigned.split_at(num_contacts as usize);
        splitter.split_island(island, contacts, constraints, 1, 0, 0);
        // The batch of the first island is never ready, so all others are of the second
        let first_island = (before > 0).then(|| {
            splitter.split_island(0, &(0..before).map(|contact| (contact, 31)).collect::<Vec<_>>(), &[], 1, 0, 0);
            splitter.fetch_next_batch()
        });
        // The warm start and one iteration
        for iteration in 0..2 {
            for line in lines.clone() {
                let Fetch::Batch(batch) = splitter.fetch_next_batch() else { panic!("no batch for {line}") };
                let mut parts = line["batch ".len()..].split('|').map(numbers);
                let load = |indices: &[AtomicU32]| indices.iter().map(|i| i.load(Relaxed)).collect::<Vec<_>>();
                assert_eq!(batch.iteration, iteration);
                assert_eq!(vec![batch.batch], parts.next().unwrap());
                assert!(batch.batch < splitter.max_batches());
                assert_eq!(load(batch.constraints), parts.next().unwrap());
                assert_eq!(load(batch.contacts), parts.next().unwrap());
                let _ = splitter.mark_batch_processed(batch);
            }
        }
        assert_eq!(matches!(splitter.fetch_next_batch(), Fetch::Done), first_island.is_none());
        num_cases += 1;
    }
    assert_eq!(num_cases, 17);
}

#[test]
fn islands_are_equal_to_the_model() {
    let mut lines = include_str!("../../../proofs/vectors/islands.txt").lines();
    let mut num_cases = 0;
    while let Some(case) = lines.next() {
        let num_bodies = numbers(&case["case ".len()..])[0];
        let builder = IslandBuilder::new(num_bodies, 0);
        for link in lines.next().unwrap().split(' ').skip(1) {
            let (body1, body2) = link.split_once(',').unwrap();
            builder.link_bodies(body1.parse().unwrap(), body2.parse().unwrap());
        }
        let islands = builder.finalize(0..num_bodies, &[], 0);
        let bodies: Vec<_> = (0..islands.len()).map(|island| islands.bodies(island).to_vec()).collect();
        let expected = &lines.next().unwrap()["islands ".len()..];
        assert_eq!(bodies, expected.split('|').map(numbers).collect::<Vec<_>>());
        num_cases += 1;
    }
    assert_eq!(num_cases, 7);
}
