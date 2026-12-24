// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the code with the results of the Lean models in `proofs/`. `Vectors.lean` describes the format.

use rustyjolt_core::*;

fn numbers(text: &str) -> Vec<u32> {
    text.split_whitespace().map(|n| n.parse().unwrap()).collect()
}

#[test]
fn sorts_are_equal_to_the_model() {
    let less = |a: &(u32, u32), b: &(u32, u32)| a.0 < b.0;
    let mut elements = Vec::new();
    let mut heap = Vec::new();
    let mut num_results = 0;
    for line in include_str!("../../../proofs/vectors/sorts.txt").lines() {
        let (name, values) = line.split_once(' ').unwrap_or((line, ""));
        let values = numbers(values);
        let mut sorted = elements.clone();
        match name {
            "keys" => {
                elements = values.into_iter().zip(0..).collect();
                heap = elements.clone();
                continue;
            }
            "insertion" => insertion_sort(&mut sorted, less),
            "quick" => quick_sort(&mut sorted, less),
            "push" => {
                (1..=heap.len()).for_each(|n| binary_heap_push(&mut heap[..n], less));
                sorted.clone_from(&heap);
            }
            "pop" => {
                (1..=heap.len()).rev().for_each(|n| binary_heap_pop(&mut heap[..n], less));
                sorted.clone_from(&heap);
            }
            _ => panic!("wrong line {name}"),
        }
        assert_eq!(sorted.iter().map(|e| e.1).collect::<Vec<_>>(), values, "{name} of {elements:?}");
        num_results += 1;
    }
    assert_eq!(num_results, 30 * 4);
}

#[derive(PartialEq)]
struct Key {
    key: u32,
    hash: u32,
}

impl Hash for Key {
    fn get_hash(&self) -> u64 {
        self.hash.into()
    }
}

#[test]
fn unordered_map_is_equal_to_the_model() {
    let mut map = UnorderedMap::<Key, u32>::default();
    let mut num_buckets = 0;
    let mut num_compared = 0;
    for line in include_str!("../../../proofs/vectors/hash_table.txt").lines() {
        let (operation, rest) = line.split_once(' ').unwrap_or((line, ""));
        match operation {
            "case" => {
                num_buckets = rest.parse().unwrap();
                map = UnorderedMap::default();
                map.reserve(num_buckets / 8 * 7);
            }
            "+" => {
                let [key, value, hash] = numbers(rest)[..] else { panic!("wrong line {line}") };
                let is_new = map.find(&Key { key, hash }).is_none();
                assert_eq!(map.try_emplace(Key { key, hash }, value).1, is_new);
            }
            "-" => {
                let [key, hash] = numbers(rest)[..] else { panic!("wrong line {line}") };
                let is_there = map.find(&Key { key, hash }).is_some();
                assert_eq!(map.erase(&Key { key, hash }), is_there);
            }
            "?" => {
                let (key, value) = rest.rsplit_once(' ').unwrap();
                let [key, hash] = numbers(key)[..] else { panic!("wrong line {line}") };
                assert_eq!(map.find(&Key { key, hash }).map(|e| e.1), value.parse().ok());
            }
            "=" => {
                assert_eq!(map.iter().map(|(key, _)| key.key).collect::<Vec<_>>(), numbers(rest));
                num_compared += 1;
            }
            _ => panic!("wrong line {line}"),
        }
        assert_eq!(map.bucket_count(), num_buckets);
    }
    assert_eq!(num_compared, 2 * (8 + 6 + 15 + 25) + 8);
}

#[test]
fn free_list_is_equal_to_the_model() {
    let mut list = FixedSizeFreeList::new(0, 1, || ());
    let mut num_steps = 0;
    for line in include_str!("../../../proofs/vectors/free_list.txt").lines() {
        let (operation, value) = line.split_once(' ').unwrap();
        let value = value.parse().ok();
        match operation {
            "case" => {
                list = FixedSizeFreeList::new(value.unwrap(), 1, || ());
                continue;
            }
            "+" => assert_eq!(list.construct_object(), value),
            "-" => list.destruct_object(value.unwrap()),
            _ => panic!("wrong line {line}"),
        }
        num_steps += 1;
    }
    assert_eq!(num_steps, 310);
}
