// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares with the recorded results of C++. The modules are in `oracle/src/Core*.cpp`.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::*;
use rustyjolt_testkit::{Golden, In, Out};

fn free_list(i: &mut In, o: &mut Out) {
    let (max_objects, page_size) = (i.u32(), 1 << i.u32());
    let list = FixedSizeFreeList::new(max_objects, page_size, || ());
    let mut used = Vec::new();
    let mut batch = Batch::default();
    let construct = |used: &mut Vec<u32>, o: &mut Out| {
        let index = list.construct_object();
        o.u32(index.unwrap_or(u32::MAX));
        used.extend(index);
        index.is_some()
    };
    for _ in 0..i.u32() {
        let op = i.u32();
        if op < 5 || used.is_empty() {
            construct(&mut used, o);
        } else if op == 9 {
            list.destruct_object_batch(std::mem::take(&mut batch));
            assert!(batch.is_empty());
        } else {
            let index = used.remove(i.u32() as usize % used.len());
            if op < 7 {
                list.destruct_object(index);
            } else {
                list.add_object_to_batch(&mut batch, index);
            }
        }
    }
    list.destruct_object_batch(batch);
    while construct(&mut used, o) {}
}

/// Finds or creates, and records whether the key was there and the handle.
fn insert<const N: usize, const A: u32>(
    map: &LockFreeHashMap<N, A>,
    allocator: &LFHMAllocator,
    context: &mut LFHMAllocatorContext,
    key: [u32; N],
    value_words: u32,
    value: u32,
    o: &mut Out,
) {
    let hash = u64::from(key[1]).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    let write = |words: &[AtomicU32]| {
        assert_eq!(words.len(), value_words as usize);
        words.iter().for_each(|w| w.store(value, Relaxed));
    };
    let found = map.find(allocator, key, hash).map(|kv| kv.handle());
    o.bool(found.is_some());
    let handle = found.or_else(|| map.create(context, key, hash, value_words, write).map(|kv| kv.handle()));
    o.u32(handle.unwrap_or(u32::MAX));
}

fn all<const N: usize, const A: u32>(map: &LockFreeHashMap<N, A>, allocator: &LFHMAllocator, o: &mut Out) {
    o.u32(map.iter(allocator).count() as u32);
    for kv in map.iter(allocator) {
        assert_eq!(map.from_handle(allocator, kv.handle()).key(), kv.key());
        o.u32s(&[kv.handle(), kv.key()[1], kv.value()[0].load(Relaxed)]);
    }
}

fn hash_map(i: &mut In, o: &mut Out) {
    let block_size = 8 * i.u32();
    let blocks = i.u32();
    i.u32(); // How the rest was chosen
    let mut allocator = LFHMAllocator::new(block_size * blocks + i.u32());
    let mut pairs = LockFreeHashMap::<2, 8>::new(16);
    let mut manifolds = LockFreeHashMap::<4, 4>::new(16);
    for _ in 0..i.u32() {
        let mut contexts = [(); 2].map(|()| LFHMAllocatorContext::new(&allocator, block_size));
        for n in (1..=i.u32()).rev() {
            let context = &mut contexts[i.u32() as usize];
            let (key, points) = (i.u32(), i.u32());
            if points == 0 {
                insert(&pairs, &allocator, context, [7, key], 7, n, o);
            } else {
                insert(&manifolds, &allocator, context, [7, key, 8, 9], 15 + (points - 1) * 7, n, o);
            }
        }
        all(&pairs, &allocator, o);
        all(&manifolds, &allocator, o);
        pairs.clear();
        manifolds.clear();
        allocator.clear();
        pairs.set_num_buckets(1 << i.u32());
        manifolds.set_num_buckets(1 << i.u32());
    }
}

#[test]
fn lock_free() {
    let golden = Golden::load("core.lock_free");
    golden.check("fixed_size_free_list", free_list);
    golden.check("lock_free_hash_map", hash_map);
}
