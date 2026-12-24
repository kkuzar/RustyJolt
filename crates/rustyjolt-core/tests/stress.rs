// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Many threads at full speed on the lock-free containers. `loom.rs` checks the memory orderings.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::*;
use rustyjolt_testkit::Random;
use std::{collections::BTreeSet, thread};

const THREADS: u32 = 8;

/// Runs `f` on all threads and returns the results in the order of the threads.
fn parallel<R: Send>(f: impl Fn(u32) -> R + Sync) -> Vec<R> {
    thread::scope(|s| {
        let threads: Vec<_> = (0..THREADS)
            .map(|t| {
                s.spawn({
                    let f = &f;
                    move || f(t)
                })
            })
            .collect();
        threads.into_iter().map(|t| t.join().unwrap()).collect()
    })
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn free_list_objects_have_one_owner() {
    const FREE: u32 = u32::MAX;
    // Fewer objects than the threads want
    let list = FixedSizeFreeList::new(60, 16, || AtomicU32::new(FREE));
    let full = parallel(|t| {
        let mut random = Random::new(t);
        let (mut used, mut batch, mut full) = (Vec::new(), Batch::default(), 0);
        let release = |index| assert_eq!(list.get(index).compare_exchange(t, FREE, Relaxed, Relaxed), Ok(t));
        for _ in 0..1_000_000 {
            match random.bits() % 8 {
                0..4 => match list.construct_object() {
                    Some(i) => {
                        assert_eq!(list.get(i).compare_exchange(FREE, t, Relaxed, Relaxed), Ok(FREE), "two owners");
                        used.push(i);
                    }
                    None => full += 1,
                },
                op @ 4..7 if !used.is_empty() => {
                    let index = used.swap_remove(random.bits() as usize % used.len());
                    release(index);
                    if op == 4 {
                        list.destruct_object(index);
                    } else {
                        list.add_object_to_batch(&mut batch, index);
                    }
                }
                _ => list.destruct_object_batch(std::mem::take(&mut batch)),
            }
        }
        list.destruct_object_batch(batch);
        for index in used {
            release(index);
            list.destruct_object(index);
        }
        full
    });
    assert!(full.iter().sum::<u32>() > 0);
    let all: BTreeSet<_> = std::iter::from_fn(|| list.construct_object()).collect();
    assert_eq!(all, (0..64).collect(), "an object is lost");
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn hash_map_keeps_every_entry() {
    const KEYS: u32 = 4000;
    let hash = |key: u32| u64::from(key).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 32;
    // Entries of 40 and 80 bytes, room for about three quarters
    let mut allocator = LFHMAllocator::new(KEYS * 90);
    let mut pairs = LockFreeHashMap::<2, 8>::new(1024);
    let mut manifolds = LockFreeHashMap::<4, 4>::new(1024);
    for _ in 0..1000 {
        let created = parallel(|t| {
            let mut context = LFHMAllocatorContext::new(&allocator, 4096);
            let mut created = [0, 0];
            for key in (t..KEYS).step_by(THREADS as usize) {
                let write = |v: &[AtomicU32]| v.iter().for_each(|w| w.store(key, Relaxed));
                created[0] += usize::from(pairs.create(&mut context, [key; 2], hash(key), 7, write).is_some());
                created[1] += usize::from(manifolds.create(&mut context, [key; 4], hash(key), 15, write).is_some());
                // A key of another thread: not there yet, or complete
                let other = key ^ 1;
                if let Some(kv) = pairs.find(&allocator, [other; 2], hash(other)) {
                    assert!(kv.value()[..7].iter().all(|w| w.load(Relaxed) == other));
                }
                if let Some(kv) = manifolds.find(&allocator, [other; 4], hash(other)) {
                    assert!(kv.value()[..15].iter().all(|w| w.load(Relaxed) == other));
                }
            }
            created
        });
        let count = |i: usize| created.iter().map(|c| c[i]).sum::<usize>();
        let keys: BTreeSet<_> = pairs.iter(&allocator).map(|kv| kv.key()[0]).collect();
        assert_eq!((keys.len(), pairs.iter(&allocator).count()), (count(0), count(0)));
        let keys: BTreeSet<_> = manifolds.iter(&allocator).map(|kv| kv.key()[0]).collect();
        assert_eq!((keys.len(), manifolds.iter(&allocator).count()), (count(1), count(1)));
        assert!(count(1) > 0 && count(1) < KEYS as usize, "the storage must become full");
        for kv in manifolds.iter(&allocator) {
            assert!(kv.value()[..15].iter().all(|w| w.load(Relaxed) == kv.key()[0]));
        }
        pairs.clear();
        manifolds.clear();
        allocator.clear();
    }
}
