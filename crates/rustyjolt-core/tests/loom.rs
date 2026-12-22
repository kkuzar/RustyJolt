// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model checks of the memory orderings:
//! `RUSTFLAGS="--cfg loom" cargo test --profile loom -p rustyjolt-core --test 'loom*'`
#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_core::sync::{Arc, AtomicU32, Ordering::Relaxed};
use rustyjolt_core::*;

/// Runs `f` with every order of the threads that takes a running thread off the CPU at most 3 times.
fn check(f: impl Fn() + Sync + Send + 'static) {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(3);
    builder.check(f);
}

struct Cache {
    allocator: LFHMAllocator,
    map: LockFreeHashMap<2, 8>,
}

impl Cache {
    /// Room for two entries of 16 bytes.
    fn new() -> Arc<Self> {
        Arc::new(Self { allocator: LFHMAllocator::new(32), map: LockFreeHashMap::new(4) })
    }

    fn insert(&self, k: u32) -> bool {
        let mut context = LFHMAllocatorContext::new(&self.allocator, 16);
        self.map.create(&mut context, [k; 2], 0, 1, |v| v[0].store(k * 10, Relaxed)).is_some()
    }

    fn find(&self, k: u32) -> Option<u32> {
        self.map.find(&self.allocator, [k; 2], 0).map(|kv| kv.value()[0].load(Relaxed))
    }
}

/// Two writers in one bucket and a reader: the reader sees whole entries and nothing is lost.
#[test]
fn hash_map_find_during_create() {
    check(|| {
        let cache = Cache::new();
        let threads = [1, 2].map(|k| {
            let cache = cache.clone();
            thread::spawn(move || assert!(cache.insert(k)))
        });
        for k in [1, 2] {
            assert!(cache.find(k).is_none_or(|v| v == k * 10));
        }
        threads.into_iter().for_each(|t| t.join().unwrap());
        assert_eq!([1, 2].map(|k| cache.find(k)), [Some(10), Some(20)]);
    });
}

/// Three writers and room for two: exactly one fails, and the iterator sees only whole entries.
#[test]
fn hash_map_iterate_until_full() {
    check(|| {
        let cache = Cache::new();
        let threads = [1, 2].map(|k| {
            let cache = cache.clone();
            thread::spawn(move || cache.insert(k))
        });
        for kv in cache.map.iter(&cache.allocator) {
            assert_eq!(kv.key()[0] * 10, kv.value()[0].load(Relaxed));
        }
        let created = [cache.insert(3)].into_iter().chain(threads.map(|t| t.join().unwrap()));
        assert_eq!(created.filter(|&c| c).count(), 2);
        assert_eq!(cache.map.iter(&cache.allocator).count(), 2);
    });
}

/// The list is b -> a. One thread takes both and gives b back, so b has another successor now. Whoever uses the old one
/// hands out a twice.
#[test]
fn free_list_reuse() {
    check(|| {
        let list = Arc::new(FixedSizeFreeList::new(4, 1, || ()));
        let (a, b) = (list.construct_object().unwrap(), list.construct_object().unwrap());
        list.destruct_object(a);
        list.destruct_object(b);
        let thread = {
            let list = list.clone();
            thread::spawn(move || {
                let (first, second) = (list.construct_object().unwrap(), list.construct_object().unwrap());
                list.destruct_object(first);
                second
            })
        };
        let owned = [list.construct_object().unwrap(), list.construct_object().unwrap(), thread.join().unwrap()];
        assert!(owned[0] != owned[1] && owned[0] != owned[2] && owned[1] != owned[2], "two owners: {owned:?}");
    });
}

/// A thread frees two objects as a batch while the others are taken: the next owner sees the links and the last writes.
#[test]
fn free_list_batch() {
    check(|| {
        let list = Arc::new(FixedSizeFreeList::new(2, 1, || AtomicU32::new(0)));
        let (a, b) = (list.construct_object().unwrap(), list.construct_object().unwrap());
        let thread = {
            let list = list.clone();
            thread::spawn(move || {
                let mut batch = Batch::default();
                for i in [a, b] {
                    list.get(i).store(1, Relaxed);
                    list.add_object_to_batch(&mut batch, i);
                }
                list.destruct_object_batch(batch);
            })
        };
        let owned = [list.construct_object(), list.construct_object()];
        owned.iter().flatten().for_each(|&i| assert_eq!(list.get(i).load(Relaxed), 1, "old object"));
        thread.join().unwrap();
        let rest = std::iter::from_fn(|| list.construct_object()).count();
        assert_eq!(owned.iter().flatten().count() + rest, 2, "an object is lost");
    });
}
