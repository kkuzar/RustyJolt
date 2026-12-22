// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the hashes, and the order of comparisons and elements, with C++. See `oracle/src/Core*.cpp`.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::*;
use rustyjolt_testkit::{Golden, In, Out, Random};
use std::cell::Cell;

fn bits64(i: &mut In) -> u64 {
    let low = u64::from(i.u32());
    low | u64::from(i.u32()) << 32
}

fn bytes(i: &mut In) -> Vec<u8> {
    (0..i.u32()).map(|_| i.u32() as u8).collect()
}

#[test]
fn hashes() {
    let g = Golden::load("core.hash");
    g.check("bytes", |i, o| {
        let seed = bits64(i);
        o.u64(hash_bytes(&bytes(i), seed));
    });
    g.check("string", |i, o| {
        let s = String::from_utf8(bytes(i)).unwrap();
        o.u64(s.get_hash());
        o.u64(s.as_str().get_hash());
        o.u64(hash_bytes(s.as_bytes(), HASH_SEED));
    });
    g.check("hash64", |i, o| o.u64(hash64(bits64(i))));
    g.check("integers", |i, o| {
        let (a, b) = (i.u32(), bits64(i));
        o.u64((a as i32).get_hash());
        o.u64(a.get_hash());
        o.u64(b.get_hash());
    });
    g.check("floats", |i, o| {
        o.u64(i.f32().get_hash());
        o.u64(i.f64().get_hash());
    });
    g.check("combine", |i, o| {
        let mut seed = bits64(i);
        hash_combine(&mut seed, &i.u32());
        o.u64(seed);
        hash_combine(&mut seed, &i.f32());
        o.u64(seed);
    });
    g.check("args", |i, o| {
        let [a, b, c] = i.f32s();
        o.u64(hash_combine_args(&a, &[b, c]));
    });
    g.check("static_array", |i, o| {
        let array: StaticArray<u32, 8> = (0..i.u32()).map(|_| i.u32()).collect();
        o.u64(array.get_hash());
    });
}

#[derive(Clone)]
struct Item {
    key: f32,
    id: u32,
}

fn items(random: &mut Random, count: u32, kind: u32) -> Vec<Item> {
    (0..count)
        .map(|id| {
            let r = random.bits() >> 8;
            let key = match kind {
                0 => r as f32,
                1 => (r % 8) as f32,
                2 => (id / 2) as f32,
                3 => -((id / 2) as f32),
                4 => 0.0,
                _ if r.is_multiple_of(5) => f32::NAN,
                _ => (r % 50) as f32,
            };
            Item { key, id }
        })
        .collect()
}

/// Adds values to the hash of everything that happens.
fn add(hash: &Cell<u64>, values: impl IntoIterator<Item = u32>) {
    let mut h = hash.get();
    values.into_iter().for_each(|v| hash_combine(&mut h, &v));
    hash.set(h);
}

fn less(hash: &Cell<u64>) -> impl Fn(&Item, &Item) -> bool + Copy {
    |a, b| {
        add(hash, [a.id, b.id]);
        a.key < b.key
    }
}

fn check_sort(g: &Golden, name: &str, sort: impl Fn(&mut [Item], &Cell<u64>)) {
    g.check(name, |i, o| {
        let mut random = Random::new(i.u32());
        let kind = i.u32();
        for count in [0, 1, 2, 3, 5, 31, 32, 33, 34, 50, 100, 257, 1000] {
            let hash = Cell::new(0);
            let mut items = items(&mut random, count, kind);
            sort(&mut items, &hash);
            add(&hash, items.iter().map(|item| item.id));
            o.u64(hash.get());
        }
    });
}

#[test]
fn sorts() {
    let g = Golden::load("core.sort");
    check_sort(&g, "insertion_sort", |items, hash| insertion_sort(items, less(hash)));
    check_sort(&g, "quick_sort", |items, hash| quick_sort(items, less(hash)));
    g.check("binary_heap", |i, o| {
        let mut random = Random::new(i.u32());
        let hash = Cell::new(0);
        let mut heap = Vec::new();
        for item in items(&mut random, 1000, i.u32()) {
            heap.push(item);
            binary_heap_push(&mut heap, less(&hash));
            while !heap.is_empty() && random.bits() % 5 < 2 {
                binary_heap_pop(&mut heap, less(&hash));
                add(&hash, heap.pop().map(|item| item.id));
            }
            add(&hash, heap.iter().map(|item| item.id));
        }
        o.u64(hash.get());
    });
}

/// Many keys start at the same bucket, so that searches look at many groups of 16 buckets.
#[derive(Clone, PartialEq)]
struct BadKey(u32);

impl Hash for BadKey {
    fn get_hash(&self) -> u64 {
        u64::from(self.0 % 5) * 128000 + u64::from(self.0 & 1)
    }
}

/// Consecutive keys start at consecutive buckets.
#[derive(PartialEq)]
struct LinearKey(u32);

impl Hash for LinearKey {
    fn get_hash(&self) -> u64 {
        u64::from(self.0) << 7 | u64::from(self.0 & 0x7f)
    }
}

/// The same operations as `sLoadLimit`.
fn load_limit(i: &mut In, o: &mut Out) {
    let num_buckets = 32 << i.u32();
    let first = i.u32();
    for num_deleted in num_buckets / 8 - 1..=num_buckets / 8 + 1 {
        let mut map = UnorderedMap::default();
        let half = num_buckets * 7 / 16;
        for key in (first..first + half).chain(first + 1024..first + 1024 + half) {
            map.try_emplace(LinearKey(key), !key);
        }
        for key in first + 1024..first + 1024 + num_deleted {
            map.erase(&LinearKey(key));
        }

        let hash = Cell::new(0);
        let add_map = |map: &UnorderedMap<LinearKey, u32>| {
            add(&hash, [map.bucket_count() as u32]);
            add(&hash, map.iter().flat_map(|(key, value)| [key.0, *value]));
        };
        add_map(&map);
        o.u32(map.bucket_count() as u32);
        map.try_emplace(LinearKey(first + 2048), 1);
        add_map(&map);
        o.u32(map.bucket_count() as u32);
        o.u64(hash.get());
    }
}

/// The same operations as `sHashTableOperations`. `element` gives the numbers that C++ adds to the hash.
fn table_operations<K: Hash + PartialEq + Clone, V: Clone, const N: usize>(
    i: &mut In,
    o: &mut Out,
    new: impl Fn(u32, u32) -> (K, V),
    element: impl Fn(&(K, V)) -> [u32; N],
) {
    let mut random = Random::new(i.u32());
    let num_keys = i.u32().pow(2);
    let mut table = UnorderedMap::<K, V>::default();
    let hash = Cell::new(0);
    let add_table = |table: &UnorderedMap<K, V>| {
        add(&hash, [table.bucket_count() as u32]);
        add(&hash, table.iter().flat_map(&element));
    };
    for step in 1..=4000 {
        let operation = random.bits() % 2000;
        let key_index = random.bits() % num_keys;
        let (key, value) = new(key_index, step);
        match operation {
            0..960 => add(&hash, [table.try_emplace(key, value).1.into()]),
            960..1880 => add(&hash, [table.erase(&key).into()]),
            1880..1980 => add(&hash, table.find(&key).into_iter().flat_map(&element)),
            1980..1988 => table.rehash(),
            1988..1994 => table.reserve(key_index as usize),
            1994..1998 => add_table(&table.clone()),
            1998 => table.clear_and_keep_memory(),
            _ => table.clear(),
        }
        add(&hash, [table.len() as u32]);
        if step % 20 == 0 {
            add_table(&table);
        }
        if step % 500 == 0 {
            o.u64(hash.get());
        }
    }
}

#[test]
fn hash_tables() {
    let g = Golden::load("core.hash_table");
    g.check("unordered_map", |i, o| {
        table_operations(i, o, |key, value| (key as i32, value), |&(key, value)| [key as u32, value]);
    });
    g.check("load_limit", load_limit);
    g.check("unordered_set", |i, o| table_operations(i, o, |key, _| (BadKey(key), ()), |(key, ())| [key.0]));
}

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
