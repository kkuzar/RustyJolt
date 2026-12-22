// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::{Hash, UnorderedSet};
use std::cell::Cell;

// CPP: UnorderedSetTest::TestUnorderedSet
#[test]
fn test_unordered_set() {
    let mut set = UnorderedSet::<i32>::default();
    assert_eq!(set.bucket_count(), 0);
    set.reserve(10);
    assert_eq!(set.bucket_count(), 16);

    // Check system limits
    assert_eq!(set.max_bucket_count(), 0x80000000);
    assert_eq!(set.max_size() as u64, 0x80000000_u64 * 7 / 8);

    // Insert some entries
    assert!(set.insert(1));
    assert_eq!(set.iter().next().unwrap().0, 1);
    assert!(set.insert(3));
    assert!(!set.insert(3));
    assert_eq!(set.len(), 2);
    assert_eq!(set.find(&1).unwrap().0, 1);
    assert_eq!(set.find(&3).unwrap().0, 3);
    assert!(set.find(&5).is_none());

    // Validate all elements are visited by a visitor
    let mut count = 0;
    let mut visited = [false; 10];
    for i in set.iter() {
        visited[i.0 as usize] = true;
        count += 1;
    }
    assert_eq!(count, 2);
    assert!(visited[1]);
    assert!(visited[3]);
    for i in set.iter_mut() {
        visited[*i.0 as usize] = false;
        count -= 1;
    }
    assert_eq!(count, 0);
    assert!(!visited[1]);
    assert!(!visited[3]);

    // Copy the set
    let set2 = set.clone();
    assert_eq!(set2.find(&1).unwrap().0, 1);
    assert_eq!(set2.find(&3).unwrap().0, 3);
    assert!(set2.find(&5).is_none());

    // Swap
    let mut set3 = UnorderedSet::default();
    std::mem::swap(&mut set3, &mut set);
    assert_eq!(set3.find(&1).unwrap().0, 1);
    assert_eq!(set3.find(&3).unwrap().0, 3);
    assert!(set3.find(&5).is_none());
    assert!(set.is_empty());

    // Move construct
    let mut set4 = std::mem::take(&mut set3);
    assert_eq!(set4.find(&1).unwrap().0, 1);
    assert_eq!(set4.find(&3).unwrap().0, 3);
    assert!(set4.find(&5).is_none());
    assert!(set3.is_empty());

    // Move assign
    let mut set5 = UnorderedSet::default();
    set5.insert(999);
    assert_eq!(set5.find(&999).unwrap().0, 999);
    set5 = std::mem::take(&mut set4);
    assert!(set5.find(&999).is_none());
    assert_eq!(set5.find(&1).unwrap().0, 1);
    assert_eq!(set5.find(&3).unwrap().0, 3);
    assert!(set4.is_empty());
}

// CPP: UnorderedSetTest::TestUnorderedSetGrow
#[test]
fn test_unordered_set_grow() {
    let mut set = UnorderedSet::<i32>::default();
    for i in 0..10000 {
        assert!(set.insert(i));
    }

    assert_eq!(set.len(), 10000);

    for i in 0..10000 {
        assert_eq!(set.find(&i).unwrap().0, i);
    }

    assert!(set.find(&10001).is_none());

    for i in 0..5000 {
        assert!(set.erase(&i));
    }

    assert_eq!(set.len(), 5000);

    for i in 0..5000 {
        assert!(set.find(&i).is_none());
    }

    for i in 5000..10000 {
        assert_eq!(set.find(&i).unwrap().0, i);
    }

    assert!(set.find(&10001).is_none());

    for i in 0..5000 {
        assert!(set.insert(i));
    }

    assert!(!set.insert(0));

    assert_eq!(set.len(), 10000);

    for i in 0..10000 {
        assert_eq!(set.find(&i).unwrap().0, i);
    }

    assert!(set.find(&10001).is_none());
}

// CPP: UnorderedSetTest::TestUnorderedSetHashCollision
#[test]
fn test_unordered_set_hash_collision() {
    /// A key with a hash that's guaranteed to collide
    #[derive(PartialEq)]
    struct Key(i32);

    impl Hash for Key {
        fn get_hash(&self) -> u64 {
            0
        }
    }

    let mut set = UnorderedSet::<Key>::default();
    for i in 0..10 {
        assert!(set.insert(Key(i)));
    }

    assert_eq!(set.len(), 10);

    for i in 0..10 {
        assert_eq!(set.find(&Key(i)).unwrap().0.0, i);
    }

    assert!(set.find(&Key(11)).is_none());

    for i in 0..5 {
        assert!(set.erase(&Key(i)));
    }

    assert_eq!(set.len(), 5);

    for i in 0..5 {
        assert!(set.find(&Key(i)).is_none());
    }

    for i in 5..10 {
        assert_eq!(set.find(&Key(i)).unwrap().0.0, i);
    }

    assert!(set.find(&Key(11)).is_none());

    for i in 0..5 {
        assert!(set.insert(Key(i)));
    }

    assert!(!set.insert(Key(0)));

    assert_eq!(set.len(), 10);

    for i in 0..10 {
        assert_eq!(set.find(&Key(i)).unwrap().0.0, i);
    }

    assert!(set.find(&Key(11)).is_none());
}

// CPP: UnorderedSetTest::TestUnorderedSetAddRemoveCyles
#[test]
fn test_unordered_set_add_remove_cyles() {
    let mut set = UnorderedSet::<i32>::default();
    const BUCKET_COUNT: usize = 64;
    set.reserve((set.max_load_factor() * BUCKET_COUNT as f32) as usize);
    assert_eq!(set.bucket_count(), BUCKET_COUNT);

    // Repeatedly add and remove elements to see if the set cleans up tombstones
    // We make sure that the map is max 6/8 full to ensure that we never grow the map but rehash it instead
    const NUM_ELEMENTS: usize = 64 * 6 / 8;
    let mut add_counter = 0;
    let mut remove_counter = 0;
    for _ in 0..100 {
        for _ in 0..NUM_ELEMENTS {
            assert!(set.find(&add_counter).is_none());
            assert!(set.insert(add_counter));
            assert!(set.find(&add_counter).is_some());
            add_counter += 1;
        }

        assert_eq!(set.len(), NUM_ELEMENTS);

        for _ in 0..NUM_ELEMENTS {
            assert!(set.find(&remove_counter).is_some());
            assert!(set.erase(&remove_counter));
            assert!(!set.erase(&remove_counter));
            assert!(set.find(&remove_counter).is_none());
            remove_counter += 1;
        }

        assert_eq!(set.len(), 0);
        assert!(set.is_empty());
    }

    // Test that adding and removing didn't resize the set
    assert_eq!(set.bucket_count(), BUCKET_COUNT);
}

// CPP: UnorderedSetTest::TestUnorderedSetManyTombStones
#[test]
fn test_unordered_set_many_tomb_stones() {
    /// A key with a hash that makes sure that consecutive ints end up in consecutive buckets starting at bucket 63
    #[derive(PartialEq)]
    struct Key(i32);

    impl Hash for Key {
        fn get_hash(&self) -> u64 {
            ((self.0 + 63) << 7) as u64
        }
    }

    let mut set = UnorderedSet::<Key>::default();
    const BUCKET_COUNT: usize = 64;
    set.reserve((set.max_load_factor() * BUCKET_COUNT as f32) as usize);
    assert_eq!(set.bucket_count(), BUCKET_COUNT);

    // Fill 32 buckets
    let mut add_counter = 0;
    for _ in 0..32 {
        assert!(set.insert(Key(add_counter)));
        add_counter += 1;
    }

    // Since we control the hash, we know in which order we'll visit the elements
    // The first element was inserted in bucket 63, so we start at 1
    let mut expected = 1;
    for i in set.iter_mut() {
        assert_eq!(i.0.0, expected);
        expected = (expected + 1) & 31;
    }
    expected = 1;
    for i in set.iter() {
        assert_eq!(i.0.0, expected);
        expected = (expected + 1) & 31;
    }

    // Remove a bucket in the middle with so that the number of occupied slots
    // surrounding the bucket exceed 16 to force creating a tombstone,
    // then add one at the end
    for remove_counter in 16..116 {
        assert!(set.find(&Key(remove_counter)).is_some());
        assert!(set.erase(&Key(remove_counter)));
        assert!(set.find(&Key(remove_counter)).is_none());

        assert!(set.find(&Key(add_counter)).is_none());
        assert!(set.insert(Key(add_counter)));
        assert!(set.find(&Key(add_counter)).is_some());

        add_counter += 1;
    }

    // Check that the elements we inserted are still there
    assert_eq!(set.len(), 32);
    for i in 0..16 {
        assert_eq!(set.find(&Key(i)).unwrap().0.0, i);
    }
    for i in 0..16 {
        assert_eq!(set.find(&Key(add_counter - 1 - i)).unwrap().0.0, add_counter - 1 - i);
    }

    // Test that adding and removing didn't resize the set
    assert_eq!(set.bucket_count(), BUCKET_COUNT);
}

thread_local! {
    static REVERSED_HASH: Cell<bool> = const { Cell::new(false) };
}

// CPP: UnorderedSetTest::TestUnorderedSetRehash
#[test]
fn test_unordered_set_rehash() {
    /// A key for which we can switch the hashing algorithm
    #[derive(PartialEq)]
    struct Key(i32);

    impl Hash for Key {
        fn get_hash(&self) -> u64 {
            ((if REVERSED_HASH.get() { 127 - self.0 } else { self.0 }) << 7) as u64
        }
    }

    let mut set = UnorderedSet::<Key>::default();
    const BUCKET_COUNT: usize = 128;
    set.reserve((set.max_load_factor() * BUCKET_COUNT as f32) as usize);
    assert_eq!(set.bucket_count(), BUCKET_COUNT);

    // Fill buckets
    REVERSED_HASH.set(false);
    const NUM_ELEMENTS: i32 = 96;
    for i in 0..NUM_ELEMENTS {
        assert!(set.insert(Key(i)));
    }

    // Check that we get the elements in the expected order
    for (i, expected) in set.iter().zip(0..) {
        assert_eq!(i.0.0, expected);
    }

    // Change the hashing algorithm so that a rehash is forced to move elements.
    // The test is designed in such a way that it will both need to move elements to empty slots
    // and to move elements to slots that currently already have another element.
    REVERSED_HASH.set(true);
    set.rehash();

    // Check that all elements are still there
    for i in 0..NUM_ELEMENTS {
        assert_eq!(set.find(&Key(i)).unwrap().0.0, i);
    }

    // The hash went from filling buckets 0 .. 95 with values 0 .. 95 to bucket 127 .. 31 with values 0 .. 95
    // However, we don't move elements if they still fall within the same batch, this means that the first 8
    // elements didn't move
    let mut it = set.iter();
    for i in 0..8 {
        assert_eq!(it.next().unwrap().0.0, i);
    }

    // The rest will have been reversed
    for i in (8..=95).rev() {
        assert_eq!(it.next().unwrap().0.0, i);
    }

    // Test that adding and removing didn't resize the set
    assert_eq!(set.bucket_count(), BUCKET_COUNT);
}
