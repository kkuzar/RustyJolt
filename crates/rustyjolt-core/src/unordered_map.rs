// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::Hash;
use std::borrow::Borrow;

/// Values of the control bytes. In a used bucket the other 7 bits are the lowest bits of the hash.
const EMPTY: u8 = 0;
const DELETED: u8 = 0x7f;
const USED: u8 = 0x80;

/// A hash map with the element order of C++ `HashTable`: the order of iteration depends only on the operations.
///
/// Based on CppCon 2017: Matt Kulukundis "Designing a Fast, Efficient, Cache-friendly Hash Table, Step by Step".
/// `map[key]` of C++ is `map.try_emplace(key, V::default()).0`. A map with another hash needs a key type of its own.
// `proofs/lean/HashTable.lean` is a model of this code: change both.
#[derive(Debug)]
pub struct UnorderedMap<K, V> {
    /// The buckets; their number is 0 or a power of 2 of at least 16.
    data: Vec<Option<(K, V)>>,
    /// A control byte per bucket, then a copy of the first 15, so that 16 can be read from every index.
    control: Vec<u8>,
    size: usize,
    /// Number of empty buckets that can be used before the table must grow.
    load_left: usize,
}

/// A hash set with the element order of C++.
pub type UnorderedSet<K> = UnorderedMap<K, ()>;

impl<K, V> Default for UnorderedMap<K, V> {
    fn default() -> Self {
        Self { data: Vec::new(), control: Vec::new(), size: 0, load_left: 0 }
    }
}

/// C++ forgets to copy the number of buckets that can still be used: its copy can become full, and then hangs.
impl<K: Clone, V: Clone> Clone for UnorderedMap<K, V> {
    fn clone(&self) -> Self {
        if self.is_empty() {
            return Self::default();
        }
        Self { data: self.data.clone(), control: self.control.clone(), ..*self }
    }
}

/// Sets the highest bit of each of the 16 bytes that is equal to `value`.
fn equal(bytes: u128, value: u8) -> u128 {
    const LOW: u128 = u128::from_ne_bytes([0x7f; 16]);
    let x = bytes ^ u128::from_ne_bytes([value; 16]);
    !(((x & LOW) + LOW) | x | LOW)
}

/// The index of the first byte whose highest bit is set, or 16.
fn first(bits: u128) -> usize {
    bits.trailing_zeros() as usize / 8
}

/// The number of elements that fit in `buckets` buckets.
const fn max_load(buckets: usize) -> usize {
    (7 * buckets as u64 / 8) as usize
}

impl<K, V> UnorderedMap<K, V> {
    /// The number of buckets.
    pub fn bucket_count(&self) -> usize {
        self.data.len()
    }

    /// The largest number of buckets in C++.
    pub const fn max_bucket_count(&self) -> usize {
        1 << 31
    }

    /// The largest number of elements in C++.
    pub const fn max_size(&self) -> usize {
        max_load(self.max_bucket_count())
    }

    /// The largest number of elements per bucket.
    pub const fn max_load_factor(&self) -> f32 {
        7.0 / 8.0
    }

    /// The number of elements. C++ calls it `size`.
    pub fn len(&self) -> usize {
        self.size
    }

    /// Whether there are no elements. C++ calls it `empty`.
    pub fn is_empty(&self) -> bool {
        self.size == 0
    }

    /// The elements in the order of the buckets.
    pub fn iter(&self) -> impl Iterator<Item = &(K, V)> {
        self.data.iter().flatten()
    }

    /// The elements in the order of the buckets.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (&K, &mut V)> {
        self.data.iter_mut().flatten().map(|(key, value)| (&*key, value))
    }

    /// Removes all elements and frees the memory.
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Removes all elements but keeps the buckets.
    pub fn clear_and_keep_memory(&mut self) {
        // If they are equal, every bucket is empty
        if self.load_left != max_load(self.bucket_count()) {
            self.data.fill_with(|| None);
            self.control.fill(EMPTY);
            self.size = 0;
            self.load_left = max_load(self.bucket_count());
        }
    }

    fn set_control(&mut self, index: usize, value: u8) {
        self.control[index] = value;
        // Updates the copy when index < 15, otherwise writes the same byte again
        self.control[(index.wrapping_sub(15) & (self.data.len() - 1)) + 15] = value;
    }

    /// The control bytes of 16 buckets.
    fn group(&self, index: usize) -> u128 {
        u128::from_le_bytes(*self.control[index..].first_chunk().expect("15 bytes follow the last bucket"))
    }

    /// The first bucket and the control byte for the hash of a key.
    fn position(&self, hash: u64) -> (usize, u8) {
        ((hash >> 7) as usize & (self.data.len() - 1), USED | hash as u8)
    }

    /// The bucket of `key`, or else the bucket where it can be inserted. There must be an empty bucket.
    fn probe<Q: PartialEq + ?Sized>(&self, key: &Q, hash: u64) -> Result<usize, usize>
    where
        K: Borrow<Q>,
    {
        let mask = self.data.len() - 1;
        let (mut index, control) = self.position(hash);
        let mut first_deleted = None;
        loop {
            // An erased bucket can become empty, so look at all 16 buckets, also after the first empty one
            let bytes = self.group(index);
            let mut candidates = equal(bytes, control);
            while candidates != 0 {
                let i = (index + first(candidates)) & mask;
                if self.data[i].as_ref().is_some_and(|(k, _)| k.borrow() == key) {
                    return Ok(i);
                }
                candidates &= candidates - 1;
            }

            let deleted = equal(bytes, DELETED);
            if first_deleted.is_none() && deleted != 0 {
                first_deleted = Some(index + first(deleted));
            }
            let empty = equal(bytes, EMPTY);
            if empty != 0 {
                return Err(first_deleted.unwrap_or(index + first(empty)) & mask);
            }
            index = (index + 16) & mask;
        }
    }

    fn find_index<Q: Hash + PartialEq + ?Sized>(&self, key: &Q) -> Option<usize>
    where
        K: Borrow<Q>,
    {
        if self.is_empty() { None } else { self.probe(key, key.get_hash()).ok() }
    }

    /// Finds the element with this key.
    pub fn find<Q: Hash + PartialEq + ?Sized>(&self, key: &Q) -> Option<&(K, V)>
    where
        K: Borrow<Q>,
    {
        self.data[self.find_index(key)?].as_ref()
    }

    /// Finds the value for this key.
    pub fn find_mut<Q: Hash + PartialEq + ?Sized>(&mut self, key: &Q) -> Option<&mut V>
    where
        K: Borrow<Q>,
    {
        let index = self.find_index(key)?;
        self.data[index].as_mut().map(|(_, value)| value)
    }

    /// Removes the element with this key. Returns false if there is none.
    pub fn erase<Q: Hash + PartialEq + ?Sized>(&mut self, key: &Q) -> bool
    where
        K: Borrow<Q>,
    {
        let Some(index) = self.find_index(key) else { return false };

        // If this bucket is part of 16 buckets in a row that are not empty, a search may have to continue after it
        let before = equal(self.group(index.wrapping_sub(16) & (self.data.len() - 1)), EMPTY);
        let after = equal(self.group(index), EMPTY);
        if before.leading_zeros() as usize / 8 + first(after) < 16 {
            self.set_control(index, EMPTY);
            self.load_left += 1;
        } else {
            self.set_control(index, DELETED);
        }
        self.data[index] = None;
        self.size -= 1;
        true
    }
}

impl<K: Hash + PartialEq, V> UnorderedMap<K, V> {
    /// Makes space for `size` elements.
    pub fn reserve(&mut self, size: usize) {
        let buckets = (8 * size / 7).max(16).next_power_of_two();
        if buckets > self.bucket_count() {
            self.grow(buckets);
        }
    }

    fn grow(&mut self, buckets: usize) {
        let new = Self {
            data: std::iter::repeat_with(|| None).take(buckets).collect(),
            control: vec![EMPTY; buckets + 15],
            size: 0,
            load_left: max_load(buckets),
        };
        for (key, value) in std::mem::replace(self, new).data.into_iter().flatten() {
            self.try_emplace(key, value);
        }
    }

    /// Adds an element if the key is new. Returns the value for the key and whether it was added.
    /// Also `insert` of C++.
    pub fn try_emplace(&mut self, key: K, value: V) -> (&mut V, bool) {
        // C++ does this before it looks for the key
        if self.load_left == 0 {
            let buckets = self.bucket_count();
            if (max_load(buckets) - self.size) * 8 > buckets {
                self.rehash();
            } else {
                self.grow((2 * buckets).max(16));
            }
        }

        let hash = key.get_hash();
        let found = self.probe(&key, hash);
        if let Err(index) = found {
            if self.control[index] == EMPTY {
                self.load_left -= 1;
            }
            self.set_control(index, self.position(hash).1);
            self.size += 1;
        }
        // An unused bucket is always `None`
        let (Ok(index) | Err(index)) = found;
        (&mut self.data[index].get_or_insert((key, value)).1, found.is_err())
    }

    /// Moves the elements to the best buckets, without growing. This removes the marks of erased elements.
    pub fn rehash(&mut self) {
        let buckets = self.bucket_count();
        if buckets == 0 {
            return;
        }

        // Mark all elements as deleted: they still have to move
        for control in &mut self.control {
            *control = if *control & USED != 0 { DELETED } else { EMPTY };
        }

        let mask = buckets - 1;
        for src in 0..buckets {
            // Each step gives one element its final bucket
            while self.control[src] == DELETED {
                let (key, _) = self.data[src].as_ref().expect("a marked bucket has an element");
                let (start, control) = self.position(key.get_hash());
                let mut dst = start;
                let dst = loop {
                    let free = !self.group(dst) & u128::from_ne_bytes([USED; 16]);
                    if free != 0 {
                        break (dst + first(free)) & mask;
                    }
                    dst = (dst + 16) & mask;
                };

                // An element that stays in the same group of 16 does not have to move
                let group = |index: usize| (index.wrapping_sub(start) & mask) / 16;
                if group(dst) == group(src) {
                    self.set_control(src, control);
                } else {
                    // When dst has an element, that one is next
                    self.set_control(src, self.control[dst]);
                    self.set_control(dst, control);
                    self.data.swap(src, dst);
                }
            }
        }
        self.load_left = max_load(buckets) - self.size;
    }
}

impl<K: Hash + PartialEq> UnorderedSet<K> {
    /// Adds a key. Returns false if the set already has it.
    pub fn insert(&mut self, key: K) -> bool {
        self.try_emplace(key, ()).1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_copy_grows_at_the_same_time() {
        let mut map = UnorderedMap::default();
        (0..14).for_each(|i| assert!(map.insert(i)));
        let mut copy = map.clone();
        assert!(copy.insert(14) && map.insert(14));
        assert_eq!((copy.bucket_count(), map.bucket_count()), (32, 32));
        assert!(copy.iter().eq(map.iter()));

        // The copy of an empty map has no buckets, as in C++
        map.clear_and_keep_memory();
        assert_eq!((map.bucket_count(), map.clone().bucket_count()), (32, 0));
    }

    #[test]
    fn operations_on_a_map_without_buckets() {
        let mut map = UnorderedMap::<i32, i32>::default();
        map.rehash();
        map.clear_and_keep_memory();
        assert!(map.find(&1).is_none() && map.find_mut(&1).is_none() && !map.erase(&1));
        assert_eq!((map.bucket_count(), map.iter().count(), map.iter_mut().count()), (0, 0, 0));
    }

    #[test]
    fn finds_a_string_without_allocation() {
        let mut map = UnorderedMap::<String, i32>::default();
        map.try_emplace("a".into(), 1);
        *map.find_mut("a").unwrap() += 1;
        assert_eq!(map.find("a"), Some(&("a".into(), 2)));
    }
}
