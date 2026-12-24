// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::cached_types::*;
use crate::bits::invalid;
use crate::{BodyID, BodyPair, EPhysicsUpdateError, StateRecorder, StateRecorderFilter, SubShapeIDPair};
use rustyjolt_core::sync::{AtomicBool, AtomicU32, Ordering::*, RwLock, RwLockReadGuard, RwLockWriteGuard};
use rustyjolt_core::{Hash, LFHMAllocator, LFHMAllocatorContext, LockFreeHashMap, quick_sort};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{ErrorKind, Result};
use std::sync::PoisonError;

/// The maximum number of contact constraints. C++ divides 4 GB by the size of its largest constraint: 512 bytes on arm64
/// macOS, and 504 on other platforms.
pub const MAX_CONTACT_CONSTRAINTS_LIMIT: u32 = u32::MAX / 512;
/// The maximum number of body pairs: 4 GB of entries.
pub const MAX_BODY_PAIRS_LIMIT: u32 = u32::MAX / 40;

/// The size of an entry with [`MAX_CONTACT_POINTS`].
const MAX_MANIFOLD_SIZE: u32 = 80 + 3 * 28;
/// The bytes that a thread takes from the storage at once.
const ALLOCATOR_BLOCK_SIZE: u32 = 4096;

/// C++ has 1. With more, `find` seldom meets another pair first, which the processor cannot predict. Only the buckets of
/// the manifolds must be as in C++: they give the order of the calls of `on_contact_removed`.
const BUCKETS_PER_BODY_PAIR: u32 = 2;

/// The body pairs and the contacts of one step.
///
/// Its storage is full at the same contact as in C++, because the entries have the same sizes. A body pair and its
/// manifolds share the storage, to be close in memory.
pub struct ManifoldCache {
    allocator: LFHMAllocator,
    cached_manifolds: LockFreeHashMap<4, 4>,
    cached_body_pairs: LockFreeHashMap<2, 8>,
    /// For assertions: before this is set only create entries, after it only find them.
    is_finalized: AtomicBool,
}

/// Adds entries to a [`ManifoldCache`]. Each job has its own.
pub struct ContactAllocator<'a> {
    cache: &'a ManifoldCache,
    context: LFHMAllocatorContext<'a>,
    /// The number of body pairs that were added.
    pub num_body_pairs: u32,
    /// The number of manifolds that were added.
    pub num_manifolds: u32,
    /// What went wrong.
    pub errors: EPhysicsUpdateError,
}

#[inline(always)]
fn copy<const N: usize>(from: &[AtomicU32], to: &[AtomicU32]) {
    for (from, to) in from[..N].iter().zip(&to[..N]) {
        to.store(from.load(Relaxed), Relaxed);
    }
}

impl<'a> ContactAllocator<'a> {
    /// Adds a manifold with a new key, or returns `None` when the cache is full. C++ `ManifoldCache::Create`.
    #[inline]
    pub fn create_manifold(
        &mut self,
        key: &SubShapeIDPair,
        key_hash: u64,
        manifold: &CachedManifold,
    ) -> Option<MKeyValue<'a>> {
        self.create(key, key_hash, manifold.words(), |words| manifold.store(words))
    }

    /// Adds a manifold of the last step again, or returns `None` when the cache is full. In C++ this is `Create` and
    /// `memcpy`, and here it is faster than [`MKeyValue::get`] and [`create_manifold`](Self::create_manifold).
    #[inline]
    pub fn copy_manifold(
        &mut self,
        old: MKeyValue,
        key_hash: u64,
        next_with_same_body_pair: u32,
    ) -> Option<MKeyValue<'a>> {
        let old_words = old.value();
        self.create(&old.key(), key_hash, old_words.len() as u32, |words| {
            // With a constant length for 1 to 4 points the compiler unrolls the loop
            match old_words.len() {
                15 => copy::<15>(old_words, words),
                22 => copy::<22>(old_words, words),
                29 => copy::<29>(old_words, words),
                _ => copy::<36>(old_words, words),
            }
            words[0].store(next_with_same_body_pair, Relaxed);
        })
    }

    /// As [`create_manifold`](Self::create_manifold).
    #[inline]
    pub(crate) fn create_new_manifold(
        &mut self,
        key: &SubShapeIDPair,
        key_hash: u64,
        manifold: &NewManifold,
    ) -> Option<MKeyValue<'a>> {
        self.create(key, key_hash, manifold.words(), |words| manifold.store(words))
    }

    #[inline]
    fn create(
        &mut self,
        key: &SubShapeIDPair,
        key_hash: u64,
        num_words: u32,
        init: impl FnOnce(&[AtomicU32]),
    ) -> Option<MKeyValue<'a>> {
        debug_assert!(!self.cache.is_finalized.load(Relaxed));
        let map = &self.cache.cached_manifolds;
        let kv = map.create(&mut self.context, MKeyValue::words(key), key_hash, num_words, init);
        match kv {
            Some(_) => self.num_manifolds += 1,
            None => self.errors |= EPhysicsUpdateError::MANIFOLD_CACHE_FULL,
        }
        kv.map(MKeyValue)
    }

    /// Finds a manifold of this step, or adds it. The second value is true if it was not there, also when the cache is
    /// full. Two threads must not do this at the same time with the same key.
    pub fn find_or_create_manifold(
        &mut self,
        key: &SubShapeIDPair,
        key_hash: u64,
        manifold: &CachedManifold,
    ) -> (Option<MKeyValue<'a>>, bool) {
        match self.cache.cached_manifolds.find(&self.cache.allocator, MKeyValue::words(key), key_hash) {
            Some(kv) => (Some(MKeyValue(kv)), false),
            None => (self.create_manifold(key, key_hash, manifold), true),
        }
    }

    /// Adds a body pair with a new key, or returns `None` when the cache is full. C++ `ManifoldCache::Create`.
    #[inline]
    pub fn create_body_pair(&mut self, key: &BodyPair, key_hash: u64, pair: &CachedBodyPair) -> Option<BPKeyValue<'a>> {
        debug_assert!(!self.cache.is_finalized.load(Relaxed));
        let init = |words: &[AtomicU32]| pair.store(words);
        let map = &self.cache.cached_body_pairs;
        let kv = map.create(&mut self.context, BPKeyValue::words(key), key_hash, BODY_PAIR_WORDS, init);
        match kv {
            Some(_) => self.num_body_pairs += 1,
            None => self.errors |= EPhysicsUpdateError::BODY_PAIR_CACHE_FULL,
        }
        kv.map(BPKeyValue)
    }
}

impl ManifoldCache {
    /// C++ `Init`. The arguments are not above the limits, and there are at least 4 contact constraints.
    fn new(max_body_pairs: u32, max_contact_constraints: u32) -> Self {
        // The hash map needs 4 buckets
        let max_body_pairs = max_body_pairs.max(4);
        let size = u64::from(max_body_pairs) * 40 + u64::from(max_contact_constraints * MAX_MANIFOLD_SIZE);
        let body_pair_buckets = max_body_pairs.next_power_of_two();
        // At most 2 MB more, because a system can have the largest number of pairs
        let body_pair_buckets = body_pair_buckets.max((BUCKETS_PER_BODY_PAIR * body_pair_buckets).min(1 << 20));
        Self {
            allocator: LFHMAllocator::new(size.min(u32::MAX.into()) as u32),
            cached_manifolds: LockFreeHashMap::new(max_contact_constraints.next_power_of_two()),
            cached_body_pairs: LockFreeHashMap::new(body_pair_buckets),
            is_finalized: AtomicBool::new(false),
        }
    }

    /// Removes all entries.
    fn clear(&mut self) {
        self.cached_manifolds.clear();
        self.cached_body_pairs.clear();
        self.allocator.clear();
        self.is_finalized = AtomicBool::new(false);
    }

    /// Sets the number of buckets of the empty cache. The arguments are the numbers of the previous step.
    fn prepare(&mut self, expected_num_body_pairs: u32, expected_num_manifolds: u32) {
        let num_buckets = |expected: u32, max: u32| expected.next_power_of_two().max(1024).min(max);
        let max = self.cached_manifolds.max_buckets();
        self.cached_manifolds.set_num_buckets(num_buckets(expected_num_manifolds, max));
        let max = self.cached_body_pairs.max_buckets();
        self.cached_body_pairs.set_num_buckets(num_buckets(BUCKETS_PER_BODY_PAIR * expected_num_body_pairs, max));
    }

    /// Makes an allocator. Use it for many contacts, because it takes a large block of the storage.
    pub fn get_contact_allocator(&self) -> ContactAllocator<'_> {
        ContactAllocator {
            cache: self,
            context: LFHMAllocatorContext::new(&self.allocator, ALLOCATOR_BLOCK_SIZE),
            num_body_pairs: 0,
            num_manifolds: 0,
            errors: EPhysicsUpdateError::NONE,
        }
    }

    /// Finds the manifold of two sub shapes. C++ `Find`.
    #[inline]
    pub fn find_manifold(&self, key: &SubShapeIDPair, key_hash: u64) -> Option<MKeyValue<'_>> {
        debug_assert!(self.is_finalized.load(Relaxed));
        self.cached_manifolds.find(&self.allocator, MKeyValue::words(key), key_hash).map(MKeyValue)
    }

    /// The manifold with this [handle](MKeyValue::handle).
    #[inline]
    pub fn from_handle(&self, handle: u32) -> MKeyValue<'_> {
        MKeyValue(self.cached_manifolds.from_handle(&self.allocator, handle))
    }

    /// Finds two bodies. The first one has the lower ID. C++ `Find`.
    #[inline]
    pub fn find_body_pair(&self, key: &BodyPair, key_hash: u64) -> Option<BPKeyValue<'_>> {
        debug_assert!(self.is_finalized.load(Relaxed));
        self.cached_body_pairs.find(&self.allocator, BPKeyValue::words(key), key_hash).map(BPKeyValue)
    }

    /// All body pairs in the order of their keys.
    pub fn get_all_body_pairs_sorted(&self) -> Vec<BPKeyValue<'_>> {
        debug_assert!(self.is_finalized.load(Relaxed));
        let mut all: Vec<_> = self.cached_body_pairs.iter(&self.allocator).map(BPKeyValue).collect();
        quick_sort(&mut all, |a, b| a.key() < b.key());
        all
    }

    /// The manifolds of a body pair in the order of their keys.
    pub fn get_all_manifolds_sorted(&self, body_pair: &CachedBodyPair) -> Vec<MKeyValue<'_>> {
        debug_assert!(self.is_finalized.load(Relaxed));
        let entry = |handle| (handle != INVALID_MANIFOLD_HANDLE).then(|| self.from_handle(handle));
        let first = entry(body_pair.first_cached_manifold);
        let mut all: Vec<_> = std::iter::successors(first, |kv| entry(kv.get().next_with_same_body_pair)).collect();
        quick_sort(&mut all, |a, b| a.key() < b.key());
        all
    }

    /// The manifolds of continuous collision detection in the order of their keys.
    pub fn get_all_ccd_manifolds_sorted(&self) -> Vec<MKeyValue<'_>> {
        let all = self.cached_manifolds.iter(&self.allocator).map(MKeyValue);
        let mut all: Vec<_> = all.filter(|kv| kv.flags() & CachedManifold::CCD_CONTACT != 0).collect();
        quick_sort(&mut all, |a, b| a.key() < b.key());
        all
    }

    /// Calls the listener for each contact that the next step did not have.
    fn contact_point_removed_callbacks(&self, on_contact_removed: &dyn Fn(&SubShapeIDPair)) {
        for kv in self.cached_manifolds.iter(&self.allocator).map(MKeyValue) {
            if kv.flags() & CachedManifold::CONTACT_PERSISTED == 0 {
                on_contact_removed(&kv.key());
            }
        }
    }

    /// Marks the cache as complete. The numbers are those of all allocators together.
    fn finalize(&self, num_body_pairs: u32, num_manifolds: u32) {
        debug_assert_eq!(self.cached_body_pairs.iter(&self.allocator).count(), num_body_pairs as usize);
        debug_assert_eq!(self.cached_manifolds.iter(&self.allocator).count(), num_manifolds as usize);
        self.is_finalized.store(true, Relaxed);
    }

    fn save_state(&self, stream: &mut StateRecorder, filter: &dyn StateRecorderFilter) -> Result<()> {
        let mut body_pairs = self.get_all_body_pairs_sorted();
        body_pairs.retain(|kv| filter.should_save_contact(kv.key().body_a, kv.key().body_b));
        (body_pairs.len() as u32).save_binary_state(stream)?;
        for kv in body_pairs {
            kv.key().save_binary_state(stream)?;
            let pair = kv.get();
            pair.save_binary_state(stream)?;

            let manifolds = self.get_all_manifolds_sorted(&pair);
            (manifolds.len() as u32).save_binary_state(stream)?;
            for kv in manifolds {
                kv.key().save_binary_state(stream)?;
                let manifold = kv.get();
                debug_assert!(manifold.flags & CachedManifold::CCD_CONTACT == 0);
                (manifold.contact_points.len() as u16).save_binary_state(stream)?;
                manifold.save_binary_state(stream)?;
                manifold.contact_points.iter().try_for_each(|point| point.save_binary_state(stream))?;
            }
        }

        let mut manifolds = self.get_all_ccd_manifolds_sorted();
        manifolds.retain(|kv| filter.should_save_contact(kv.key().body1_id, kv.key().body2_id));
        (manifolds.len() as u32).save_binary_state(stream)?;
        manifolds.iter().try_for_each(|kv| kv.key().save_binary_state(stream))
    }

    /// Adds the entries of `stream`. When it validates, it compares them with `read_cache`.
    fn restore_state(
        &self,
        read_cache: &Self,
        stream: &mut StateRecorder,
        filter: &dyn StateRecorderFilter,
    ) -> Result<()> {
        let (is_validating, is_last_part) = (stream.is_validating, stream.is_last_part);
        let stream = &mut StreamIn::without_factory(stream);
        let mut allocator = self.get_contact_allocator();
        let create_manifold = |allocator: &mut ContactAllocator, key: &SubShapeIDPair, manifold: &CachedManifold| {
            let hash = key.get_hash();
            if self.cached_manifolds.find(&self.allocator, MKeyValue::words(key), hash).is_some() {
                return Err(invalid("A contact is there twice"));
            }
            let kv = allocator.create_manifold(key, hash, manifold);
            Ok(kv.ok_or(ErrorKind::StorageFull)?.handle())
        };

        // The old values are only for validation
        let old_body_pairs = if is_validating { read_cache.get_all_body_pairs_sorted() } else { Vec::new() };
        let mut num_body_pairs = old_body_pairs.len() as u32;
        num_body_pairs.restore_binary_state(stream)?;
        for i in 0..num_body_pairs as usize {
            let old = old_body_pairs.get(i);
            let (mut body_pair_key, mut pair) = old.map(|kv| (kv.key(), kv.get())).unwrap_or_default();
            body_pair_key.restore_binary_state(stream)?;
            let old_manifolds = old.map(|_| read_cache.get_all_manifolds_sorted(&pair)).unwrap_or_default();
            pair.restore_binary_state(stream)?;
            pair.first_cached_manifold = INVALID_MANIFOLD_HANDLE;

            // `None` skips the contacts of this pair
            let mut body_pair = None;
            if filter.should_restore_contact(body_pair_key.body_a, body_pair_key.body_b) {
                let hash = body_pair_key.get_hash();
                if self.cached_body_pairs.find(&self.allocator, BPKeyValue::words(&body_pair_key), hash).is_some() {
                    return Err(invalid("A body pair is there twice"));
                }
                let kv = allocator.create_body_pair(&body_pair_key, hash, &pair);
                body_pair = Some(kv.ok_or(ErrorKind::StorageFull)?);
            }

            let mut num_manifolds = old_manifolds.len() as u32;
            num_manifolds.restore_binary_state(stream)?;
            for j in 0..num_manifolds as usize {
                let old = old_manifolds.get(j);
                let (mut key, mut manifold) = old.map(|kv| (kv.key(), kv.get())).unwrap_or_default();
                key.restore_binary_state(stream)?;
                let mut num_contact_points = manifold.contact_points.len() as u16;
                num_contact_points.restore_binary_state(stream)?;
                // C++ does not check these. The solver has space for 4 points and needs one
                if (BodyPair { body_a: key.body1_id, body_b: key.body2_id }) != body_pair_key {
                    return Err(invalid("A contact of other bodies"));
                }
                if !(1..=MAX_CONTACT_POINTS).contains(&num_contact_points.into()) {
                    return Err(invalid("Not a number of contact points"));
                }
                manifold.contact_points.resize(num_contact_points.into());
                manifold.restore_binary_state(stream)?;
                manifold.contact_points.iter_mut().try_for_each(|point| point.restore_binary_state(stream))?;
                if let Some(body_pair) = body_pair {
                    manifold.next_with_same_body_pair = body_pair.get().first_cached_manifold;
                    body_pair.set_first_cached_manifold(create_manifold(&mut allocator, &key, &manifold)?);
                }
            }
        }

        let old_manifolds = if is_validating { read_cache.get_all_ccd_manifolds_sorted() } else { Vec::new() };
        let mut num_manifolds = old_manifolds.len() as u32;
        num_manifolds.restore_binary_state(stream)?;
        for j in 0..num_manifolds as usize {
            let mut key = old_manifolds.get(j).map(MKeyValue::key).unwrap_or_default();
            key.restore_binary_state(stream)?;
            if filter.should_restore_contact(key.body1_id, key.body2_id) {
                create_manifold(&mut allocator, &key, &CachedManifold::ccd_contact())?;
            }
        }
        self.is_finalized.store(is_last_part, Relaxed);
        Ok(())
    }
}

/// The contacts of the last step to read from, and those of this step to write to. In C++ these are members of
/// `ContactConstraintManager`.
///
/// Jobs get [`step`](Self::step) at the start of a step and use it until the end, also after [`finalize`](Self::finalize).
/// A job can keep the guard of a cache: only `finalize` and `restore_state` wait for it, and they run when no job of the
/// step uses the read cache.
pub struct ManifoldCaches {
    caches: [RwLock<ManifoldCache>; 2],
    /// Counts the steps. The lowest bit is C++ `mCacheWriteIdx`.
    step: AtomicU32,
}

impl ManifoldCaches {
    /// C++ `ContactConstraintManager::Init`. Numbers above the limits become the limits.
    pub fn new(max_body_pairs: u32, max_contact_constraints: u32) -> Self {
        let max_body_pairs = max_body_pairs.min(MAX_BODY_PAIRS_LIMIT);
        // The hash map needs 4 buckets
        let max_contact_constraints = max_contact_constraints.clamp(4, MAX_CONTACT_CONSTRAINTS_LIMIT);
        let cache = || RwLock::new(ManifoldCache::new(max_body_pairs, max_contact_constraints));
        let caches = Self { caches: [cache(), cache()], step: AtomicU32::new(0) };
        caches.read(0).finalize(0, 0);
        caches
    }

    /// The number of the current step.
    pub fn step(&self) -> u32 {
        // Acquire: pairs with the Release in `next_step`, for a thread that is not a job.
        self.step.load(Acquire)
    }

    fn next_step(&self, step: u32) {
        // Release: whoever sees the new number also sees the contacts of the last step.
        self.step.store(step.wrapping_add(1), Release);
    }

    fn lock(&self, step: u32) -> RwLockReadGuard<'_, ManifoldCache> {
        self.caches[step as usize & 1].read().unwrap_or_else(PoisonError::into_inner)
    }

    fn lock_mut(&self, step: u32) -> RwLockWriteGuard<'_, ManifoldCache> {
        self.caches[step as usize & 1].write().unwrap_or_else(PoisonError::into_inner)
    }

    /// The cache for the contacts of this step.
    pub fn write(&self, step: u32) -> RwLockReadGuard<'_, ManifoldCache> {
        self.lock(step)
    }

    /// The cache with the contacts of the step before this one.
    pub fn read(&self, step: u32) -> RwLockReadGuard<'_, ManifoldCache> {
        self.lock(step ^ 1)
    }

    /// The cache of the last complete step, for a thread that is not a job.
    fn read_last(&self) -> RwLockReadGuard<'_, ManifoldCache> {
        loop {
            let step = self.step();
            let cache = self.read(step);
            // If `finalize` cleared the cache before we got the lock, then the lock also shows us the new number.
            if step == self.step() {
                return cache;
            }
        }
    }

    /// Ends the step: the write cache becomes the read cache. Calls the listener for the contacts that ended, and clears
    /// the old read cache. C++ `FinalizeContactCacheAndCallContactPointRemovedCallbacks`.
    ///
    /// The numbers are those of all allocators of the step together.
    pub fn finalize(
        &self,
        num_body_pairs: u32,
        num_manifolds: u32,
        on_contact_removed: Option<&dyn Fn(&SubShapeIDPair)>,
    ) {
        let step = self.step();
        self.write(step).finalize(num_body_pairs, num_manifolds);
        self.next_step(step);
        if let Some(on_contact_removed) = on_contact_removed {
            self.read(step).contact_point_removed_callbacks(on_contact_removed);
        }
        let mut old_read_cache = self.lock_mut(step ^ 1);
        old_read_cache.clear();
        old_read_cache.prepare(num_body_pairs, num_manifolds);
    }

    /// If two bodies had a contact in the last step. At least one of them must be active, because only then contacts are
    /// detected.
    pub fn were_bodies_in_contact(&self, body1_id: BodyID, body2_id: BodyID) -> bool {
        let key = BodyPair { body_a: body1_id.min(body2_id), body_b: body1_id.max(body2_id) };
        let cache = self.read_last();
        // A pair without a manifold only tells that there is no collision
        let pair = cache.find_body_pair(&key, key.get_hash());
        pair.is_some_and(|kv| kv.get().first_cached_manifold != INVALID_MANIFOLD_HANDLE)
    }

    /// Removes all contacts, for example after a panic in a step.
    pub fn clear(&self) {
        let step = self.step();
        self.lock_mut(step).clear();
        // One guard for both: another thread must not see a read cache that is not finalized
        let mut read_cache = self.lock_mut(step ^ 1);
        read_cache.clear();
        read_cache.finalize(0, 0);
    }

    /// Saves the contacts of the last step.
    pub fn save_state(&self, stream: &mut StateRecorder, filter: &dyn StateRecorderFilter) -> Result<()> {
        self.read_last().save_state(stream, filter)
    }

    /// Replaces the contacts of the last step by those of `stream`, after its last part.
    ///
    /// Errors: `StorageFull` if this system has less space than the saved one, and those of damaged data. The contacts of
    /// the last step then do not change, and all parts that were restored before are gone.
    pub fn restore_state(&self, stream: &mut StateRecorder, filter: &dyn StateRecorderFilter) -> Result<()> {
        let step = self.step();
        let result = self.write(step).restore_state(&self.read(step), stream, filter);
        if result.is_ok() {
            if !stream.is_last_part {
                return result;
            }
            self.next_step(step);
        }
        self.lock_mut(self.step()).clear();
        result
    }
}
