// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::sync::{AtomicU32, Ordering::*};

const INVALID: u32 = u32::MAX;

/// The storage of the entries of one or more [`LockFreeHashMap`]s.
///
/// Sizes and offsets are in bytes, as in C++, so that both are full at the same entry. Only an access divides by 4.
pub struct LFHMAllocator {
    words: Box<[AtomicU32]>,
    size_bytes: u32,
    write_offset: AtomicU32,
}

impl LFHMAllocator {
    /// C++ `Init`. The last 16 MB below 4 GB are not used: there the write offset of C++ can wrap around, and
    /// new entries overwrite the old ones.
    pub fn new(size_bytes: u32) -> Self {
        let size_bytes = size_bytes.min(u32::MAX << 24);
        Self {
            // In a release build the compiler removes this loop. Then the system adds the zeroed pages when they are used.
            words: vec![0; size_bytes as usize / 4].into_iter().map(AtomicU32::new).collect(),
            size_bytes,
            write_offset: AtomicU32::new(0),
        }
    }

    /// Frees all entries. Clear the maps too.
    pub fn clear(&mut self) {
        self.write_offset = AtomicU32::new(0);
    }

    #[inline]
    fn words(&self, offset: u32) -> &[AtomicU32] {
        &self.words[offset as usize / 4..]
    }
}

/// Takes large blocks from a [`LFHMAllocator`] and hands them out in parts. Each thread has its own.
pub struct LFHMAllocatorContext<'a> {
    allocator: &'a LFHMAllocator,
    block_size: u32,
    begin: u32,
    end: u32,
}

impl<'a> LFHMAllocatorContext<'a> {
    /// The block size is in bytes.
    pub fn new(allocator: &'a LFHMAllocator, block_size: u32) -> Self {
        debug_assert!(block_size.is_multiple_of(4));
        Self { allocator, block_size, begin: 0, end: 0 }
    }

    /// C++ `LFHMAllocator::Allocate`.
    fn next_block(&mut self) {
        let LFHMAllocator { size_bytes, ref write_offset, .. } = *self.allocator;
        // Relaxed: only the uniqueness of the block counts. The load keeps the offset from wrapping around when threads
        // go on after the storage is full.
        if write_offset.load(Relaxed) >= size_bytes {
            return;
        }
        let begin = write_offset.fetch_add(self.block_size, Relaxed);
        // A block that directly follows the old one extends it
        if begin != self.end {
            self.begin = begin.min(size_bytes);
        }
        self.end = (begin + self.block_size).min(size_bytes);
    }

    /// Returns the offset of `size` bytes that only the caller uses.
    fn allocate(&mut self, size: u32, alignment: u32) -> Option<u32> {
        let mut offset = self.begin.next_multiple_of(alignment);
        if self.end < offset + size {
            self.next_block();
            offset = self.begin.next_multiple_of(alignment);
            if self.end < offset + size {
                return None;
            }
        }
        self.begin = offset + size;
        Some(offset)
    }
}

/// An entry of a [`LockFreeHashMap`]: `KEY_WORDS` words, the offset of the next entry in the bucket, then the value.
#[derive(Clone, Copy)]
pub struct KeyValue<'a, const KEY_WORDS: usize> {
    words: &'a [AtomicU32],
    handle: u32,
}

impl<'a, const KEY_WORDS: usize> KeyValue<'a, KEY_WORDS> {
    /// C++ `LockFreeHashMap::ToHandle`: a number for [`LockFreeHashMap::from_handle`]. It is never `u32::MAX`.
    #[inline]
    pub fn handle(&self) -> u32 {
        self.handle
    }

    /// The key.
    #[inline]
    pub fn key(&self) -> [u32; KEY_WORDS] {
        std::array::from_fn(|i| self.words[i].load(Relaxed))
    }

    #[inline]
    fn next(&self) -> &'a AtomicU32 {
        &self.words[KEY_WORDS]
    }

    /// The value. The slice is longer than the value, because only the value knows its size.
    ///
    /// `Relaxed` is right for what `init` of [`LockFreeHashMap::create`] wrote. Words that are written later are for the
    /// same thread, or for others after a barrier between the jobs.
    /// If threads change parts of one word, such as the flags of a manifold beside its number of points, use `fetch_or`.
    #[inline]
    pub fn value(&self) -> &'a [AtomicU32] {
        &self.words[KEY_WORDS + 1..]
    }
}

/// A hash map with a fixed number of buckets and fixed storage. Threads can insert and find at the same time.
///
/// Key and value are words. `ALIGNMENT` is C++ `alignof(KeyValue)`; it decides when the storage is full. Every call must
/// get the same allocator: C++ keeps a reference to it, but here one struct can own the allocator and its maps.
pub struct LockFreeHashMap<const KEY_WORDS: usize, const ALIGNMENT: u32> {
    /// The offset of the newest entry in each bucket.
    buckets: Box<[AtomicU32]>,
    num_buckets: u32,
}

impl<const KEY_WORDS: usize, const ALIGNMENT: u32> LockFreeHashMap<KEY_WORDS, ALIGNMENT> {
    /// C++ `Init`. The number of buckets must be a power of 2 and at least 4.
    pub fn new(max_buckets: u32) -> Self {
        let mut map =
            Self { buckets: (0..max_buckets).map(|_| AtomicU32::new(INVALID)).collect(), num_buckets: max_buckets };
        map.set_num_buckets(max_buckets);
        map
    }

    /// Removes all entries.
    pub fn clear(&mut self) {
        self.buckets[..self.num_buckets as usize].fill_with(|| AtomicU32::new(INVALID));
    }

    /// The largest number of buckets that [`set_num_buckets`](Self::set_num_buckets) allows.
    pub fn max_buckets(&self) -> u32 {
        self.buckets.len() as u32
    }

    /// Changes the number of buckets of an empty map: a power of 2, at least 4.
    pub fn set_num_buckets(&mut self, num_buckets: u32) {
        debug_assert!(self.buckets.iter().all(|b| b.load(Relaxed) == INVALID), "the map is not empty");
        debug_assert!(num_buckets <= self.max_buckets() && num_buckets >= 4 && num_buckets.is_power_of_two());
        self.num_buckets = num_buckets;
    }

    #[inline]
    fn bucket(&self, hash: u64) -> &AtomicU32 {
        &self.buckets[hash as usize & (self.num_buckets as usize - 1)]
    }

    /// Inserts a new key, or returns `None` when the storage is full. `init` gets the `value_words` words of the value.
    /// They hold old data, so the caller must write all of them, here or later; what `init` writes is there for every thread that finds the entry.
    pub fn create<'a>(
        &self,
        context: &mut LFHMAllocatorContext<'a>,
        key: [u32; KEY_WORDS],
        hash: u64,
        value_words: u32,
        init: impl FnOnce(&[AtomicU32]),
    ) -> Option<KeyValue<'a, KEY_WORDS>> {
        debug_assert!(self.find(context.allocator, key, hash).is_none(), "the key exists");
        let size = (KEY_WORDS as u32 + 1 + value_words) * 4;
        debug_assert!(size.is_multiple_of(ALIGNMENT), "sizeof(KeyValue) has padding");
        let handle = context.allocate(size, ALIGNMENT)?;
        let entry = self.from_handle(context.allocator, handle);
        // Relaxed: no one else knows these words before the exchange below.
        for (word, k) in entry.words.iter().zip(key) {
            word.store(k, Relaxed);
        }
        init(&entry.value()[..value_words as usize]);

        let bucket = self.bucket(hash);
        // Relaxed: we store the old head, but do not look at its entry.
        let mut head = bucket.load(Relaxed);
        loop {
            entry.next().store(head, Relaxed);
            // Release: publishes the words above. Whoever sees this entry also sees the older ones in the bucket, because
            // an RMW continues the release sequences of their exchanges.
            match bucket.compare_exchange_weak(head, handle, Release, Relaxed) {
                Ok(_) => return Some(entry),
                Err(h) => head = h,
            }
        }
    }

    /// Finds an entry. This is a plain loop because the iterator of [`iter`](Self::iter) made it 1.5 times slower.
    #[inline]
    pub fn find<'a>(
        &self,
        allocator: &'a LFHMAllocator,
        key: [u32; KEY_WORDS],
        hash: u64,
    ) -> Option<KeyValue<'a, KEY_WORDS>> {
        // Acquire: pairs with the Release in `create` of every entry in this bucket. `next` never changes after that.
        let mut handle = self.bucket(hash).load(Acquire);
        while handle != INVALID {
            let entry = self.from_handle(allocator, handle);
            let head = &entry.words[..=KEY_WORDS];
            if head.iter().zip(key).all(|(word, k)| word.load(Relaxed) == k) {
                return Some(entry);
            }
            handle = head[KEY_WORDS].load(Relaxed);
        }
        None
    }

    /// The entry with this [handle](KeyValue::handle).
    #[inline]
    pub fn from_handle<'a>(&self, allocator: &'a LFHMAllocator, handle: u32) -> KeyValue<'a, KEY_WORDS> {
        KeyValue { words: allocator.words(handle), handle }
    }

    /// C++ `begin`, `end` and `GetAllKeyValues`: all entries, by bucket and in a bucket the newest first. Entries that
    /// other threads add meanwhile may be missing.
    pub fn iter<'a>(&'a self, allocator: &'a LFHMAllocator) -> impl Iterator<Item = KeyValue<'a, KEY_WORDS>> {
        let entry = move |handle| (handle != INVALID).then(|| self.from_handle(allocator, handle));
        self.buckets[..self.num_buckets as usize].iter().flat_map(move |bucket| {
            // Acquire: as in `find`.
            std::iter::successors(entry(bucket.load(Acquire)), move |e| entry(e.next().load(Relaxed)))
        })
    }
}
