// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::sync::{AtomicU32, AtomicU64, Ordering::*};

const INVALID: u32 = u32::MAX;

/// Starts a cache line, as the pages of C++ do. A quad tree node of 124 bytes and its link fill two lines.
#[repr(align(64))]
struct Slot<T> {
    object: T,
    /// The next free object, or the object's own index while it is in use.
    next: AtomicU32,
}

/// A fixed pool of objects that threads allocate and free without locks.
///
/// All objects exist from the start until the list is dropped, and everyone may read them at any time: Jolt does so too,
/// in the job queue and during a walk through the quad tree. So `T` consists of atomics or locks. Allocating
/// only hands out an index that no one else gets; its owner sets the object to its first state. C++ allocates pages when
/// it needs them. Here the memory is there at once: no lock, and no check in [`get`](Self::get).
///
/// The C++ destructor asserts that all objects were freed. Here nothing leaks if they were not, so there is no check.
// `proofs/lean/FreeList.lean` is a model of this code: change both.
pub struct FixedSizeFreeList<T> {
    slots: Box<[Slot<T>]>,
    /// The index of the first free object in the low half. The high half counts the changes, against the ABA problem.
    first_free_and_tag: AtomicU64,
    first_never_used: AtomicU32,
}

/// Objects that are freed together by one atomic operation: the first and the last of a linked list.
#[derive(Debug, Default)]
pub struct Batch(Option<(u32, u32)>);

impl Batch {
    /// C++ `mNumObjects == 0`.
    pub fn is_empty(&self) -> bool {
        self.0.is_none()
    }
}

/// C++ takes the tag from a separate counter. The old tag plus 1 is as good and needs one atomic operation less.
fn with_next_tag(index: u32, old: u64) -> u64 {
    u64::from(index) | ((old >> 32) + 1) << 32
}

impl<T> FixedSizeFreeList<T> {
    /// C++ `Init`. The number of objects is rounded up to whole pages, to run out at the same moment as C++.
    pub fn new(max_objects: u32, page_size: u32, object: impl Fn() -> T) -> Self {
        debug_assert!(page_size.is_power_of_two());
        let slot = |_| Slot { object: object(), next: AtomicU32::new(INVALID) };
        Self {
            slots: (0..max_objects.next_multiple_of(page_size)).map(slot).collect(),
            first_free_and_tag: AtomicU64::new(INVALID.into()),
            first_never_used: AtomicU32::new(0),
        }
    }

    /// The object with this index.
    #[inline]
    pub fn get(&self, index: u32) -> &T {
        &self.slots[index as usize].object
    }

    #[inline]
    fn next(&self, index: u32) -> &AtomicU32 {
        &self.slots[index as usize].next
    }

    /// Returns the index of an object that is now the caller's, or `None` if all are in use. The object is as its last
    /// owner left it.
    pub fn construct_object(&self) -> Option<u32> {
        // Acquire, here and when the exchange fails: pairs with the Release of the thread that freed this object. It
        // makes `next` and the last writes to the object visible.
        let mut head = self.first_free_and_tag.load(Acquire);
        while head as u32 != INVALID {
            let index = head as u32;
            // If another thread took this object, `next` may be anything. Then the tag has changed and the exchange fails.
            let next = self.next(index).load(Relaxed);
            // Relaxed: this publishes nothing. An RMW does not end the release sequences of the threads that freed the
            // objects further down the list.
            match self.first_free_and_tag.compare_exchange_weak(head, with_next_tag(next, head), Relaxed, Acquire) {
                Ok(_) => {
                    self.next(index).store(index, Relaxed);
                    return Some(index);
                }
                Err(h) => head = h,
            }
        }
        // Relaxed: only the uniqueness counts. Without the load, 2^32 calls on a full list would wrap the counter, as in
        // C++, and hand out objects that are in use.
        let is_valid = |&i: &u32| (i as usize) < self.slots.len();
        Some(self.first_never_used.load(Relaxed)).filter(is_valid)?;
        let index = Some(self.first_never_used.fetch_add(1, Relaxed)).filter(is_valid)?;
        self.next(index).store(index, Relaxed);
        Some(index)
    }

    /// Gives an object back.
    pub fn destruct_object(&self, index: u32) {
        let mut batch = Batch::default();
        self.add_object_to_batch(&mut batch, index);
        self.destruct_object_batch(batch);
    }

    /// Links an object into a batch. It stays readable and unchanged until another thread gets it after
    /// [`destruct_object_batch`](Self::destruct_object_batch).
    pub fn add_object_to_batch(&self, batch: &mut Batch, index: u32) {
        debug_assert_eq!(self.next(index).load(Relaxed), index, "the object is already free");
        self.next(index).store(INVALID, Relaxed);
        if let Some((_, last)) = batch.0 {
            self.next(last).store(index, Relaxed);
        }
        batch.0 = Some((batch.0.map_or(index, |(first, _)| first), index));
    }

    /// Gives all objects of a batch back.
    pub fn destruct_object_batch(&self, batch: Batch) {
        let Some((first, last)) = batch.0 else { return };
        let mut head = self.first_free_and_tag.load(Relaxed);
        loop {
            self.next(last).store(head as u32, Relaxed);
            // Release: publishes the links of the batch and all earlier writes to its objects.
            match self.first_free_and_tag.compare_exchange_weak(head, with_next_tag(first, head), Release, Relaxed) {
                Ok(_) => return,
                Err(h) => head = h,
            }
        }
    }
}
