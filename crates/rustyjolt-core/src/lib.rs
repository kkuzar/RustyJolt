// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Containers, hashes, sorts and threads of RustyJolt. Most users need only the job systems:
//! [`JobSystemThreadPool`] or [`JobSystemSingleThreaded`].
//!
//! These parts of C++ exist in the standard library: `Array` is `Vec`, `ScopeExit` is `Drop`, `StringFormat` is
//! `format!`, `ConvertToString` is `to_string`, `StringReplace` is `str::replace`, `StringToVector` is `str::split`,
//! `VectorToString` is `join`, `ToLower` is `to_ascii_lowercase` and `NibbleToBinary` is `{:04b}`.
//!
//! With the feature `profile`, `profiler` measures the parts of a step. The feature `double-precision` changes nothing
//! here.

mod binary_heap;
mod fixed_size_free_list;
mod hash_combine;
mod insertion_sort;
mod job_system;
mod job_system_thread_pool;
mod lock_free_hash_map;
#[cfg(all(feature = "profile", not(loom)))]
pub mod profiler;
mod quick_sort;
mod static_array;
pub mod sync;
mod unordered_map;

pub use binary_heap::{binary_heap_pop, binary_heap_push};
pub use fixed_size_free_list::{Batch, FixedSizeFreeList};
pub use hash_combine::{HASH_SEED, Hash, hash_bytes, hash_combine, hash_combine_args, hash64};
pub use insertion_sort::insertion_sort;
pub use job_system::{Barrier, JobHandle, JobPanic, JobScope, JobSystem, JobSystemSingleThreaded};
pub use job_system_thread_pool::JobSystemThreadPool;
pub use lock_free_hash_map::{KeyValue, LFHMAllocator, LFHMAllocatorContext, LockFreeHashMap};
pub use quick_sort::quick_sort;
pub use static_array::StaticArray;
pub use unordered_map::{UnorderedMap, UnorderedSet};

/// Measures from here to the end of the scope, under a name that is a `&'static str`. Without the feature `profile` of this
/// crate it is nothing. C++: `JPH_PROFILE`.
#[cfg(all(feature = "profile", not(loom)))]
#[macro_export]
macro_rules! profile {
    ($name:expr) => {
        let _measurement = $crate::profiler::ProfileMeasurement::new($name);
    };
}

/// Measures from here to the end of the scope, under a name that is a `&'static str`. Without the feature `profile` of this
/// crate it is nothing. C++: `JPH_PROFILE`.
#[cfg(not(all(feature = "profile", not(loom))))]
#[macro_export]
macro_rules! profile {
    ($name:expr) => {};
}
