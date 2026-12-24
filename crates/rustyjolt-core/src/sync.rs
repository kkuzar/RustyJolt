// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The only place that names atomics and locks. `--cfg loom` replaces them with the model checker loom.
//! For exclusive access assign a new atomic: loom has no `get_mut`.

use std::sync::PoisonError;

#[cfg(loom)]
pub use loom::{
    sync::{Arc, Condvar, Mutex, RwLock, RwLockReadGuard, RwLockWriteGuard, atomic::Ordering},
    thread, thread_local,
};
#[cfg(loom)]
pub use model::{AtomicBool, AtomicU32, AtomicU64};
#[cfg(not(loom))]
pub use std::{
    sync::{
        Arc, Condvar, Mutex, RwLock, RwLockReadGuard, RwLockWriteGuard, atomic::AtomicBool, atomic::AtomicU32,
        atomic::AtomicU64, atomic::Ordering,
    },
    thread, thread_local,
};

#[cfg(loom)]
pub use loom::sync::MutexGuard;
#[cfg(not(loom))]
pub use std::sync::MutexGuard;

#[cfg(not(loom))]
use std::sync::TryLockError;

/// How often a lock is tried before the thread sleeps.
#[cfg(not(loom))]
pub(crate) const SPINS: u32 = 300;

/// Locks a mutex whose data stays consistent when a thread panics, so that poison has no meaning. Tries it for a short
/// time first: most locks are held for less than a microsecond, and to sleep and wake up takes much longer.
#[inline]
pub fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    #[cfg(not(loom))]
    for _ in 0..SPINS {
        match mutex.try_lock() {
            Ok(guard) => return guard,
            Err(TryLockError::Poisoned(error)) => return error.into_inner(),
            Err(TryLockError::WouldBlock) => std::hint::spin_loop(),
        }
    }
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Loom 0.7.3 remembers only the last access to an atomic. In `load; compare_exchange` by one thread its own load hides
/// an earlier load by another thread, so loom never tries the exchange before that other load: a test can pass
/// because the reader always comes first. Here every access first does a relaxed RMW on a second atomic. Those all
/// depend on each other, so the last one is enough, and they do not synchronize anything.
#[cfg(loom)]
#[allow(missing_docs)]
mod model {
    use loom::sync::atomic::{self, Ordering};

    macro_rules! atomic {
        ($name:ident, $int:ty) => {
            #[derive(Debug, Default)]
            pub struct $name(atomic::$name, atomic::AtomicU32);

            impl $name {
                pub fn new(v: $int) -> Self {
                    Self(atomic::$name::new(v), atomic::AtomicU32::new(0))
                }
                fn order(&self) -> &atomic::$name {
                    self.1.fetch_add(0, Ordering::Relaxed);
                    &self.0
                }
                pub fn load(&self, o: Ordering) -> $int {
                    self.order().load(o)
                }
                pub fn store(&self, v: $int, o: Ordering) {
                    self.order().store(v, o)
                }
                pub fn compare_exchange(&self, old: $int, new: $int, s: Ordering, f: Ordering) -> Result<$int, $int> {
                    self.order().compare_exchange(old, new, s, f)
                }
                pub fn compare_exchange_weak(
                    &self,
                    old: $int,
                    new: $int,
                    s: Ordering,
                    f: Ordering,
                ) -> Result<$int, $int> {
                    self.order().compare_exchange_weak(old, new, s, f)
                }
                pub fn fetch_add(&self, v: $int, o: Ordering) -> $int {
                    self.order().fetch_add(v, o)
                }
                pub fn fetch_and(&self, v: $int, o: Ordering) -> $int {
                    self.order().fetch_and(v, o)
                }
                pub fn fetch_or(&self, v: $int, o: Ordering) -> $int {
                    self.order().fetch_or(v, o)
                }
                pub fn fetch_sub(&self, v: $int, o: Ordering) -> $int {
                    self.order().fetch_sub(v, o)
                }
            }
        };
    }
    atomic!(AtomicU32, u32);
    atomic!(AtomicU64, u64);

    /// Only what is used.
    #[derive(Debug)]
    pub struct AtomicBool(AtomicU32);

    impl AtomicBool {
        pub fn new(v: bool) -> Self {
            Self(AtomicU32::new(v.into()))
        }
        pub fn load(&self, o: Ordering) -> bool {
            self.0.load(o) != 0
        }
        pub fn store(&self, v: bool, o: Ordering) {
            self.0.store(v.into(), o)
        }
    }
}
