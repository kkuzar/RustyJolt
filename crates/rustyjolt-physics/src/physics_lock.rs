// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Finds deadlocks: a callback that calls a locking function of its own system panics, and also locks in the wrong
//! order. It knows only the locks of its own thread, so it cannot see a thread that has a lock and waits for the end of
//! another thread that needs it.

use std::cell::RefCell;
use std::marker::PhantomData;
use std::sync::{
    MutexGuard,
    atomic::{AtomicU64, Ordering::Relaxed},
};

/// The locks of a physics system. A thread that has one may only take a higher one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u32)]
#[allow(missing_docs)]
pub enum EPhysicsLockTypes {
    BroadPhaseQuery = 1 << 0,
    PerBody = 1 << 1,
    BodiesList = 1 << 2,
    BroadPhaseUpdate = 1 << 3,
    ConstraintsList = 1 << 4,
    ActiveBodiesList = 1 << 5,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mark {
    Lock(EPhysicsLockTypes),
    Step,
    Job,
    ActivationCallback,
    Query,
}

thread_local! {
    /// What this thread does now, in all systems.
    static MARKS: RefCell<Vec<(PhysicsLockContext, Mark)>> = const { RefCell::new(Vec::new()) };
}

/// The number of a physics system. Each [`BodyManager`](crate::BodyManager) makes one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhysicsLockContext(u64);

impl PhysicsLockContext {
    /// A number that no other system has.
    pub fn unique() -> Self {
        // Not from `rustyjolt_core::sync`: the atomics of loom cannot be static
        static NEXT: AtomicU64 = AtomicU64::new(0);
        Self(NEXT.fetch_add(1, Relaxed))
    }

    fn enter(self, mark: Mark) -> Scope {
        // Loom runs all its threads on one real thread, and finds deadlocks itself
        if !cfg!(loom) {
            MARKS.with_borrow_mut(|marks| marks.push((self, mark)));
        }
        Scope(self, mark, PhantomData)
    }

    fn has(self, mark: Mark) -> bool {
        MARKS.with_borrow(|marks| marks.contains(&(self, mark)))
    }

    /// Marks this thread as one that runs a job of `PhysicsSystem::update` or calls it.
    pub fn enter_step(self) -> StepScope {
        StepScope(self.enter(Mark::Step))
    }

    /// Marks this thread as one that runs a job of `PhysicsSystem::update`, in addition to [`enter_step`](Self::enter_step).
    pub fn enter_job(self) -> StepScope {
        StepScope(self.enter(Mark::Job))
    }

    /// If this thread runs a job of `PhysicsSystem::update`.
    pub fn is_in_job(self) -> bool {
        self.has(Mark::Job)
    }

    /// Marks this thread as one that calls a [`BodyActivationListener`](crate::BodyActivationListener).
    pub fn enter_activation_callback(self) -> StepScope {
        StepScope(self.enter(Mark::ActivationCallback))
    }

    /// Marks this thread as one that runs a query of the broad phase.
    pub fn enter_query(self) -> StepScope {
        StepScope(self.enter(Mark::Query))
    }

    /// Panics in a collector of the broad phase, for a function that waits for the queries.
    #[track_caller]
    pub fn check_query(self, function: &str) {
        assert!(
            !self.has(Mark::Query),
            "`{function}` waits for the end of all queries, but this thread runs a collector of a query of the same \
             system; do it after the query"
        );
    }

    /// Panics when this thread runs a callback of this system. `function` is the name for the message, such as
    /// `BodyInterface::add_body`.
    #[track_caller]
    pub fn check(self, function: &str) {
        self.check_activation(function);
        assert!(
            !self.has(Mark::Step),
            "`{function}` locks a part of the physics system, but this thread runs a callback of \
             `PhysicsSystem::update` of the same system; use the context of the callback"
        );
    }

    /// Panics when this thread runs a [`BodyActivationListener`](crate::BodyActivationListener) of this system.
    #[track_caller]
    pub fn check_activation(self, function: &str) {
        assert!(
            !self.has(Mark::ActivationCallback),
            "`{function}` locks a part of the physics system, but this thread runs a `BodyActivationListener` of the \
             same system; do it after the callback"
        );
    }

    /// Panics when this thread has this lock or a higher one. C++ checks it only in debug builds. Call it before the lock
    /// and drop the result with it.
    #[track_caller]
    pub fn lock(self, lock: EPhysicsLockTypes) -> LockScope {
        let held = MARKS.with_borrow(|marks| {
            let locks = marks.iter().filter_map(|&(context, mark)| match mark {
                Mark::Lock(held) if context == self && held >= lock => Some(held),
                _ => None,
            });
            locks.max()
        });
        if let Some(held) = held {
            panic!("this thread takes the lock `{lock:?}` while it has `{held:?}`, which can cause a deadlock");
        }
        LockScope(self.enter(Mark::Lock(lock)))
    }
}

/// Removes its mark. It must stay in its thread, like a guard of a lock.
struct Scope(PhysicsLockContext, Mark, PhantomData<MutexGuard<'static, ()>>);

impl Drop for Scope {
    fn drop(&mut self) {
        MARKS.with_borrow_mut(|marks| {
            if let Some(i) = marks.iter().rposition(|&mark| mark == (self.0, self.1)) {
                marks.swap_remove(i);
            }
        });
    }
}

/// The mark of [`PhysicsLockContext::enter_step`], which `drop` removes.
#[must_use]
pub struct StepScope(#[expect(dead_code)] Scope);

/// The mark of [`PhysicsLockContext::lock`], which `drop` removes.
#[must_use]
pub struct LockScope(#[expect(dead_code)] Scope);
