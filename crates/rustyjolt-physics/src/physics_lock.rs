// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

//! Finds deadlocks: a callback that calls a locking function of its own system panics, and in debug builds also locks
//! in the wrong order.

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

/// The number of a physics system. Each [`BodyManager`](crate::BodyManager) makes one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhysicsLockContext(u64);

impl PhysicsLockContext {
    /// A number that no other system has.
    pub fn unique() -> Self {
        todo!()
    }

    /// Marks this thread as one that runs a job of `PhysicsSystem::update` or calls it.
    pub fn enter_step(self) -> StepScope {
        todo!()
    }

    /// Marks this thread as one that calls a [`BodyActivationListener`](crate::BodyActivationListener).
    pub fn enter_activation_callback(self) -> StepScope {
        todo!()
    }

    /// Panics when this thread runs a callback of this system. `function` is the name for the message, such as
    /// `BodyInterface::add_body`.
    pub fn check(self, function: &str) {
        todo!()
    }

    /// Panics when this thread runs a [`BodyActivationListener`](crate::BodyActivationListener) of this system.
    pub fn check_activation(self, function: &str) {
        todo!()
    }

    /// Checks the order of the locks in debug builds. Call it before the lock and drop the result with it.
    pub fn lock(self, lock: EPhysicsLockTypes) -> LockScope {
        todo!()
    }
}

/// The mark of [`PhysicsLockContext::enter_step`], which `drop` removes.
#[must_use]
pub struct StepScope(PhysicsLockContext);

impl Drop for StepScope {
    fn drop(&mut self) {
        todo!()
    }
}

/// The mark of [`PhysicsLockContext::lock`], which `drop` removes.
#[must_use]
pub struct LockScope(PhysicsLockContext, EPhysicsLockTypes);

impl Drop for LockScope {
    fn drop(&mut self) {
        todo!()
    }
}
