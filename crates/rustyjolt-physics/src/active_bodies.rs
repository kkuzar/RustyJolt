// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::physics_lock::{EPhysicsLockTypes, LockScope, PhysicsLockContext};
use crate::{Bodies, BodyArrays, BodyID, BodyStep, EBodyType, EMotionQuality, body_flags};
use rustyjolt_core::sync::{
    AtomicU32, Mutex, MutexGuard,
    Ordering::{Acquire, Relaxed, Release},
};
use rustyjolt_math::Vec3;
use std::sync::{Arc, PoisonError};

/// Gets a call when a body starts or stops moving. The user implements it.
///
/// The list of active bodies is locked during the call, and it can come from a job of the simulation. So functions of the
/// physics system that lock panic in it. A panic of the listener leaves the lists correct: the body has its new state, but
/// the bodies after it in the same call do not change.
pub trait BodyActivationListener: Send + Sync {
    /// The body was activated.
    fn on_body_activated(&self, id: BodyID, user_data: u64);

    /// The body went to sleep.
    fn on_body_deactivated(&self, id: BodyID, user_data: u64);
}

type Listener = Option<Arc<dyn BodyActivationListener>>;

/// The lists of the bodies that move, one for each [`EBodyType`]. In C++ this is a part of `BodyManager`.
pub struct ActiveBodies {
    context: PhysicsLockContext,
    /// The IDs. [`BodyArrays::get_index_in_active_bodies`] is the place of a body.
    ids: [Box<[AtomicU32]>; 2],
    /// Written with `Release`, after the ID.
    lengths: [AtomicU32; 2],
    num_ccd_bodies: AtomicU32,
    /// Locked by each change of the lists.
    listener: Mutex<Listener>,
}

impl ActiveBodies {
    /// Empty lists.
    pub fn new(max_bodies: u32) -> Self {
        let invalid = |_| AtomicU32::new(BodyID::INVALID.get_index_and_sequence_number());
        Self {
            context: PhysicsLockContext::unique(),
            ids: [(); 2].map(|()| (0..max_bodies).map(invalid).collect()),
            lengths: [(); 2].map(|()| AtomicU32::new(0)),
            num_ccd_bodies: AtomicU32::new(0),
            listener: Mutex::new(None),
        }
    }

    /// The [`BodyManager`](crate::BodyManager) uses the same.
    pub(crate) fn lock_context(&self) -> PhysicsLockContext {
        self.context
    }

    fn lock(&self, function: &str) -> (MutexGuard<'_, Listener>, LockScope) {
        self.context.check_activation(function);
        let scope = self.context.lock(EPhysicsLockTypes::ActiveBodiesList);
        (self.listener.lock().unwrap_or_else(PoisonError::into_inner), scope)
    }

    fn notify(&self, listener: &Listener, call: impl FnOnce(&dyn BodyActivationListener)) {
        if let Some(listener) = listener {
            let _scope = self.context.enter_activation_callback();
            call(&**listener);
        }
    }

    /// C++ calls it `AddBodyToActiveBodies`. The lists must be locked.
    fn add(&self, arrays: &BodyArrays, id: BodyID) {
        let index = id.get_index();
        let body_type = arrays.get_body_type(index) as usize;
        let length = self.lengths[body_type].load(Relaxed);
        arrays.set_index_in_active_bodies(index, length);
        self.ids[body_type][length as usize].store(id.get_index_and_sequence_number(), Relaxed);
        // `Release`, so that a job that reads the list without the lock only sees valid IDs
        self.lengths[body_type].fetch_add(1, Release);
        if arrays.get_motion_quality(index) == EMotionQuality::LinearCast {
            self.num_ccd_bodies.fetch_add(1, Relaxed);
        }
    }

    /// The last body gets the free place. C++ calls it `RemoveBodyFromActiveBodies`. The lists must be locked.
    fn remove(&self, arrays: &BodyArrays, id: BodyID) {
        let index = id.get_index();
        let body_type = arrays.get_body_type(index);
        let (ids, length) = (&self.ids[body_type as usize], &self.lengths[body_type as usize]);
        let last = length.load(Relaxed) - 1;
        let place = arrays.get_index_in_active_bodies(index);
        if place != last {
            // Another thread can read the index of the last body now, but it changes from one valid index to another
            let last_id = self.get(body_type, last);
            ids[place as usize].store(last_id.get_index_and_sequence_number(), Relaxed);
            debug_assert!(arrays.get_index_in_active_bodies(last_id.get_index()) == last);
            arrays.set_index_in_active_bodies(last_id.get_index(), place);
        }
        arrays.set_index_in_active_bodies(index, BodyArrays::INACTIVE_INDEX);
        length.fetch_sub(1, Release);
        if arrays.get_motion_quality(index) == EMotionQuality::LinearCast {
            self.num_ccd_bodies.fetch_sub(1, Relaxed);
        }
    }

    /// Adds bodies and resets their sleep timers. Ignores IDs without a body, static bodies and bodies that are not in the
    /// broad phase. C++ calls it `ActivateBodies`.
    pub fn activate(&self, bodies: Bodies, ids: &[BodyID]) {
        if !ids.is_empty() {
            self.activate_each(bodies.arrays(), ids.iter().filter_map(|&id| bodies.try_get(id)).map(BodyStep::new));
        }
    }

    /// As [`activate`](Self::activate), for bodies of `arrays`.
    pub(crate) fn activate_each<'a>(&self, arrays: &BodyArrays, bodies: impl Iterator<Item = BodyStep<'a>>) {
        let (listener, _scope) = self.lock("ActiveBodies::activate");
        for body in bodies.filter(|body| !body.is_static() && body.is_in_broad_phase()) {
            // Also when it is active, so that it does not go to sleep now
            body.reset_sleep_timer();
            if !body.is_active() {
                self.add(arrays, body.get_id());
                self.notify(&listener, |listener| listener.on_body_activated(body.get_id(), body.get_user_data()));
            }
        }
    }

    /// Removes bodies and sets their velocities to 0. The IDs must not be old. C++ calls it `DeactivateBodies`.
    pub fn deactivate(&self, arrays: &BodyArrays, ids: &[BodyID]) {
        if !ids.is_empty() {
            self.deactivate_each(arrays, ids.iter().copied().filter(|id| !id.is_invalid()));
        }
    }

    /// As [`deactivate`](Self::deactivate), for valid IDs.
    pub(crate) fn deactivate_each(&self, arrays: &BodyArrays, ids: impl Iterator<Item = BodyID>) {
        let (listener, _scope) = self.lock("ActiveBodies::deactivate");
        for id in ids {
            let index = id.get_index();
            if arrays.get_index_in_active_bodies(index) != BodyArrays::INACTIVE_INDEX {
                self.remove(arrays, id);
                arrays.set_island_index(index, BodyArrays::INACTIVE_INDEX);
                arrays.set_linear_velocity(index, Vec3::zero());
                arrays.set_angular_velocity(index, Vec3::zero());
                self.notify(&listener, |listener| listener.on_body_deactivated(id, arrays.get_user_data(index)));
            }
        }
    }

    /// Changes only the lists, without a call of the listener. An ID can be there twice.
    pub(crate) fn restore(&self, arrays: &BodyArrays, activate: &[BodyID], deactivate: &[BodyID]) {
        let (_listener, _scope) = self.lock("PhysicsSystem::restore_state");
        let is_active = |id: BodyID| arrays.get_index_in_active_bodies(id.get_index()) != BodyArrays::INACTIVE_INDEX;
        activate.iter().filter(|&&id| !is_active(id)).for_each(|&id| self.add(arrays, id));
        deactivate.iter().filter(|&&id| is_active(id)).for_each(|&id| self.remove(arrays, id));
    }

    /// Changes the motion quality and the number of active bodies with continuous collision detection.
    pub fn set_motion_quality(&self, arrays: &BodyArrays, id: BodyID, quality: EMotionQuality) {
        self.context.check("ActiveBodies::set_motion_quality");
        let index = id.get_index();
        if !arrays.get_flag(index, body_flags::HAS_MOTION_PROPERTIES) || arrays.get_motion_quality(index) == quality {
            return;
        }
        let (_listener, _scope) = self.lock("ActiveBodies::set_motion_quality");
        arrays.set_motion_quality(index, quality);
        if arrays.get_index_in_active_bodies(index) != BodyArrays::INACTIVE_INDEX {
            match quality {
                EMotionQuality::Discrete => self.num_ccd_bodies.fetch_sub(1, Relaxed),
                EMotionQuality::LinearCast => self.num_ccd_bodies.fetch_add(1, Relaxed),
            };
        }
    }

    /// The number of active bodies. C++ calls it `GetNumActiveBodies`.
    pub fn len(&self, body_type: EBodyType) -> u32 {
        self.lengths[body_type as usize].load(Acquire)
    }

    /// If no body is active.
    pub fn is_empty(&self, body_type: EBodyType) -> bool {
        self.len(body_type) == 0
    }

    /// The ID at a place below [`len`](Self::len). C++ calls it `GetActiveBodiesUnsafe`.
    pub fn get(&self, body_type: EBodyType, i: u32) -> BodyID {
        BodyID::new(self.ids[body_type as usize][i as usize].load(Relaxed))
    }

    /// A copy of the list, made with its lock.
    pub fn get_active_bodies(&self, body_type: EBodyType) -> Vec<BodyID> {
        let (_listener, _scope) = self.lock("ActiveBodies::get_active_bodies");
        (0..self.len(body_type)).map(|i| self.get(body_type, i)).collect()
    }

    /// The number of active bodies with [`EMotionQuality::LinearCast`].
    pub fn get_num_active_ccd_bodies(&self) -> u32 {
        self.num_ccd_bodies.load(Relaxed)
    }

    /// Sets the listener. C++ calls it `SetBodyActivationListener`.
    pub fn set_listener(&self, listener: Option<Arc<dyn BodyActivationListener>>) {
        // The old listener is dropped after the lock
        let _old = std::mem::replace(&mut *self.lock("ActiveBodies::set_listener").0, listener);
    }

    /// The listener.
    pub fn get_listener(&self) -> Option<Arc<dyn BodyActivationListener>> {
        self.lock("ActiveBodies::get_listener").0.clone()
    }
}
