// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::{BodyArrays, BodyID, EBodyType};
use rustyjolt_core::sync::{AtomicU32, Mutex};
use std::sync::Arc;

/// Gets a call when a body starts or stops moving. The user implements it.
///
/// The list of active bodies is locked during the call, and it can come from a job of the simulation. So do not call
/// functions of the physics system.
pub trait BodyActivationListener: Send + Sync {
    /// The body was activated.
    fn on_body_activated(&self, id: BodyID, user_data: u64);

    /// The body went to sleep.
    fn on_body_deactivated(&self, id: BodyID, user_data: u64);
}

/// The lists of the bodies that move, one for each [`EBodyType`]. In C++ this is a part of `BodyManager`.
pub struct ActiveBodies {
    /// The IDs. [`BodyArrays::get_index_in_active_bodies`] is the place of a body.
    ids: [Box<[AtomicU32]>; 2],
    /// Written with `Release`, after the ID.
    lengths: [AtomicU32; 2],
    num_ccd_bodies: AtomicU32,
    /// Locked by each change of the lists.
    listener: Mutex<Option<Arc<dyn BodyActivationListener>>>,
}

impl ActiveBodies {
    /// Empty lists.
    pub fn new(max_bodies: u32) -> Self {
        todo!()
    }

    /// Adds bodies and resets their sleep timers. Ignores invalid IDs, static bodies and bodies that are not in the
    /// broad phase; the IDs must not be old. C++ calls it `ActivateBodies`.
    pub fn activate(&self, arrays: &BodyArrays, ids: &[BodyID]) {
        todo!()
    }

    /// Removes bodies and sets their velocities to 0. C++ calls it `DeactivateBodies`.
    pub fn deactivate(&self, arrays: &BodyArrays, ids: &[BodyID]) {
        todo!()
    }

    /// Changes the motion quality and the number of active bodies with continuous collision detection.
    pub fn set_motion_quality(&self, arrays: &BodyArrays, id: BodyID, quality: crate::EMotionQuality) {
        todo!()
    }

    /// The number of active bodies. C++ calls it `GetNumActiveBodies`.
    pub fn len(&self, body_type: EBodyType) -> u32 {
        todo!()
    }

    /// If no body is active.
    pub fn is_empty(&self, body_type: EBodyType) -> bool {
        todo!()
    }

    /// The ID at a place below [`len`](Self::len). C++ calls it `GetActiveBodiesUnsafe`.
    pub fn get(&self, body_type: EBodyType, i: u32) -> BodyID {
        todo!()
    }

    /// A copy of the list, made with its lock.
    pub fn get_active_bodies(&self, body_type: EBodyType) -> Vec<BodyID> {
        todo!()
    }

    /// The number of active bodies with [`EMotionQuality::LinearCast`](crate::EMotionQuality::LinearCast).
    pub fn get_num_active_ccd_bodies(&self) -> u32 {
        todo!()
    }

    /// Sets the listener. C++ calls it `SetBodyActivationListener`.
    pub fn set_listener(&self, listener: Option<Arc<dyn BodyActivationListener>>) {
        todo!()
    }

    /// The listener.
    pub fn get_listener(&self) -> Option<Arc<dyn BodyActivationListener>> {
        todo!()
    }
}
