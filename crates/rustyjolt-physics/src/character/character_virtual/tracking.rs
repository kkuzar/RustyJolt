// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::Vec3;

impl CharacterVirtual {
    /// Asks the listener if the character can touch this.
    #[doc(hidden)]
    pub fn validate_contact(&self, contact: &CharacterContact) -> bool {
        todo!()
    }

    /// Calls "added" or "persisted", or gives the settings of the call before.
    #[doc(hidden)]
    pub fn contact_added(&mut self, contact: &CharacterContact, settings: &mut CharacterContactSettings) {
        todo!()
    }

    /// From here to [`finish_tracking_contact_changes`](Self::finish_tracking_contact_changes) each contact gets one
    /// callback. The calls can be nested.
    pub fn start_tracking_contact_changes(&mut self) {
        todo!()
    }

    /// Calls "removed" for the contacts that are gone.
    pub fn finish_tracking_contact_changes(&mut self) {
        todo!()
    }

    /// The linear and angular velocity of a body as the listener wants the character to see it.
    #[doc(hidden)]
    pub fn get_adjusted_body_velocity(&self, body: BodyRef) -> (Vec3, Vec3) {
        todo!()
    }
}
