// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::bit_field;

/// What went wrong in an update of the physics system. Several errors can occur in one update.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EPhysicsUpdateError(pub u32);

impl EPhysicsUpdateError {
    /// No errors.
    pub const NONE: Self = Self(0);
    /// Too many contacts: some were ignored. Increase the maximum number of contact constraints.
    pub const MANIFOLD_CACHE_FULL: Self = Self(1);
    /// Too many pairs of bodies: some contacts were ignored. Increase the maximum number of body pairs.
    pub const BODY_PAIR_CACHE_FULL: Self = Self(2);
    /// Too many contact constraints: some contacts were ignored. Increase the maximum number of contact constraints.
    pub const CONTACT_CONSTRAINTS_FULL: Self = Self(4);
}

bit_field!(EPhysicsUpdateError);
