// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::SoftBodyManifold;
use crate::{BodyRef, StepContext};

/// The answer of [`SoftBodyContactListener::on_soft_body_contact_validate`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SoftBodyValidateResult {
    /// Accepts the contact.
    AcceptContact,
    /// Rejects the contact.
    RejectContact,
}

/// How a soft body collides with another body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoftBodyContactSettings {
    /// Factor for the inverse mass of the soft body: 0 is an infinite mass. Give a pair of bodies always the same.
    pub inv_mass_scale1: f32,
    /// Factor for the inverse mass of the other body.
    pub inv_mass_scale2: f32,
    /// Factor for the inverse inertia of the other body, usually the same.
    pub inv_inertia_scale2: f32,
    /// If there is no collision response.
    pub is_sensor: bool,
}

impl Default for SoftBodyContactSettings {
    fn default() -> Self {
        Self { inv_mass_scale1: 1.0, inv_mass_scale2: 1.0, inv_inertia_scale2: 1.0, is_sensor: false }
    }
}

/// Gets the contacts of soft bodies. The user implements it. Several threads can call it at the same time.
///
/// `context` is `None` in [`PhysicsSystem::custom_update_soft_body`](crate::PhysicsSystem::custom_update_soft_body), which
/// runs outside of a step: then the bodies of the call are locked and the function must not lock others.
pub trait SoftBodyContactListener: Send + Sync {
    /// Can reject the contacts with a body, or change how they are solved.
    fn on_soft_body_contact_validate(
        &self,
        _context: Option<StepContext>,
        _soft_body: BodyRef,
        _other_body: BodyRef,
        _settings: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        SoftBodyValidateResult::AcceptContact
    }

    /// The contacts of a soft body, once after its update.
    fn on_soft_body_contact_added(
        &self,
        _context: Option<StepContext>,
        _soft_body: BodyRef,
        _manifold: &SoftBodyManifold,
    ) {
    }
}
