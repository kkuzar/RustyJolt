// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

//! Makes a [`Contact`] from a manifold. See `TemplatedAddContactConstraint` in `ContactConstraintManager.cpp`.

use crate::*;
use rustyjolt_math::{RVec3, Vec3};

/// The values of the step for a new contact.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct ContactSetup<'a> {
    pub settings: &'a PhysicsSettings,
    pub gravity: Vec3,
    pub delta_time: f32,
}

/// A contact point with its impulse of the last step.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct ContactSetupPoint {
    pub on1: RVec3,
    pub on2: RVec3,
    pub lambda: f32,
}

impl ContactSetup<'_> {
    /// Calculates the parts of a contact, for the solver and for the position phase. The sort key and the handle stay
    /// 0.
    pub fn create(
        &self,
        body1: BodyRef,
        body2: BodyRef,
        normal: Vec3,
        points: &[ContactSetupPoint],
        friction_lambdas: [f32; 3],
        settings: &ContactSettings,
    ) -> Contact {
        todo!()
    }
}
