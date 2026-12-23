// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Mat44, Vec3};

/// A body during the calculation of the properties.
#[derive(Clone, Copy)]
pub(crate) struct BodyFrame {
    pub(crate) is_dynamic: bool,
    pub(crate) rotation: Columns,
    /// 0 for a body that is not dynamic.
    pub(crate) inverse_inertia: Columns,
    /// 0 for a body that is not dynamic.
    pub(crate) inverse_mass: f32,
}

impl BodyFrame {
    /// Two bodies with their present rotations.
    #[inline(always)]
    pub(crate) fn present([body1, body2]: &[BodyStep; 2]) -> [Self; 2] {
        let frame = |body: BodyStep| Self::with_rotation(body, Columns::rotation(body.get_rotation_lanes()));
        [frame(*body1), frame(*body2)]
    }

    #[inline(always)]
    pub(crate) fn with_rotation(body: BodyStep, rotation: Columns) -> Self {
        let is_dynamic = body.is_dynamic();
        let (mut inverse_inertia, mut inverse_mass) = (Columns::default(), 0.0);
        if is_dynamic {
            let dofs = body.get_allowed_dofs_unchecked().0;
            inverse_inertia = contact_solver::inverse_inertia(*body, &rotation, 1.0, dofs);
            inverse_mass = body.get_inverse_mass_unchecked();
        }
        Self { is_dynamic, rotation, inverse_inertia, inverse_mass }
    }

    /// A vector from the space of the body to world space.
    #[inline(always)]
    pub(crate) fn rotate(&self, v: Vec3) -> Vec3 {
        self.rotation.transform(v.into()).into()
    }

    /// Two bodies with the rotations of the caller.
    #[inline(always)]
    pub(crate) fn pair(bodies: &[BodyStep; 2], rotation1: Mat44, rotation2: Mat44) -> [Self; 2] {
        [Self::with_rotation(bodies[0], rotation1.into()), Self::with_rotation(bodies[1], rotation2.into())]
    }
}
