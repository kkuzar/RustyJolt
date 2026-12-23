// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::Mat44;

/// [`BodyRef::get_inverse_inertia_for_rotation`]
#[inline(always)]
fn get_inverse_inertia(body: BodyStep, rotation: &Columns) -> Columns {
    let (axes, d) = (body.get_inertia().get_axes(), body.get_inertia().get_inverse_diagonal());
    let r = rotation.multiply(&Columns([axes[0].into(), axes[1].into(), axes[2].into()]));
    let scaled = Columns([d.get_x() * r.0[0], d.get_y() * r.0[1], d.get_z() * r.0[2]]);
    let m = r.multiply_right_transposed(&scaled);
    let dofs = body.get_allowed_dofs_unchecked().0;
    if dofs & 56 == 56 {
        return m;
    }
    // One by one, or the compiler has `m` in memory in both cases
    let Columns([x, y, z]) = lock_inertia(&m, dofs);
    Columns([x, y, z])
}

/// Clears the rows and columns of the locked axes. Few bodies have some.
#[cold]
#[inline(never)]
fn lock_inertia(m: &Columns, dofs: u8) -> Columns {
    let m = m.0.map(|column| Quad(column.to_array()));
    Columns(contact_solver::lock_inertia_slow(&m, dofs).map(|Quad([x, y, z, w])| Lanes::new(x, y, z, w)))
}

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
    /// The present rotation of a body.
    #[inline(always)]
    pub(crate) fn new(body: BodyStep) -> Self {
        Self::with_rotation(body, Columns::rotation(body.get_rotation()))
    }

    #[inline(always)]
    pub(crate) fn with_rotation(body: BodyStep, rotation: Columns) -> Self {
        let is_dynamic = body.is_dynamic();
        let (mut inverse_inertia, mut inverse_mass) = (Columns::default(), 0.0);
        if is_dynamic {
            inverse_inertia = get_inverse_inertia(body, &rotation);
            inverse_mass = body.get_inverse_mass_unchecked();
        }
        Self { is_dynamic, rotation, inverse_inertia, inverse_mass }
    }

    /// Two bodies with the rotations of the caller.
    #[inline(always)]
    pub(crate) fn pair(bodies: &[BodyStep; 2], rotation1: Mat44, rotation2: Mat44) -> [Self; 2] {
        [Self::with_rotation(bodies[0], rotation1.into()), Self::with_rotation(bodies[1], rotation2.into())]
    }
}
