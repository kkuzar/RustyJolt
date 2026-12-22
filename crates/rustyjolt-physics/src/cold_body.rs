// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use crate::{BodyID, CollisionGroup, EAllowedDOFs, Shape};
use rustyjolt_math::{Quat, Vec3, Vec4};

/// The inverse inertia. The axes are calculated once, so they always belong to the rotation.
#[derive(Clone, Copy, Debug)]
pub struct Inertia {
    inv_diagonal: Vec3,
    rotation: Quat,
    axes: [Vec4; 3],
}

impl Inertia {
    /// The only way to change an inertia.
    pub fn new(inv_diagonal: Vec3, rotation: Quat) -> Self {
        todo!()
    }

    /// The diagonal of the inverse inertia, in the space of [`get_rotation`](Self::get_rotation).
    pub fn get_inverse_diagonal(&self) -> Vec3 {
        self.inv_diagonal
    }

    /// The rotation from the space of the diagonal to the space of the body.
    pub fn get_rotation(&self) -> Quat {
        self.rotation
    }

    /// The columns of the rotation as matrix. W is 0.
    pub fn get_axes(&self) -> &[Vec4; 3] {
        &self.axes
    }
}

/// What does not change during a step.
pub struct ColdBody {
    pub(crate) id: BodyID,
    pub(crate) shape: Shape,
    pub(crate) collision_group: CollisionGroup,
    pub(crate) allowed_dofs: EAllowedDOFs,
    pub(crate) inv_mass: f32,
    pub(crate) inertia: Inertia,
    pub(crate) num_velocity_steps_override: u32,
    pub(crate) num_position_steps_override: u32,
}

impl ColdBody {
    /// A body without ID and with an infinite mass.
    pub fn new(shape: Shape) -> Self {
        Self {
            id: BodyID::INVALID,
            shape,
            collision_group: CollisionGroup::INVALID,
            allowed_dofs: EAllowedDOFs::ALL,
            inv_mass: 0.0,
            inertia: Inertia { inv_diagonal: Vec3::zero(), rotation: Quat::identity(), axes: [Vec4::zero(); 3] },
            num_velocity_steps_override: 0,
            num_position_steps_override: 0,
        }
    }
}
