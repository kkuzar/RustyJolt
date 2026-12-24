// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![allow(dead_code)] // Step 0: remove it when the callers exist

use crate::{BodyID, CollisionGroup, EAllowedDOFs, Shape};
use rustyjolt_math::{Mat44, Quat, Vec3, Vec4};
use std::sync::OnceLock;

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
        let matrix = Mat44::rotation(rotation);
        Self { inv_diagonal, rotation, axes: [0, 1, 2].map(|i| matrix.get_column4(i)) }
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

    /// The rotation as matrix.
    pub(crate) fn get_rotation_matrix(&self) -> Mat44 {
        let [x, y, z] = self.axes;
        Mat44::new(x, y, z, Vec4::new(0.0, 0.0, 0.0, 1.0))
    }
}

/// A collision group that a step listener can change while others hold a reference to it: each change is a new link,
/// and [`settle`](Self::settle) keeps the last one after the step.
pub(crate) struct GroupCell {
    value: CollisionGroup,
    next: OnceLock<Box<GroupCell>>,
}

impl GroupCell {
    pub(crate) const fn new(value: CollisionGroup) -> Self {
        Self { value, next: OnceLock::new() }
    }

    pub(crate) fn get(&self) -> &CollisionGroup {
        let mut cell = self;
        while let Some(next) = cell.next.get() {
            cell = next;
        }
        &cell.value
    }

    pub(crate) fn set(&mut self, value: CollisionGroup) {
        *self = Self::new(value);
    }

    /// `true` for the first change since the last [`settle`](Self::settle). When two threads change it, one of them
    /// is last.
    pub(crate) fn push(&self, value: CollisionGroup) -> bool {
        let mut new = Box::new(Self::new(value));
        let (mut cell, mut is_first) = (self, true);
        while let Err(back) = cell.next.set(new) {
            new = back;
            (cell, is_first) = (cell.next.get().expect("it is set"), false);
        }
        is_first
    }

    pub(crate) fn settle(&mut self) {
        // Not by the recursion of `drop`, which a long chain would overflow
        let mut next = self.next.take();
        while let Some(cell) = next {
            let cell = *cell;
            self.value = cell.value;
            next = cell.next.into_inner();
        }
    }
}

/// What does not change during a step, but for the collision group.
pub struct ColdBody {
    pub(crate) id: BodyID,
    pub(crate) shape: Shape,
    pub(crate) collision_group: GroupCell,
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
            collision_group: GroupCell::new(CollisionGroup::INVALID),
            allowed_dofs: EAllowedDOFs::ALL,
            inv_mass: 0.0,
            inertia: Inertia::new(Vec3::zero(), Quat::identity()),
            num_velocity_steps_override: 0,
            num_position_steps_override: 0,
        }
    }
}
