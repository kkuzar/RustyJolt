// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The solver: pressure, integration and the constraints. C++: the `Apply*` functions, `IntegratePositions` and
//! `ProcessGroup`.

#![expect(unused_variables, dead_code)] // S4

use crate::soft_body::positions::Positions;
use crate::soft_body::{SoftBodyMotionProperties, SoftBodyVertex};
use rustyjolt_math::{Quat, Vec3};

/// What does not change while the constraints run. The settings, the layout and the skin states are in `motion`; its
/// vertices and rod states are those of the start of the update.
#[derive(Clone, Copy)]
pub(crate) struct ConstraintContext<'a> {
    pub motion: &'a SoftBodyMotionProperties,
    pub sub_step_delta_time: f32,
    /// The counter of C++, which is already increased for this iteration.
    pub next_iteration: u32,
}

/// The values of [`integrate_positions`] that the body and the system give.
#[derive(Clone, Copy)]
pub(crate) struct Forces {
    /// In the space of the soft body, with the gravity factor.
    pub gravity: Vec3,
    /// The accumulated force of the body.
    pub force: Vec3,
    pub linear_damping: f32,
}

/// Adds the pressure to the velocities.
pub(crate) fn apply_pressure<P: Positions>(
    context: &ConstraintContext,
    positions: &P,
    vertices: &mut [SoftBodyVertex],
) {
    todo!()
}

/// Moves the vertices and rods by their velocities, and stores where they were.
pub(crate) fn integrate_positions<P: Positions>(
    context: &ConstraintContext,
    forces: &Forces,
    positions: &mut P,
    vertices: &mut [SoftBodyVertex],
    previous_positions: &mut [Vec3],
    angular_velocities: &[Vec3],
    previous_rotations: &mut [Quat],
) {
    todo!()
}

/// All constraints of a group of `optimize`, in the order of C++.
pub(crate) fn process_group<P: Positions>(context: &ConstraintContext, group: u32, positions: &mut P) {
    todo!()
}
