// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use super::step_world::StepWorld;
use crate::*;
use rustyjolt_math::Mat44;

/// Finds the contacts of two bodies with the narrow phase. C++ calls it `PhysicsSystem::ProcessBodyPair`.
pub fn process_body_pair(world: &StepWorld, writer: &mut ContactWriter, pair: BodyPair) {
    todo!()
}

/// See [`PhysicsSystem::default_sim_collide_body_vs_body`].
pub fn default_sim_collide_body_vs_body(
    body1: BodyRef,
    body2: BodyRef,
    center_of_mass_transforms: [Mat44; 2],
    settings: &mut CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    shape_filter: ShapeFilterArg,
) {
    todo!()
}
