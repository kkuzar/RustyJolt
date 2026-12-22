// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_math::Mat44;
use rustyjolt_stream::rtti;

/// The settings of a constraint between two bodies.
pub trait TwoBodyConstraintSettings: ConstraintSettings {
    /// Creates the constraint. Use [`Body::fixed_to_world`] for the world, and [`BodyInterface::create_constraint`] for
    /// IDs.
    fn create(&self, body1: BodyRef, body2: BodyRef) -> Box<dyn TwoBodyConstraint>;
}

/// The attributes of [`TwoBodyConstraintSettings`]: only those of the base class. C++ has it as abstract class.
#[derive(Clone, Debug, Default)]
#[allow(missing_docs)]
pub struct TwoBodyConstraintSettingsBase {
    pub base: ConstraintSettingsBase,
}

rtti!(TwoBodyConstraintSettingsBase, "TwoBodyConstraintSettings" { ..base });
rtti!(dyn TwoBodyConstraintSettings, "TwoBodyConstraintSettings" { ..TwoBodyConstraintSettingsBase });

/// A constraint between two bodies. An invalid ID is [`Body::fixed_to_world`].
pub trait TwoBodyConstraint: Constraint {
    /// Body 1.
    fn get_body1(&self) -> BodyID;

    /// Body 2.
    fn get_body2(&self) -> BodyID;

    /// From the space of the constraint to that of the center of mass of body 1.
    fn get_constraint_to_body1_matrix(&self) -> Mat44;

    /// From the space of the constraint to that of the center of mass of body 2.
    fn get_constraint_to_body2_matrix(&self) -> Mat44;
}

/// The functions of [`Constraint`] that are the same for all constraints between two bodies. In C++ these are the
/// functions of the class `TwoBodyConstraint`.
impl dyn TwoBodyConstraint {
    /// For [`Constraint::is_active`].
    pub fn two_bodies_active(&self, bodies: Bodies) -> bool {
        todo!()
    }

    /// For [`Constraint::build_islands`].
    pub fn build_islands_two_bodies(
        &self,
        builder: &IslandBuilder,
        bodies: Bodies,
        active_bodies: &ActiveBodies,
    ) -> u32 {
        todo!()
    }

    /// For [`Constraint::build_island_splits`].
    pub fn build_island_splits_two_bodies(&self, bodies: Bodies, masks: &SplitMasks) -> u32 {
        todo!()
    }
}
