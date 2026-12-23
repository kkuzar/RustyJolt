// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::StaticArray;
use rustyjolt_math::Mat44;
use rustyjolt_stream::rtti;
use std::sync::Arc;

/// The settings of a constraint between two bodies.
pub trait TwoBodyConstraintSettings: ConstraintSettings {
    /// Creates the constraint. Use [`Body::fixed_to_world`] for the world, and [`BodyInterface::create_constraint`] for
    /// IDs.
    fn create(&self, body1: BodyRef, body2: BodyRef) -> Box<dyn TwoBodyConstraint>;

    /// A copy of these settings, to change settings that are shared.
    fn clone_settings(&self) -> Arc<dyn TwoBodyConstraintSettings>;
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

/// The two bodies of a constraint.
#[inline(always)]
pub(crate) fn two_bodies(ids: [BodyID; 2], bodies: Bodies<'_>) -> [BodyStep<'_>; 2] {
    [bodies.get_or_fixed_to_world(ids[0]), bodies.get_or_fixed_to_world(ids[1])]
}

/// The functions of [`Constraint`] that are the same for all constraints between two bodies. In C++ these are the
/// functions of the class `TwoBodyConstraint`.
impl dyn TwoBodyConstraint {
    /// The two bodies. The functions of a constraint call it once.
    #[inline(always)]
    pub(crate) fn bodies<'a>(&self, bodies: Bodies<'a>) -> [BodyStep<'a>; 2] {
        two_bodies([self.get_body1(), self.get_body2()], bodies)
    }

    /// The places in the list of active bodies.
    #[inline(always)]
    fn dynamic_bodies([a, b]: [BodyStep; 2]) -> [Option<u32>; 2] {
        let index = |b: BodyStep| (b.is_dynamic() && b.is_active()).then(|| b.get_index_in_active_bodies_internal());
        [index(a), index(b)]
    }

    /// For [`Constraint::draw_constraint_reference_frame`].
    #[cfg(feature = "debug-renderer")]
    pub(crate) fn draw_reference_frame_two_bodies(
        &self,
        renderer: &dyn rustyjolt_debug::DebugRenderer,
        bodies: Bodies,
    ) {
        let [body1, body2] = self.bodies(bodies);
        let transform1 = body1.get_center_of_mass_transform() * self.get_constraint_to_body1_matrix();
        let transform2 = body2.get_center_of_mass_transform() * self.get_constraint_to_body2_matrix();
        let size = self.base().draw_constraint_size;
        renderer.draw_coordinate_system(transform1, 1.1 * size);
        renderer.draw_coordinate_system(transform2, size);
    }

    /// For [`Constraint::is_active`].
    pub fn two_bodies_active(&self, bodies: Bodies) -> bool {
        // The bodies of a disabled constraint can be destroyed
        if !self.base().enabled {
            return false;
        }
        let bodies = self.bodies(bodies);
        bodies.iter().any(|b| b.is_active()) && bodies.iter().any(|b| b.is_dynamic())
    }

    /// For [`Constraint::build_islands`].
    pub fn build_islands_two_bodies(
        &self,
        builder: &IslandBuilder,
        bodies: Bodies,
        active_bodies: &ActiveBodies,
    ) -> u32 {
        let pair = self.bodies(bodies);
        pair.iter().for_each(|b| b.validate_motion());

        let sleeping = pair.iter().filter(|b| b.is_dynamic() && !b.is_active()).map(|b| b.get_id());
        let sleeping: StaticArray<BodyID, 2> = sleeping.collect();
        if !sleeping.is_empty() {
            active_bodies.activate(bodies, &sleeping);
        }

        // Only two dynamic bodies must be in one island: a constraint cannot change the velocity of a kinematic body
        let [body1, body2] = Self::dynamic_bodies(pair);
        if let (Some(body1), Some(body2)) = (body1, body2) {
            builder.link_bodies(body1, body2);
        }
        body1.or(body2).expect("the dynamic body of a constraint must be added to the physics system")
    }

    /// For [`Constraint::build_island_splits`].
    pub fn build_island_splits_two_bodies(&self, bodies: Bodies, masks: &SplitMasks) -> u32 {
        let [body1, body2] = Self::dynamic_bodies(self.bodies(bodies));
        masks.assign_split(body1, body2)
    }
}
