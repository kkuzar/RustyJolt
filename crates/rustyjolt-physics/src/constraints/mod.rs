// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Contacts and constraints between bodies.

mod anchors;
mod cone_constraint;
pub(crate) mod contact;
mod distance_constraint;
mod fixed_constraint;
mod gear_constraint;
mod hinge_constraint;
mod part;
mod path_constraint;
mod path_constraint_path;
mod path_constraint_path_hermite;
mod point_constraint;
mod pulley_constraint;
mod rack_and_pinion_constraint;
mod settings;
mod six_dof_constraint;
mod slider_constraint;
mod swing_twist_constraint;

pub use cone_constraint::*;
pub use contact::*;
pub use distance_constraint::*;
pub use fixed_constraint::*;
pub use gear_constraint::*;
pub use hinge_constraint::*;
pub use part::*;
pub use path_constraint::*;
pub use path_constraint_path::*;
pub use path_constraint_path_hermite::*;
pub use point_constraint::*;
pub use pulley_constraint::*;
pub use rack_and_pinion_constraint::*;
pub use settings::*;
pub use six_dof_constraint::*;
pub use slider_constraint::*;
pub use swing_twist_constraint::*;

/// What a constraint between two bodies draws. The bodies are its own.
#[cfg(feature = "debug-renderer")]
pub(crate) trait DrawTwoBody: crate::TwoBodyConstraint {
    fn draw(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, body1: crate::BodyRef, body2: crate::BodyRef);

    fn draw_limits(&self, _: &dyn rustyjolt_debug::DebugRenderer, _: crate::BodyRef, _: crate::BodyRef) {}
}

/// The functions of [`Constraint`](crate::Constraint) that are the same for all constraints between two bodies. With `@` the
/// constraint has its own `is_active`.
macro_rules! two_body_constraint {
    ($sub_type:ident) => {
        two_body_constraint!(@ $sub_type);

        fn is_active(&self, bodies: $crate::Bodies) -> bool {
            (self as &dyn $crate::TwoBodyConstraint).two_bodies_active(bodies)
        }
    };
    (@ $sub_type:ident) => {
        fn base(&self) -> &$crate::ConstraintBase {
            &self.base
        }

        fn base_mut(&mut self) -> &mut $crate::ConstraintBase {
            &mut self.base
        }

        #[cfg(feature = "debug-renderer")]
        fn draw_constraint(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, bodies: $crate::Bodies) {
            let [body1, body2] = (self as &dyn $crate::TwoBodyConstraint).bodies(bodies);
            $crate::constraints::DrawTwoBody::draw(self, renderer, *body1, *body2);
        }

        #[cfg(feature = "debug-renderer")]
        fn draw_constraint_limits(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, bodies: $crate::Bodies) {
            let [body1, body2] = (self as &dyn $crate::TwoBodyConstraint).bodies(bodies);
            $crate::constraints::DrawTwoBody::draw_limits(self, renderer, *body1, *body2);
        }

        #[cfg(feature = "debug-renderer")]
        fn draw_constraint_reference_frame(
            &self,
            renderer: &dyn rustyjolt_debug::DebugRenderer,
            bodies: $crate::Bodies,
        ) {
            (self as &dyn $crate::TwoBodyConstraint).draw_reference_frame_two_bodies(renderer, bodies);
        }

        fn get_type(&self) -> $crate::EConstraintType {
            $crate::EConstraintType::TwoBodyConstraint
        }

        fn get_sub_type(&self) -> $crate::EConstraintSubType {
            $crate::EConstraintSubType::$sub_type
        }

        fn as_two_body_constraint(&self) -> Option<&dyn $crate::TwoBodyConstraint> {
            Some(self)
        }

        fn build_islands(
            &self,
            builder: &$crate::IslandBuilder,
            bodies: $crate::Bodies,
            active_bodies: &$crate::ActiveBodies,
        ) -> u32 {
            (self as &dyn $crate::TwoBodyConstraint).build_islands_two_bodies(builder, bodies, active_bodies)
        }

        fn build_island_splits(&self, bodies: $crate::Bodies, masks: &$crate::SplitMasks) -> u32 {
            (self as &dyn $crate::TwoBodyConstraint).build_island_splits_two_bodies(bodies, masks)
        }
    };
}
use two_body_constraint;
