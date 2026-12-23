// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The descriptions of the constraints.

mod cone_constraint_settings;
mod distance_constraint_settings;
mod fixed_constraint_settings;
mod gear_constraint_settings;
mod hinge_constraint_settings;
mod motor_settings;
mod path_constraint_settings;
mod point_constraint_settings;
mod pulley_constraint_settings;
mod rack_and_pinion_constraint_settings;
mod six_dof_constraint_settings;
mod slider_constraint_settings;
mod spring_settings;
mod swing_twist_constraint_settings;

pub use cone_constraint_settings::*;
pub use distance_constraint_settings::*;
pub use fixed_constraint_settings::*;
pub use gear_constraint_settings::*;
pub use hinge_constraint_settings::*;
pub use motor_settings::*;
pub use path_constraint_settings::*;
pub use point_constraint_settings::*;
pub use pulley_constraint_settings::*;
pub use rack_and_pinion_constraint_settings::*;
pub use six_dof_constraint_settings::*;
pub use slider_constraint_settings::*;
pub use spring_settings::*;
pub use swing_twist_constraint_settings::*;

/// Implements the traits of settings. The fields are those that `SaveBinaryState` writes after the base class, in its
/// order.
macro_rules! constraint_settings {
    ($settings:ident => $constraint:ident { $($field:ident),* $(,)? }) => {
        impl $crate::ConstraintSettings for $settings {
            fn base(&self) -> &$crate::ConstraintSettingsBase {
                &self.base.base
            }

            fn base_mut(&mut self) -> &mut $crate::ConstraintSettingsBase {
                &mut self.base.base
            }

            fn save_binary_state(&self, stream: &mut dyn ::std::io::Write) -> ::std::io::Result<()> {
                let hash = ::rustyjolt_stream::SerializableObject::get_rtti(self).get_hash();
                self.base().save_binary_state(hash, stream)?;
                $(::rustyjolt_stream::BinaryState::save_binary_state(&self.$field, stream)?;)*
                Ok(())
            }

            fn restore_binary_state(&mut self, stream: &mut ::rustyjolt_stream::StreamIn) -> ::std::io::Result<()> {
                self.base_mut().restore_binary_state(stream)?;
                $(::rustyjolt_stream::BinaryState::restore_binary_state(&mut self.$field, stream)?;)*
                Ok(())
            }
        }

        impl $crate::TwoBodyConstraintSettings for $settings {
            fn create(&self, body1: $crate::BodyRef, body2: $crate::BodyRef) -> Box<dyn $crate::TwoBodyConstraint> {
                Box::new($crate::$constraint::new(body1, body2, self))
            }

            fn clone_settings(&self) -> ::std::sync::Arc<dyn $crate::TwoBodyConstraintSettings> {
                ::std::sync::Arc::new(self.clone())
            }
        }
    };
}
pub(crate) use constraint_settings;
