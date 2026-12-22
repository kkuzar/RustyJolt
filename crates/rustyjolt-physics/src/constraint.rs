// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::{SerializableObject, StreamIn, enum_attribute, rtti};
use std::any::Any;
use std::io::{Result, Write};
use std::sync::Arc;

/// The kind of a constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum EConstraintType {
    Constraint,
    TwoBodyConstraint,
}

/// The class of a constraint. The `User` types are for the application.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum EConstraintSubType {
    Fixed,
    Point,
    Hinge,
    Slider,
    Distance,
    Cone,
    SwingTwist,
    SixDOF,
    Path,
    Vehicle,
    RackAndPinion,
    Gear,
    Pulley,
    User1,
    User2,
    User3,
    User4,
}

/// The space of the positions and axes in the settings of a constraint.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EConstraintSpace {
    /// Relative to the center of mass of each body.
    LocalToBodyCOM,
    /// World space.
    #[default]
    WorldSpace,
}

enum_attribute!(EConstraintSpace { LocalToBodyCOM, WorldSpace });

/// The description of a constraint, which can be saved with the ObjectStream.
pub trait ConstraintSettings: SerializableObject {
    /// The values that all settings have.
    fn base(&self) -> &ConstraintSettingsBase;

    /// The values that all settings have.
    fn base_mut(&mut self) -> &mut ConstraintSettingsBase;

    /// Saves the settings with the hash of their class. The classes call [`ConstraintSettingsBase::save_binary_state`]
    /// first.
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()>;

    /// Restores what [`save_binary_state`](Self::save_binary_state) saved, after the hash.
    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()>;
}

/// The values that all [`ConstraintSettings`] have.
#[derive(Clone, Debug)]
pub struct ConstraintSettingsBase {
    /// See [`ConstraintBase::enabled`].
    pub enabled: bool,
    /// See [`ConstraintBase::constraint_priority`].
    pub constraint_priority: u32,
    /// See [`ConstraintBase::num_velocity_steps_override`].
    pub num_velocity_steps_override: u32,
    /// See [`ConstraintBase::num_position_steps_override`].
    pub num_position_steps_override: u32,
    /// The size of the constraint when it is drawn.
    pub draw_constraint_size: f32,
    /// A value of the user.
    pub user_data: u64,
}

rtti!(ConstraintSettingsBase, "ConstraintSettings" {
    "mEnabled": enabled,
    "mDrawConstraintSize": draw_constraint_size,
    "mConstraintPriority": constraint_priority,
    "mNumVelocityStepsOverride": num_velocity_steps_override,
    "mNumPositionStepsOverride": num_position_steps_override,
    "mUserData": user_data,
});
rtti!(dyn ConstraintSettings, "ConstraintSettings" { ..ConstraintSettingsBase });

impl Default for ConstraintSettingsBase {
    fn default() -> Self {
        Self {
            enabled: true,
            constraint_priority: 0,
            num_velocity_steps_override: 0,
            num_position_steps_override: 0,
            draw_constraint_size: 1.0,
            user_data: 0,
        }
    }
}

impl ConstraintSettingsBase {
    /// Saves the hash of the class and these values.
    pub fn save_binary_state(&self, hash: u32, stream: &mut dyn Write) -> Result<()> {
        todo!()
    }

    /// Restores these values, after the hash.
    pub fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        todo!()
    }
}

/// Restores settings of any class that is registered. C++ calls it `ConstraintSettings::sRestoreFromBinaryState`.
pub fn restore_constraint_settings(stream: &mut StreamIn) -> Result<Arc<dyn ConstraintSettings>> {
    todo!()
}

/// The values that all constraints have.
#[derive(Clone, Debug)]
pub struct ConstraintBase {
    /// Constraints with a higher priority are solved later, so they win.
    pub constraint_priority: u32,
    /// The number of velocity iterations for the island; 0 is the default. At most 255.
    pub num_velocity_steps_override: u8,
    /// The number of position iterations for the island; 0 is the default. At most 255.
    pub num_position_steps_override: u8,
    /// If the constraint works. A change does not activate the bodies.
    pub enabled: bool,
    /// The size of the constraint when it is drawn.
    pub draw_constraint_size: f32,
    /// A value of the user.
    pub user_data: u64,
}

impl ConstraintBase {
    /// The values of the settings.
    pub fn new(settings: &ConstraintSettingsBase) -> Self {
        todo!()
    }

    /// The opposite of [`new`](Self::new).
    pub fn to_constraint_settings(&self) -> ConstraintSettingsBase {
        todo!()
    }

    /// Saves what can change.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    /// Restores it.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }
}

/// Limits the movement of bodies. The application can implement its own.
///
/// A constraint has the IDs of its bodies, and an invalid ID is [`Body::fixed_to_world`]. The step gives it all bodies.
/// To get the class back, use `(constraint as &mut dyn Any).downcast_mut()`.
pub trait Constraint: Any + Send {
    /// The values that all constraints have.
    fn base(&self) -> &ConstraintBase;

    /// The values that all constraints have.
    fn base_mut(&mut self) -> &mut ConstraintBase;

    /// The kind.
    fn get_type(&self) -> EConstraintType {
        EConstraintType::Constraint
    }

    /// The class.
    fn get_sub_type(&self) -> EConstraintSubType;

    /// The constraint, if it is between two bodies.
    fn as_two_body_constraint(&self) -> Option<&dyn TwoBodyConstraint> {
        None
    }

    /// Call it after the center of mass of a body moved by `delta_com`.
    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3);

    /// Forgets the impulses of the last step, for example after a body was moved.
    fn reset_warm_start(&mut self);

    /// If the step solves the constraint.
    fn is_active(&self, _bodies: Bodies) -> bool {
        self.base().enabled
    }

    /// Calculates what does not change in the velocity phase.
    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32);

    /// Applies the impulses of the last step.
    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32);

    /// One iteration. Returns true when an impulse was applied.
    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool;

    /// One iteration. Returns true when a body was moved.
    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool;

    /// Activates and links the bodies. Returns the place of the first dynamic body in the list of active bodies, for
    /// [`IslandBuilder::finalize`].
    fn build_islands(&self, builder: &IslandBuilder, bodies: Bodies, active_bodies: &ActiveBodies) -> u32;

    /// The split for the constraint, see [`SplitMasks`].
    fn build_island_splits(&self, bodies: Bodies, masks: &SplitMasks) -> u32;

    /// Saves what the step changes. The classes call [`ConstraintBase::save_state`] first.
    fn save_state(&self, stream: &mut StateRecorder) -> Result<()>;

    /// Restores what [`save_state`](Self::save_state) saved.
    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()>;

    /// The settings that create this constraint again, relative to the centers of mass.
    fn get_constraint_settings(&self) -> Arc<dyn ConstraintSettings>;
}
