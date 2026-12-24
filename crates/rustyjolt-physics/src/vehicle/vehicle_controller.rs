// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleController.h`.

use crate::*;
use rustyjolt_stream::{SerializableObject, StreamIn, rtti};
use std::any::Any;
use std::io::{Result, Write};
use std::sync::Arc;

/// The description of a controller, which can be saved with the ObjectStream.
pub trait VehicleControllerSettings: SerializableObject {
    /// Creates the controller of a vehicle with these wheels. C++ calls it `ConstructController`, and its
    /// `ConstructWheel` is part of it: the controller makes its own data for each wheel, with the same index, and gives an
    /// error for settings of a wheel of another class or a wheel index that does not exist.
    fn construct_controller(
        &self,
        wheels: &[Arc<dyn WheelSettings>],
    ) -> std::result::Result<Box<dyn VehicleController>, VehicleError>;

    /// Saves the settings with the hash of their class.
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()>;

    /// Restores what [`save_binary_state`](Self::save_binary_state) saved, after the hash.
    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()>;
}

rtti!(dyn VehicleControllerSettings, "VehicleControllerSettings");

/// Drives a vehicle. A [`VehicleConstraint`] owns it and gives it the rest of the vehicle as argument, where C++ has
/// `mConstraint`. To get the class back, use [`VehicleConstraint::get_controller_as`].
pub trait VehicleController: Any + Send {
    /// The settings that create this controller again.
    fn get_settings(&self, vehicle: &Vehicle) -> Arc<dyn VehicleControllerSettings>;

    /// If the vehicle can go to sleep.
    fn allow_sleep(&self) -> bool;

    /// Called before the collision tests of the wheels.
    fn pre_collide(&mut self, vehicle: &mut Vehicle, context: &StepListenerContext, delta_time: f32);

    /// Called after the collision tests of the wheels.
    fn post_collide(&mut self, vehicle: &mut Vehicle, context: &StepListenerContext, delta_time: f32);

    /// Solves the longitudinal and lateral parts of all wheels, see [`Wheel::solve_longitudinal_constraint_part`].
    /// Returns true when an impulse was applied.
    fn solve_longitudinal_and_lateral_constraints(
        &mut self,
        vehicle: &mut Vehicle,
        bodies: Bodies,
        delta_time: f32,
    ) -> bool;

    /// Saves what the step changes.
    fn save_state(&self, stream: &mut StateRecorder) -> Result<()>;

    /// Restores what [`save_state`](Self::save_state) saved.
    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()>;

    /// Draws the vehicle. `size` is [`ConstraintBase::draw_constraint_size`].
    #[cfg(feature = "debug-renderer")]
    fn draw(&self, _renderer: &dyn rustyjolt_debug::DebugRenderer, _vehicle: &Vehicle, _body: BodyRef, _size: f32) {}
}
