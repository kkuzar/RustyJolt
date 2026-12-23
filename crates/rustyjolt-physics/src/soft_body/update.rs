// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The update of one soft body. C++: `SoftBodyUpdateContext`, `ParallelUpdate` and `CustomUpdate`.
//!
//! S7: the fields are free; the jobs of the physics system use only the functions.

#![expect(unused_variables, dead_code)] // S7

use crate::soft_body::{CollidingBodies, SoftBodyContactListener, SoftBodyError};
use crate::*;
use rustyjolt_math::Vec3;

/// The result of [`SoftBodyUpdate::parallel_update`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum EStatus {
    /// Other threads work on a part that must end first.
    NoWork,
    DidWork,
    Done,
}

/// A soft body in one collision step.
pub(crate) struct SoftBodyUpdate {
    pub body_id: BodyID,
}

impl SoftBodyUpdate {
    /// `gravity` is that of the system. C++: `InitializeUpdateContext`.
    pub fn new(soft_body: BodyRef, gravity: Vec3, delta_time: f32) -> Self {
        todo!()
    }

    /// The result of [`determine_colliding_shapes`](super::determine_colliding_shapes). Before the first
    /// [`Self::parallel_update`].
    pub fn set_colliding_bodies(&self, bodies: CollidingBodies) {
        todo!()
    }

    /// Does a part of the work. Many threads can call it. The last part writes the state of the shape, calls the
    /// listener and writes the velocities and the sleep timer of the body.
    pub fn parallel_update(
        &self,
        soft_body: BodyStep,
        context: Option<StepContext>,
        listener: Option<&dyn SoftBodyContactListener>,
        settings: &PhysicsSettings,
    ) -> EStatus {
        todo!()
    }

    /// After [`EStatus::Done`]: what to add to the linear and angular velocity of the bodies that were hit, in world
    /// space, in the order of the broad phase. C++: `UpdateRigidBodyVelocities`.
    pub fn get_velocity_changes(&self) -> Vec<(BodyID, Vec3, Vec3)> {
        todo!()
    }

    /// After [`EStatus::Done`]: how far the body moves, in world space.
    pub fn get_delta_position(&self) -> Vec3 {
        todo!()
    }

    /// After [`EStatus::Done`].
    pub fn get_can_sleep(&self) -> ECanSleep {
        todo!()
    }
}

impl PhysicsSystem {
    /// Simulates one soft body, which is not added or does not take part in the step. C++:
    /// `SoftBodyMotionProperties::CustomUpdate`.
    pub fn custom_update_soft_body(&self, id: BodyID, delta_time: f32) -> Result<(), SoftBodyError> {
        todo!()
    }
}
