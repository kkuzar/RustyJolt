// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleCollisionTester.h`.

use crate::*;
use rustyjolt_math::{RVec3, Vec3};

/// What a wheel touches.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelHit {
    /// The body.
    pub body: BodyID,
    /// The part of its shape.
    pub sub_shape: SubShapeID,
    /// The contact point in world space.
    pub position: RVec3,
    /// The normal in world space, away from the ground.
    pub normal: Vec3,
    /// From 0 to the maximum of the wheel.
    pub suspension_length: f32,
}

/// Finds the ground below a wheel. Several threads use one tester.
///
/// The filters that C++ has in this base class are in the classes: without them the default filters of the object layer
/// apply, see [`StepListenerContext::get_default_layer_filter`], and the vehicle body is ignored.
pub trait VehicleCollisionTester: Send + Sync {
    /// The filters of an installed tester, see [`Vehicle::get_vehicle_collision_tester`]. `None` when the tester has none.
    fn get_filters(&self) -> Option<&VehicleCollisionTesterFilters> {
        None
    }

    /// Tests from `origin`, the attachment point of the suspension, in the unit direction `direction`, both in world space.
    fn collide(
        &self,
        context: &StepListenerContext,
        vehicle: &Vehicle,
        wheel_index: u32,
        origin: RVec3,
        direction: Vec3,
    ) -> Option<WheelHit>;

    /// Moves the contact of an earlier test without a new test. `contact.body` still exists.
    fn predict_contact_properties(
        &self,
        context: &StepListenerContext,
        vehicle: &Vehicle,
        wheel_index: u32,
        origin: RVec3,
        direction: Vec3,
        contact: &mut WheelHit,
    );
}
