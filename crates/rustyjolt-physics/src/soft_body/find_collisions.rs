// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What a soft body can collide with. C++: `DetermineCollidingShapes`, `DetermineCollisionPlanes` and
//! `DetermineSensorCollisions`.

#![allow(dead_code)] // S7 and S8 use it

use crate::soft_body::{SoftBodyContactListener, SoftBodyMotionProperties, SoftBodyVertex};
use crate::*;
use rustyjolt_math::{Mat44, RMat44, Vec3};

/// A shape without children of a body, relative to the soft body.
#[derive(Clone)]
pub(crate) struct LeafShape {
    pub transform: Mat44,
    pub scale: Vec3,
    pub shape: Shape,
}

/// A rigid body that the vertices collide with. All vectors and matrices are in the space of the soft body.
#[derive(Clone)]
pub(crate) struct CollidingShape {
    /// The transform of the body relative to the soft body.
    pub center_of_mass_transform: Mat44,
    pub shapes: Vec<LeafShape>,
    pub body_id: BodyID,
    pub motion_type: EMotionType,
    /// For a dynamic body, with the scale of the listener.
    pub inv_mass: f32,
    /// Combined of the two bodies.
    pub friction: f32,
    /// Combined of the two bodies.
    pub restitution: f32,
    pub soft_body_inv_mass_scale: f32,
    /// If the solver changed the velocities.
    pub update_velocities: bool,
    pub inv_inertia: Mat44,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub original_linear_velocity: Vec3,
    pub original_angular_velocity: Vec3,
}

/// A sensor near the soft body.
#[derive(Clone)]
pub(crate) struct CollidingSensor {
    pub center_of_mass_transform: Mat44,
    pub shapes: Vec<LeafShape>,
    pub body_id: BodyID,
    pub has_contact: bool,
}

/// The result of [`determine_colliding_shapes`], in the order of the broad phase.
#[derive(Clone, Default)]
pub(crate) struct CollidingBodies {
    pub shapes: Vec<CollidingShape>,
    pub sensors: Vec<CollidingSensor>,
}

/// What the search needs from the system. The layer filters are those of the layer of the soft body.
pub(crate) struct CollisionSearch<'a> {
    /// `None` outside of a step.
    pub context: Option<StepContext<'a>>,
    pub center_of_mass_transform: RMat44,
    pub broad_phase: &'a dyn BroadPhaseQuery,
    pub broad_phase_layer_filter: &'a dyn BroadPhaseLayerFilter,
    pub object_layer_filter: &'a dyn ObjectLayerFilter,
    pub sim_shape_filter: Option<&'a dyn SimShapeFilter>,
    pub combine_friction: CombineFunction,
    pub combine_restitution: CombineFunction,
    pub listener: Option<&'a dyn SoftBodyContactListener>,
}

/// Calls its function with the soft body and the body of an ID, if it exists: in a step without locks, else with both
/// locked.
pub(crate) type ReadBodies<'a> = dyn FnMut(BodyID, &mut dyn FnMut(BodyRef, BodyRef)) + 'a;

/// Finds the bodies near the soft body. It reads them one at a time, so no lock is held between two calls of `read`.
///
/// S8: it finds nothing yet.
pub(crate) fn determine_colliding_shapes(
    _search: &CollisionSearch,
    _motion: &SoftBodyMotionProperties,
    _read: &mut ReadBodies,
) -> CollidingBodies {
    CollidingBodies::default()
}

/// The collision planes of a batch of vertices against all shapes.
///
/// S8: it finds nothing yet.
pub(crate) fn determine_collision_planes(_shapes: &[CollidingShape], _vertices: &mut [CollideSoftBodyVertex]) {}

/// If a vertex is in the sensor.
///
/// S8: it finds nothing yet.
pub(crate) fn determine_sensor_collision(_sensor: &CollidingSensor, _vertices: &[SoftBodyVertex]) -> bool {
    false
}
