// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::BodyID;
use rustyjolt_geometry::Plane;
use rustyjolt_math::Vec3;

/// A particle of a soft body during the simulation. Positions are relative to the center of mass of the body.
///
/// The previous position and the largest penetration of C++ exist only during an update, in the solver.
#[derive(Clone, Copy, Debug)]
pub struct SoftBodyVertex {
    /// The position.
    pub position: Vec3,
    /// The velocity.
    pub velocity: Vec3,
    /// The inverse of the mass, 0 for a kinematic vertex.
    pub inv_mass: f32,
    /// The closest collision plane.
    pub(crate) collision_plane: Plane,
    /// The number of the colliding shape, -1 for none. With the sign bit it is the `BodyID` of a CCD contact.
    pub(crate) colliding_shape_index: i32,
    /// If the vertex collided in the last update.
    pub(crate) has_contact: bool,
}

impl SoftBodyVertex {
    /// If the vertex collided in the last update.
    pub fn has_contact(&self) -> bool {
        self.has_contact
    }
}

#[allow(dead_code)] // S7 and S10 use it
impl SoftBodyVertex {
    /// A vertex without a collision.
    pub(crate) fn new(position: Vec3, velocity: Vec3, inv_mass: f32) -> Self {
        let collision_plane = Plane::new(Vec3::zero(), 0.0);
        Self { position, velocity, inv_mass, collision_plane, colliding_shape_index: -1, has_contact: false }
    }

    /// Forgets the collision.
    pub(crate) fn reset_collision(&mut self) {
        self.colliding_shape_index = -1;
        self.has_contact = false;
    }

    /// Stores a hit of continuous collision detection.
    pub(crate) fn mark_ccd_contact(&mut self, body: BodyID, contact_plane: Plane) {
        self.collision_plane = contact_plane;
        // The broad phase bit, which no ID of a body has, marks a CCD contact
        self.colliding_shape_index = (body.get_index_and_sequence_number() | BodyID::BROAD_PHASE_BIT) as i32;
        self.has_contact = true;
    }
}
