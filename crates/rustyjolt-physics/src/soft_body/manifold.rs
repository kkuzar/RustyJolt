// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::BodyID;
use crate::soft_body::{CollidingSensor, CollidingShape, SoftBodyVertex};
use rustyjolt_math::Vec3;

/// The contacts of a soft body, for [`SoftBodyContactListener`](crate::soft_body::SoftBodyContactListener).
pub struct SoftBodyManifold<'a> {
    vertices: &'a [SoftBodyVertex],
    shapes: &'a [CollidingShape],
    /// Only those with a contact.
    sensors: &'a [CollidingSensor],
}

impl<'a> SoftBodyManifold<'a> {
    #[allow(dead_code)] // S7 uses it
    pub(crate) fn new(
        vertices: &'a [SoftBodyVertex],
        shapes: &'a [CollidingShape],
        sensors: &'a [CollidingSensor],
    ) -> Self {
        Self { vertices, shapes, sensors }
    }

    /// The vertices, with their contacts.
    pub fn get_vertices(&self) -> &'a [SoftBodyVertex] {
        self.vertices
    }

    /// If the vertex has a contact.
    pub fn has_contact(&self, vertex: &SoftBodyVertex) -> bool {
        vertex.has_contact
    }

    /// The contact point of a vertex, relative to the center of mass of the soft body.
    pub fn get_local_contact_point(&self, vertex: &SoftBodyVertex) -> Vec3 {
        let plane = vertex.collision_plane;
        vertex.position - plane.signed_distance(vertex.position) * plane.get_normal()
    }

    /// The normal from the soft body to the other body, in the space of the soft body.
    pub fn get_contact_normal(&self, vertex: &SoftBodyVertex) -> Vec3 {
        -vertex.collision_plane.get_normal()
    }

    /// The body that the vertex hits, invalid without a contact.
    pub fn get_contact_body_id(&self, vertex: &SoftBodyVertex) -> BodyID {
        if !vertex.has_contact {
            BodyID::INVALID
        } else if vertex.colliding_shape_index < 0 {
            BodyID::new(vertex.colliding_shape_index as u32 ^ BodyID::BROAD_PHASE_BIT)
        } else {
            self.shapes[vertex.colliding_shape_index as usize].body_id
        }
    }

    /// The number of sensors that touch the soft body.
    pub fn get_num_sensor_contacts(&self) -> u32 {
        self.sensors.len() as u32
    }

    /// The body of a sensor.
    pub fn get_sensor_contact_body_id(&self, index: u32) -> BodyID {
        self.sensors[index as usize].body_id
    }
}
