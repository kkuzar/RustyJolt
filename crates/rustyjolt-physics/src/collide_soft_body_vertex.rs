// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_geometry::Plane;
use rustyjolt_math::Vec3;

/// A vertex of a soft body for `collide_soft_body_vertices`. C++ has `CollideSoftBodyVertexIterator` instead, with
/// pointers to these values.
#[derive(Clone, Copy, Debug, Default)]
pub struct CollideSoftBodyVertex {
    /// The position, input.
    pub position: Vec3,
    /// The inverse mass, input. Shapes ignore vertices where it is 0.
    pub inv_mass: f32,
    /// The plane of the deepest collision.
    pub collision_plane: Plane,
    /// The penetration of the deepest collision.
    pub largest_penetration: f32,
    /// The number of the shape of the deepest collision.
    pub colliding_shape_index: i32,
}

impl CollideSoftBodyVertex {
    /// Stores the penetration if it is the largest. Then it returns true, and [`Self::set_collision`] must follow.
    pub fn update_penetration(&mut self, penetration: f32) -> bool {
        if self.largest_penetration >= penetration {
            return false;
        }
        self.largest_penetration = penetration;
        true
    }

    /// Stores the collision.
    pub fn set_collision(&mut self, collision_plane: Plane, colliding_shape_index: i32) {
        self.collision_plane = collision_plane;
        self.colliding_shape_index = colliding_shape_index;
    }
}
