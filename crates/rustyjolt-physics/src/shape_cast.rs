// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{BodyID, CollideSettingsBase, CollideShapeResult, CollisionResult, EBackFaceMode, SubShapeID};
use rustyjolt_math::Vec3;

/// The settings of `CastShape`.
#[derive(Clone, Copy, Debug, Default)]
pub struct ShapeCastSettings {
    /// The base class of C++.
    pub base: CollideSettingsBase,
    /// Makes the shape that moves larger in every direction (unit: meter).
    pub extra_convex_radius: f32,
    /// How to treat the back of triangles.
    pub back_face_mode_triangles: EBackFaceMode,
    /// How to treat the back of convex shapes: a cast that starts inside and moves out.
    pub back_face_mode_convex: EBackFaceMode,
    /// Shrinks the shape by its convex radius and adds the radius again. This is faster and gives a better normal, but
    /// the shape is more round.
    pub use_shrunken_shape_and_convex_radius: bool,
    /// Calculates the deepest point when the shapes collide at the start. This costs time.
    pub return_deepest_point: bool,
}

impl ShapeCastSettings {
    /// Sets the mode for triangles and convex shapes.
    pub fn set_back_face_mode(&mut self, mode: EBackFaceMode) {
        self.back_face_mode_triangles = mode;
        self.back_face_mode_convex = mode;
    }
}

/// A hit of `CastShape`.
#[derive(Clone, Debug, Default)]
pub struct ShapeCastResult {
    /// The base class of C++.
    pub base: CollideShapeResult,
    /// Where on the cast the shapes hit: 0 is the start and 1 the end.
    pub fraction: f32,
    /// If the hit was on the back.
    pub is_back_face_hit: bool,
}

impl ShapeCastResult {
    /// A result without faces. The penetration depth is the distance between the contact points.
    pub fn new(
        fraction: f32,
        contact_point1: Vec3,
        contact_point2: Vec3,
        contact_normal_or_penetration_depth: Vec3,
        is_back_face_hit: bool,
        sub_shape_id1: SubShapeID,
        sub_shape_id2: SubShapeID,
        body_id2: BodyID,
    ) -> Self {
        let base = CollideShapeResult::new(
            contact_point1,
            contact_point2,
            contact_normal_or_penetration_depth,
            (contact_point2 - contact_point1).length(),
            sub_shape_id1,
            sub_shape_id2,
            body_id2,
        );
        Self { base, fraction, is_back_face_hit }
    }

    /// The result with shape 1 and shape 2 exchanged, when shape 2 moves instead.
    pub fn reversed(&self, world_space_cast_direction: Vec3) -> Self {
        let delta = self.fraction * world_space_cast_direction;
        let mut base = self.base.reversed();
        base.contact_point_on1 -= delta;
        base.contact_point_on2 -= delta;
        base.shape1_face.iter_mut().chain(base.shape2_face.iter_mut()).for_each(|v| *v -= delta);
        Self { base, ..*self }
    }
}

/// The first hit is the best, and of the hits at the start the deepest.
impl CollisionResult for ShapeCastResult {
    fn get_early_out_fraction(&self) -> f32 {
        if self.fraction > 0.0 { self.fraction } else { -self.base.penetration_depth }
    }
}
