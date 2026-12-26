// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{BodyID, CollideSettingsBase, CollideShapeResult, CollisionResult, EBackFaceMode, Shape, SubShapeID};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{DMat44, DVec3, Mat44, RMat44, Vec3};

/// A shape that moves along a line without rotation. C++ calls it `ShapeCast` for `Mat44` and `RShapeCast` for `RMat44`.
#[derive(Clone, Copy, Debug)]
pub struct ShapeCastT<'a, M> {
    /// The shape that moves. It cannot be a mesh.
    pub shape: &'a Shape,
    /// Its scale in local space.
    pub scale: Vec3,
    /// The transform of its center of mass at the start.
    pub center_of_mass_start: M,
    /// The direction and length of the cast. There are no hits after its end.
    pub direction: Vec3,
    /// The bounding box at the start, in the space of the cast.
    pub shape_world_bounds: AABox,
}

/// A cast in single precision.
pub type ShapeCast<'a> = ShapeCastT<'a, Mat44>;
/// A cast in world space.
pub type RShapeCast<'a> = ShapeCastT<'a, RMat44>;

macro_rules! shape_cast {
    ($V:ident, $Mat:ident, $get_world_space_bounds:ident) => {
        impl<'a> ShapeCastT<'a, $Mat> {
            /// Creates a cast and calculates the bounding box.
            pub fn new(shape: &'a Shape, scale: Vec3, center_of_mass_start: $Mat, direction: Vec3) -> Self {
                let shape_world_bounds = shape.$get_world_space_bounds(center_of_mass_start, scale);
                Self { shape, scale, center_of_mass_start, direction, shape_world_bounds }
            }

            /// Creates a cast from the transform of the space in which the shape was created.
            pub fn from_world_transform(shape: &'a Shape, scale: Vec3, transform: $Mat, direction: Vec3) -> Self {
                Self::new(shape, scale, transform.pre_translated(shape.get_center_of_mass()), direction)
            }

            /// The cast after a translation.
            pub fn post_translated(&self, translation: $V) -> Self {
                Self::new(
                    self.shape,
                    self.scale,
                    self.center_of_mass_start.post_translated(translation),
                    self.direction,
                )
            }

            /// The position of the center of mass: 0 is the start and 1 the end.
            pub fn get_point_on_ray(&self, fraction: f32) -> $V {
                self.center_of_mass_start.get_translation() + fraction * self.direction
            }
        }
    };
}

shape_cast!(Vec3, Mat44, get_world_space_bounds);
shape_cast!(DVec3, DMat44, get_world_space_bounds_d);

macro_rules! convert {
    ($From:ident, $To:ident, $cast:ident => $center_of_mass_start:expr) => {
        /// The bounding box stays the same.
        impl<'a> From<ShapeCastT<'a, $From>> for ShapeCastT<'a, $To> {
            fn from($cast: ShapeCastT<'a, $From>) -> Self {
                Self {
                    shape: $cast.shape,
                    scale: $cast.scale,
                    center_of_mass_start: $center_of_mass_start,
                    direction: $cast.direction,
                    shape_world_bounds: $cast.shape_world_bounds,
                }
            }
        }
    };
}

convert!(DMat44, Mat44, cast => cast.center_of_mass_start.to_mat44());
convert!(Mat44, DMat44, cast => cast.center_of_mass_start.into());

impl ShapeCast<'_> {
    /// The cast after `transform`.
    pub fn post_transformed(&self, transform: Mat44) -> Self {
        Self::new(self.shape, self.scale, transform * self.center_of_mass_start, transform.multiply_3x3(self.direction))
    }
}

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
    /// Goes on when rounding stops the search before the shapes touch. C++ does not (the default): it can then give a hit
    /// that is too early, with a gap and a wrong normal.
    pub continue_cast: bool,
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
