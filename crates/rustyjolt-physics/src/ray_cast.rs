// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{BodyID, CollisionResult, EBackFaceMode, SubShapeID};
use rustyjolt_math::{DMat44, DVec3, Mat44, RVec3, Vec3};

/// A ray. C++ calls it `RayCast` for `Vec3` and `RRayCast` for `RVec3`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RayCastT<V> {
    /// The start of the ray.
    pub origin: V,
    /// The direction and length of the ray. There are no hits after its end.
    pub direction: Vec3,
}

/// A ray in single precision.
pub type RayCast = RayCastT<Vec3>;
/// A ray in world space. `from` converts from and to [`RayCast`].
pub type RRayCast = RayCastT<RVec3>;

macro_rules! ray_cast {
    ($V:ident, $Mat:ident) => {
        impl RayCastT<$V> {
            /// The ray after `transform`.
            pub fn transformed(self, transform: $Mat) -> Self {
                let origin = transform * self.origin;
                Self { origin, direction: Vec3::from(transform * (self.origin + self.direction) - origin) }
            }

            /// The ray after a translation.
            pub fn translated(self, translation: $V) -> Self {
                Self { origin: translation + self.origin, ..self }
            }

            /// A point on the ray: 0 is the start and 1 the end.
            pub fn get_point_on_ray(self, fraction: f32) -> $V {
                self.origin + fraction * self.direction
            }
        }
    };
}

ray_cast!(Vec3, Mat44);
ray_cast!(DVec3, DMat44);

impl From<RayCastT<Vec3>> for RayCastT<DVec3> {
    fn from(ray: RayCastT<Vec3>) -> Self {
        Self { origin: ray.origin.into(), direction: ray.direction }
    }
}

impl From<RayCastT<DVec3>> for RayCastT<Vec3> {
    fn from(ray: RayCastT<DVec3>) -> Self {
        Self { origin: ray.origin.into(), direction: ray.direction }
    }
}

/// The settings of `CastRay`.
#[derive(Clone, Copy, Debug)]
pub struct RayCastSettings {
    /// How to treat the back of triangles.
    pub back_face_mode_triangles: EBackFaceMode,
    /// How to treat the back of convex shapes.
    pub back_face_mode_convex: EBackFaceMode,
    /// If a ray that starts in a convex shape has a hit at fraction 0.
    pub treat_convex_as_solid: bool,
}

impl RayCastSettings {
    /// Sets the mode for triangles and convex shapes.
    pub fn set_back_face_mode(&mut self, mode: EBackFaceMode) {
        self.back_face_mode_triangles = mode;
        self.back_face_mode_convex = mode;
    }
}

impl Default for RayCastSettings {
    fn default() -> Self {
        Self {
            back_face_mode_triangles: EBackFaceMode::default(),
            back_face_mode_convex: EBackFaceMode::default(),
            treat_convex_as_solid: true,
        }
    }
}

/// A hit of a ray or other cast with the bounding box of a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BroadPhaseCastResult {
    /// The body.
    pub body_id: BodyID,
    /// Where on the cast the hit is: 0 is the start and 1 the end.
    pub fraction: f32,
}

/// No hit: the fraction is a little more than 1.
impl Default for BroadPhaseCastResult {
    fn default() -> Self {
        Self { body_id: BodyID::INVALID, fraction: 1.0 + f32::EPSILON }
    }
}

impl CollisionResult for BroadPhaseCastResult {
    fn get_early_out_fraction(&self) -> f32 {
        self.fraction
    }
}

/// A hit of a ray with a shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayCastResult {
    /// The body.
    pub body_id: BodyID,
    /// Where on the ray the hit is: 0 is the start and 1 the end.
    pub fraction: f32,
    /// The element of the shape.
    pub sub_shape_id2: SubShapeID,
}

/// No hit: the fraction is a little more than 1.
impl Default for RayCastResult {
    fn default() -> Self {
        Self { body_id: BodyID::INVALID, fraction: 1.0 + f32::EPSILON, sub_shape_id2: SubShapeID::default() }
    }
}

impl CollisionResult for RayCastResult {
    fn get_early_out_fraction(&self) -> f32 {
        self.fraction
    }
}

/// A shape that contains a point.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CollidePointResult {
    /// The body.
    pub body_id: BodyID,
    /// The element of the shape.
    pub sub_shape_id2: SubShapeID,
}

/// All hits are equal.
impl CollisionResult for CollidePointResult {
    fn get_early_out_fraction(&self) -> f32 {
        0.0
    }
}
