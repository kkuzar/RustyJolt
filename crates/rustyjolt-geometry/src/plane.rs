// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::*;
use rustyjolt_stream::rtti;

/// An infinite plane: `x . normal + constant = 0`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Plane {
    /// XYZ is the normal, W the constant.
    normal_and_constant: Vec4,
}

rtti!(Plane, "Plane" { "mNormalAndConstant": normal_and_constant });

impl Plane {
    /// Creates a plane.
    #[inline]
    pub const fn new(normal: Vec3, constant: f32) -> Self {
        Self { normal_and_constant: Vec4::from_vec3(normal, constant) }
    }

    /// Creates a plane from a point on it and its normal.
    #[inline]
    pub fn from_point_and_normal(point: Vec3, normal: Vec3) -> Self {
        Self::new(normal, -normal.dot(point))
    }

    /// As [`Plane::from_point_and_normal`], but calculates the constant with doubles.
    /// C++: `sFromPointAndNormal(DVec3Arg, Vec3Arg)`.
    #[inline]
    pub fn from_point_and_normal_d(point: DVec3, normal: Vec3) -> Self {
        Self::new(normal, -(DVec3::from(normal).dot(point) as f32))
    }

    /// [`Plane::from_point_and_normal`] or [`Plane::from_point_and_normal_d`], depending on the precision.
    #[inline]
    pub fn from_point_and_normal_r(point: RVec3, normal: Vec3) -> Self {
        #[cfg(not(feature = "double-precision"))]
        let plane = Self::from_point_and_normal(point, normal);
        #[cfg(feature = "double-precision")]
        let plane = Self::from_point_and_normal_d(point, normal);
        plane
    }

    /// Creates a plane from 3 points in counterclockwise order. C++ calls it `sFromPointsCCW`.
    #[inline]
    pub fn from_points_ccw(v1: Vec3, v2: Vec3, v3: Vec3) -> Self {
        Self::from_point_and_normal(v1, (v2 - v1).cross(v3 - v1).normalized())
    }

    /// The normal.
    #[inline]
    pub fn get_normal(&self) -> Vec3 {
        self.normal_and_constant.into()
    }

    /// Sets the normal.
    #[inline]
    pub fn set_normal(&mut self, normal: Vec3) {
        *self = Self::new(normal, self.get_constant());
    }

    /// The constant.
    #[inline]
    pub const fn get_constant(&self) -> f32 {
        self.normal_and_constant.get_w()
    }

    /// Sets the constant.
    #[inline]
    pub fn set_constant(&mut self, constant: f32) {
        self.normal_and_constant.set_w(constant);
    }

    /// The normal and the constant for storage.
    #[inline]
    pub const fn store_float4(&self) -> Float4 {
        self.normal_and_constant.store_float4()
    }

    /// Moves the plane by `distance` in the direction of its normal.
    #[inline]
    pub fn offset(&self, distance: f32) -> Self {
        (self.normal_and_constant - Vec4::from_vec3(Vec3::zero(), distance)).into()
    }

    /// Transforms the plane.
    #[inline]
    pub fn get_transformed(&self, transform: Mat44) -> Self {
        let normal = transform.multiply_3x3(self.get_normal());
        Self::new(normal, self.get_constant() - transform.get_translation().dot(normal))
    }

    /// Scales the plane. The scale can be negative, and different for each axis.
    #[inline]
    pub fn scaled(&self, scale: Vec3) -> Self {
        let normal = self.get_normal() / scale;
        let length = normal.length();
        Self::new(normal / length, self.get_constant() / length)
    }

    /// The distance of a point to the plane, negative behind the plane.
    #[inline]
    pub fn signed_distance(&self, point: Vec3) -> f32 {
        point.dot(self.get_normal()) + self.get_constant()
    }

    /// The point on the plane that is closest to `point`.
    #[inline]
    pub fn project_point_on_plane(&self, point: Vec3) -> Vec3 {
        point - self.get_normal() * self.signed_distance(point)
    }

    /// The point that is on all 3 planes, `None` when there is not exactly one.
    pub fn intersect_planes(p1: &Self, p2: &Self, p3: &Self) -> Option<Vec3> {
        // This solves:
        // |ax, ay, az, aw|   | x |   | 0 |
        // |bx, by, bz, bw| * | y | = | 0 |
        // |cx, cy, cz, cw|   | z |   | 0 |
        // | 0,  0,  0,  1|   | 1 |   | 1 |
        let (a, b, c) = (p1.normal_and_constant, p2.normal_and_constant, p3.normal_and_constant);

        let denominator = Vec3::from(a).dot(Vec3::from(b).cross(c.into()));
        if denominator == 0.0 {
            return None;
        }

        // [aw*(bz*cy-by*cz)+ay*(bw*cz-bz*cw)+az*(by*cw-bw*cy)]
        // [aw*(bx*cz-bz*cx)+ax*(bz*cw-bw*cz)+az*(bw*cx-bx*cw)]
        // [aw*(by*cx-bx*cy)+ax*(bw*cy-by*cw)+ay*(bx*cw-bw*cx)]
        const X: usize = SWIZZLE_X;
        const Y: usize = SWIZZLE_Y;
        const Z: usize = SWIZZLE_Z;
        const W: usize = SWIZZLE_W;
        const U: usize = SWIZZLE_UNUSED;
        let numerator = a.splat_w()
            * (b.swizzle::<Z, X, Y, U>() * c.swizzle::<Y, Z, X, U>()
                - b.swizzle::<Y, Z, X, U>() * c.swizzle::<Z, X, Y, U>())
            + a.swizzle::<Y, X, X, U>()
                * (b.swizzle::<W, Z, W, U>() * c.swizzle::<Z, W, Y, U>()
                    - b.swizzle::<Z, W, Y, U>() * c.swizzle::<W, Z, W, U>())
            + a.swizzle::<Z, Z, Y, U>()
                * (b.swizzle::<Y, W, X, U>() * c.swizzle::<W, X, W, U>()
                    - b.swizzle::<W, X, W, U>() * c.swizzle::<Y, W, X, U>());
        Some(Vec3::from(numerator) / denominator)
    }
}

/// XYZ is the normal, W the constant.
impl From<Vec4> for Plane {
    #[inline]
    fn from(normal_and_constant: Vec4) -> Self {
        Self { normal_and_constant }
    }
}
