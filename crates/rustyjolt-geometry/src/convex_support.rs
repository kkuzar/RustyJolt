// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{AABox, Sphere};
use rustyjolt_math::{Mat44, Vec3};

/// A convex object that GJK and EPA can work with. The algorithms are compiled for each type of object.
pub trait Support {
    /// The point of the object that is furthest in `direction`, which has any length and can be zero.
    fn get_support(&self, direction: Vec3) -> Vec3;
}

impl<T: Support + ?Sized> Support for &T {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        (**self).get_support(direction)
    }
}

impl Support for AABox {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        self.get_support(direction)
    }
}

impl Support for Sphere {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        self.get_support(direction)
    }
}

/// Transforms a convex object. Of the scales, only a uniform one is possible.
#[derive(Clone, Copy, Debug)]
pub struct TransformedConvexObject<T> {
    /// The transform.
    pub transform: Mat44,
    /// The object that is transformed.
    pub object: T,
}

impl<T: Support> Support for TransformedConvexObject<T> {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        self.transform * self.object.get_support(self.transform.multiply_3x3_transposed(direction))
    }
}

/// Adds a convex radius to an object.
#[derive(Clone, Copy, Debug)]
pub struct AddConvexRadius<T> {
    /// The object without the radius.
    pub object: T,
    /// The radius.
    pub radius: f32,
}

impl<T: Support> Support for AddConvexRadius<T> {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        let length = direction.length();
        let support = self.object.get_support(direction);
        if length > 0.0 { support + (self.radius / length) * direction } else { support }
    }
}

/// The Minkowski difference A - B.
#[derive(Clone, Copy, Debug)]
pub struct MinkowskiDifference<A, B> {
    /// Object A.
    pub object_a: A,
    /// Object B.
    pub object_b: B,
}

impl<A: Support, B: Support> Support for MinkowskiDifference<A, B> {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        self.object_a.get_support(direction) - self.object_b.get_support(-direction)
    }
}

/// A point as a convex object.
#[derive(Clone, Copy, Debug)]
pub struct PointConvexSupport(pub Vec3);

impl Support for PointConvexSupport {
    #[inline(always)]
    fn get_support(&self, _direction: Vec3) -> Vec3 {
        self.0
    }
}

/// A triangle as a convex object.
#[derive(Clone, Copy, Debug)]
pub struct TriangleConvexSupport(pub [Vec3; 3]);

impl Support for TriangleConvexSupport {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        // Project vertices on direction
        let [v1, v2, v3] = self.0;
        let d1 = v1.dot(direction);
        let d2 = v2.dot(direction);
        let d3 = v3.dot(direction);

        // Return vertex with biggest projection. The index instead of the vertex, so that the compiler does not make a
        // branch that is hard to predict.
        let best13 = if d1 > d3 { 0 } else { 2 };
        let best23 = if d2 > d3 { 1 } else { 2 };
        self.0[if d1 > d2 { best13 } else { best23 }]
    }
}

/// A polygon as a convex object. It must have at least one vertex.
#[derive(Clone, Copy, Debug)]
pub struct PolygonConvexSupport<'a>(pub &'a [Vec3]);

impl Support for PolygonConvexSupport<'_> {
    #[inline]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        // The index instead of the point, so that the compiler does not make a branch that is hard to predict
        let mut best = 0;
        let mut best_dot = self.0[0].dot(direction);
        for (i, v) in self.0.iter().enumerate().skip(1) {
            let dot = v.dot(direction);
            if dot > best_dot {
                best_dot = dot;
                best = i;
            }
        }
        self.0[best]
    }
}
