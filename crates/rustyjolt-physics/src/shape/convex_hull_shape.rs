// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::rtti;

unported_shape!(ConvexHullShape, Convex, ConvexHull, ConvexHullShapeSettings(base.base));
unported_support!(HullWithConvex<'a>, HullWithConvexScaled<'a>);
unported_triangles!(HullTriangles);

/// Creates the convex hull of points.
#[derive(Clone)]
pub struct ConvexHullShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// The points.
    pub points: Vec<Vec3>,
    /// The largest convex radius. The shape gets a smaller one if it is too small for it.
    pub max_convex_radius: f32,
    /// How far the corners can move when the hull shrinks by the convex radius and grows again.
    pub max_error_convex_radius: f32,
    /// Points that are less than this outside of the hull are left out.
    pub hull_tolerance: f32,
}

rtti!(ConvexHullShapeSettings, "ConvexHullShapeSettings": dyn ShapeSettings {
    ..base, "mPoints": points, "mMaxConvexRadius": max_convex_radius, "mMaxErrorConvexRadius": max_error_convex_radius, "mHullTolerance": hull_tolerance
});

impl Default for ConvexHullShapeSettings {
    fn default() -> Self {
        Self {
            base: ConvexShapeSettings::default(),
            points: Vec::new(),
            max_convex_radius: 0.0,
            max_error_convex_radius: 0.05,
            hull_tolerance: 1.0e-3,
        }
    }
}

impl ConvexHullShapeSettings {
    /// The settings with the default density. The convex radius is [`DEFAULT_CONVEX_RADIUS`] by default in C++.
    pub fn new(points: Vec<Vec3>, max_convex_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            points,
            max_convex_radius,
            ..Self::default()
        }
    }
}
