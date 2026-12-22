// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::AABox;
use rustyjolt_math::{Float3, Vec3, square};

/// A sphere.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sphere {
    center: Float3,
    radius: f32,
}

impl Sphere {
    /// Creates a sphere.
    #[inline]
    pub const fn new(center: Vec3, radius: f32) -> Self {
        Self { center: center.store_float3(), radius }
    }

    /// The point of the sphere that is furthest in a direction.
    #[inline]
    pub fn get_support(&self, direction: Vec3) -> Vec3 {
        let length = direction.length();
        if length > 0.0 { self.get_center() + (self.radius / length) * direction } else { self.get_center() }
    }

    /// The center.
    #[inline]
    pub fn get_center(&self) -> Vec3 {
        self.center.into()
    }

    /// The radius.
    #[inline]
    pub const fn get_radius(&self) -> f32 {
        self.radius
    }

    /// Tests if two spheres overlap.
    #[inline]
    pub fn overlaps(&self, b: &Self) -> bool {
        (self.get_center() - b.get_center()).length_sq() <= square(self.radius + b.radius)
    }

    /// Tests if the sphere overlaps a box. C++: `Overlaps(const AABox &)`.
    #[inline]
    pub fn overlaps_box(&self, other: &AABox) -> bool {
        other.get_sq_distance_to(self.get_center()) <= square(self.radius)
    }

    /// Makes this the smallest sphere that contains the old sphere and `point`.
    #[inline]
    pub fn encapsulate_point(&mut self, point: Vec3) {
        let center = self.get_center();
        let d_vec = point - center;
        let d_sq = d_vec.length_sq();
        if d_sq > square(self.radius) {
            // The new diameter is the old radius + d. The center moves by the difference of the radii.
            let d = d_sq.sqrt();
            let radius = 0.5 * (self.radius + d);
            *self = Self::new(center + (radius - self.radius) / d * d_vec, radius);
        }
    }
}
