// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{IndexedTriangleNoMaterial, Plane, Triangle};
use rustyjolt_math::{DMat44, DVec3, Float3, Mat44, RMat44, RVec3, UVec4, Vec3};
use rustyjolt_stream::rtti;

/// An axis aligned box. The default is an empty box, that contains nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AABox {
    /// The lowest corner.
    pub min: Vec3,
    /// The highest corner.
    pub max: Vec3,
}

rtti!(AABox, "AABox" { "mMin": min, "mMax": max });

impl Default for AABox {
    #[inline]
    fn default() -> Self {
        Self::new(Vec3::replicate(f32::MAX), Vec3::replicate(-f32::MAX))
    }
}

impl AABox {
    /// Creates a box.
    #[inline]
    pub const fn new(min: Vec3, max: Vec3) -> Self {
        Self { min, max }
    }

    /// Creates a box from doubles, rounded so that it does not become smaller. C++: `AABox(DVec3Arg, DVec3Arg)`.
    #[inline]
    pub fn new_d(min: DVec3, max: DVec3) -> Self {
        Self::new(min.to_vec3_round_down(), max.to_vec3_round_up())
    }

    /// Creates a cube around a sphere. C++: `AABox(Vec3Arg, float)`.
    #[inline]
    pub fn from_center_and_radius(center: Vec3, radius: f32) -> Self {
        Self::new(center - Vec3::replicate(radius), center + Vec3::replicate(radius))
    }

    /// The box around 2 points.
    #[inline]
    pub fn from_two_points(p1: Vec3, p2: Vec3) -> Self {
        Self::new(Vec3::min(p1, p2), Vec3::max(p1, p2))
    }

    /// The box around a triangle.
    #[inline]
    pub fn from_triangle(vertices: &[Float3], triangle: &IndexedTriangleNoMaterial) -> Self {
        let [v0, v1, v2] = triangle.idx.map(|i| vertices[i as usize].into());
        let mut b = Self::from_two_points(v0, v1);
        b.encapsulate(v2);
        b
    }

    /// The largest box whose size is finite.
    #[inline]
    pub const fn biggest() -> Self {
        Self::new(Vec3::replicate(-0.5 * f32::MAX), Vec3::replicate(0.5 * f32::MAX))
    }

    /// Makes the box empty.
    #[inline]
    pub fn set_empty(&mut self) {
        *self = Self::default();
    }

    /// Tests if no side has a negative length.
    #[inline]
    pub fn is_valid(&self) -> bool {
        Vec3::less_or_equal(self.min, self.max).test_all_xyz_true()
    }

    /// Makes the box contain a point.
    #[inline]
    pub fn encapsulate(&mut self, pos: Vec3) {
        *self = Self::new(Vec3::min(self.min, pos), Vec3::max(self.max, pos));
    }

    /// Makes the box contain another box. C++: `Encapsulate(const AABox &)`.
    #[inline]
    pub fn encapsulate_box(&mut self, rhs: &Self) {
        *self = Self::new(Vec3::min(self.min, rhs.min), Vec3::max(self.max, rhs.max));
    }

    /// Makes the box contain a triangle. C++: `Encapsulate(const Triangle &)`.
    #[inline]
    pub fn encapsulate_triangle(&mut self, rhs: &Triangle) {
        rhs.v.iter().for_each(|&v| self.encapsulate(v.into()));
    }

    /// Makes the box contain a triangle. C++: `Encapsulate(const VertexList &, const IndexedTriangle &)`.
    #[inline]
    pub fn encapsulate_indexed_triangle(&mut self, vertices: &[Float3], triangle: &IndexedTriangleNoMaterial) {
        triangle.idx.iter().for_each(|&i| self.encapsulate(vertices[i as usize].into()));
    }

    /// The part that is in both boxes. It is not valid when there is none.
    #[inline]
    pub fn intersect(&self, other: &Self) -> Self {
        Self::new(Vec3::max(self.min, other.min), Vec3::min(self.max, other.max))
    }

    /// Moves the highest corner so that each side has at least this length.
    #[inline]
    pub fn ensure_minimal_edge_length(&mut self, min_edge_length: f32) {
        let min_length = Vec3::replicate(min_edge_length);
        let too_short = Vec3::less(self.max - self.min, min_length);
        self.max = Vec3::select(self.max, self.min + min_length, too_short);
    }

    /// Moves each side outwards.
    #[inline]
    pub fn expand_by(&mut self, vector: Vec3) {
        self.min -= vector;
        self.max += vector;
    }

    /// The center.
    #[inline]
    pub fn get_center(&self) -> Vec3 {
        0.5 * (self.min + self.max)
    }

    /// Half of the size.
    #[inline]
    pub fn get_extent(&self) -> Vec3 {
        0.5 * (self.max - self.min)
    }

    /// The size.
    #[inline]
    pub fn get_size(&self) -> Vec3 {
        self.max - self.min
    }

    /// The area of all sides together.
    #[inline]
    pub fn get_surface_area(&self) -> f32 {
        let e = self.get_size();
        2.0 * (e.get_x() * e.get_y() + e.get_x() * e.get_z() + e.get_y() * e.get_z())
    }

    /// The volume.
    #[inline]
    pub fn get_volume(&self) -> f32 {
        let e = self.get_size();
        e.get_x() * e.get_y() * e.get_z()
    }

    /// Tests if the box contains a point, which is a `Vec3` or a `DVec3`.
    #[inline]
    pub fn contains(&self, point: impl Into<Vec3>) -> bool {
        let point = point.into();
        self.contains_box(&Self::new(point, point))
    }

    /// Tests if the box contains another box. C++: `Contains(const AABox &)`.
    #[inline]
    pub fn contains_box(&self, other: &Self) -> bool {
        UVec4::and(Vec3::less_or_equal(self.min, other.min), Vec3::greater_or_equal(self.max, other.max))
            .test_all_xyz_true()
    }

    /// Tests if two boxes overlap.
    #[inline]
    pub fn overlaps(&self, other: &Self) -> bool {
        !UVec4::or(Vec3::greater(self.min, other.max), Vec3::less(self.max, other.min)).test_any_xyz_true()
    }

    /// Tests if the plane goes through the box. C++: `Overlaps(const Plane &)`.
    #[inline]
    pub fn overlaps_plane(&self, plane: &Plane) -> bool {
        let normal = plane.get_normal();
        let dist_normal = plane.signed_distance(self.get_support(normal));
        let dist_min_normal = plane.signed_distance(self.get_support(-normal));
        // Without overlap, both support points are on the same side of the plane
        dist_normal * dist_min_normal <= 0.0
    }

    /// Moves the box.
    #[inline]
    pub fn translate(&mut self, translation: Vec3) {
        self.min += translation;
        self.max += translation;
    }

    /// Moves the box, rounded so that it does not become smaller. C++: `Translate(DVec3Arg)`.
    #[inline]
    pub fn translate_d(&mut self, translation: DVec3) {
        *self = Self::new_d(DVec3::from(self.min) + translation, DVec3::from(self.max) + translation);
    }

    /// [`AABox::translate`] or [`AABox::translate_d`], depending on the precision.
    #[inline]
    pub fn translate_r(&mut self, translation: RVec3) {
        #[cfg(not(feature = "double-precision"))]
        self.translate(translation);
        #[cfg(feature = "double-precision")]
        self.translate_d(translation);
    }

    /// The box around the transformed box.
    #[inline]
    pub fn transformed(&self, matrix: Mat44) -> Self {
        let mut b = Self::new(matrix.get_translation(), matrix.get_translation());

        // The extreme points come from the products of min and max with each column of the matrix
        for c in 0..3 {
            let col = matrix.get_column3(c);
            let product = Self::from_two_points(col * self.min[c], col * self.max[c]);
            b.min += product.min;
            b.max += product.max;
        }
        b
    }

    /// The box around the transformed box. C++: `Transformed(DMat44Arg)`.
    #[inline]
    pub fn transformed_d(&self, matrix: DMat44) -> Self {
        let mut b = self.transformed(matrix.get_rotation());
        b.translate_d(matrix.get_translation());
        b
    }

    /// [`AABox::transformed`] or [`AABox::transformed_d`], depending on the precision.
    #[inline]
    pub fn transformed_r(&self, matrix: RMat44) -> Self {
        #[cfg(not(feature = "double-precision"))]
        let b = self.transformed(matrix);
        #[cfg(feature = "double-precision")]
        let b = self.transformed_d(matrix);
        b
    }

    /// Scales the box. The scale can be negative, and different for each axis.
    #[inline]
    pub fn scaled(&self, scale: Vec3) -> Self {
        Self::from_two_points(self.min * scale, self.max * scale)
    }

    /// The point of the box that is furthest in a direction.
    #[inline]
    pub fn get_support(&self, direction: Vec3) -> Vec3 {
        Vec3::select(self.max, self.min, Vec3::less(direction, Vec3::zero()))
    }

    /// The vertices of the face that is furthest in the opposite direction.
    pub fn get_supporting_face(&self, direction: Vec3) -> [Vec3; 4] {
        let axis = direction.abs().get_highest_component_index();
        // For each vertex: which axes use `max`
        let corners = match (axis, direction[axis] < 0.0) {
            (0, true) => [0b100, 0b110, 0b111, 0b101],
            (1, true) => [0b010, 0b011, 0b111, 0b110],
            (_, true) => [0b001, 0b101, 0b111, 0b011],
            (0, false) => [0b000, 0b001, 0b011, 0b010],
            (1, false) => [0b000, 0b100, 0b101, 0b001],
            (_, false) => [0b000, 0b010, 0b110, 0b100],
        };
        corners.map(|c| {
            let pick = |axis: usize| if c >> (2 - axis) & 1 == 0 { self.min[axis] } else { self.max[axis] };
            Vec3::new(pick(0), pick(1), pick(2))
        })
    }

    /// The point in the box that is closest to `point`.
    #[inline]
    pub fn get_closest_point(&self, point: Vec3) -> Vec3 {
        Vec3::min(Vec3::max(point, self.min), self.max)
    }

    /// The squared distance of a point to the box, 0 when the point is in the box.
    #[inline]
    pub fn get_sq_distance_to(&self, point: Vec3) -> f32 {
        (self.get_closest_point(point) - point).length_sq()
    }
}
