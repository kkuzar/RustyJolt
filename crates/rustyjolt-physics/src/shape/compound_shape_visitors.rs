// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the walks through the children of a compound shape do.

use super::compound_shape::{CompoundData, SubShape};
use crate::*;
use rustyjolt_geometry::*;
use rustyjolt_math::{Mat44, Quat, UVec4, Vec3, Vec4};

/// The result of a test with 4 bounding boxes.
pub(super) enum BoundsTest {
    /// Which ones to visit.
    Hits(UVec4),
    /// Where they are, and the distance that is too far. The closest one is visited first.
    Distances(Vec4, f32),
}

/// Decides which children a walk visits. Mark each function as `#[inline(always)]`.
pub(super) trait CompoundShapeVisitor {
    /// Tells if the walk must stop.
    fn should_abort(&self) -> bool;

    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest;

    /// Tests a distance of [`BoundsTest::Distances`] again before the visit, because there can be a closer hit now.
    #[inline(always)]
    fn should_visit(&self, _distance: f32) -> bool {
        true
    }

    fn visit_shape(&mut self, sub_shape: &SubShape, index: u32);
}

/// Finds the closest hit of a ray.
pub(super) struct CastRayVisitor<'a> {
    pub(super) ray: &'a RayCast,
    pub(super) inv_direction: RayInvDirection,
    pub(super) id: SubShapeIDCreator,
    pub(super) bits: u32,
    pub(super) hit: &'a mut RayCastResult,
    pub(super) is_hit: bool,
}

/// The ray in the space of the child.
#[inline(always)]
fn ray_to_child(ray: &RayCast, s: &SubShape) -> RayCast {
    ray.transformed(Mat44::inverse_rotation_translation(s.get_rotation(), s.get_position_com()))
}

impl CompoundShapeVisitor for CastRayVisitor<'_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.hit.fraction <= 0.0
    }

    #[inline(always)]
    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest {
        BoundsTest::Distances(ray_aabox4(self.ray.origin, &self.inv_direction, bounds), self.hit.fraction)
    }

    #[inline(always)]
    fn should_visit(&self, distance: f32) -> bool {
        distance < self.hit.fraction
    }

    #[inline(always)]
    fn visit_shape(&mut self, s: &SubShape, index: u32) {
        self.is_hit |= s.shape.cast_ray(&ray_to_child(self.ray, s), self.id.push_id(index, self.bits), self.hit);
    }
}

/// Finds all hits of a ray. C++ calls it `CastRayVisitorCollector`.
pub(super) struct CastRayAllVisitor<'a, 'c> {
    pub(super) ray: &'a RayCast,
    pub(super) inv_direction: RayInvDirection,
    pub(super) settings: &'a RayCastSettings,
    pub(super) id: SubShapeIDCreator,
    pub(super) bits: u32,
    pub(super) collector: &'a mut CastRayCollector<'c>,
    pub(super) filter: ShapeFilterArg<'a>,
}

impl CompoundShapeVisitor for CastRayAllVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest {
        let distances = ray_aabox4(self.ray.origin, &self.inv_direction, bounds);
        BoundsTest::Distances(distances, self.collector.get_early_out_fraction())
    }

    #[inline(always)]
    fn should_visit(&self, distance: f32) -> bool {
        distance < self.collector.get_early_out_fraction()
    }

    #[inline(always)]
    fn visit_shape(&mut self, s: &SubShape, index: u32) {
        let (ray, id) = (ray_to_child(self.ray, s), self.id.push_id(index, self.bits));
        s.shape.cast_ray_all(&ray, self.settings, id, self.collector, self.filter);
    }
}

pub(super) struct CollidePointVisitor<'a, 'c> {
    pub(super) point: Vec3,
    pub(super) id: SubShapeIDCreator,
    pub(super) bits: u32,
    pub(super) collector: &'a mut CollidePointCollector<'c>,
    pub(super) filter: ShapeFilterArg<'a>,
}

impl CompoundShapeVisitor for CollidePointVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest {
        BoundsTest::Hits(aabox4_vs_point(self.point, bounds))
    }

    #[inline(always)]
    fn visit_shape(&mut self, s: &SubShape, index: u32) {
        let transform = Mat44::inverse_rotation_translation(s.get_rotation(), s.get_position_com());
        let id = self.id.push_id(index, self.bits);
        s.shape.collide_point(transform * self.point, id, self.collector, self.filter);
    }
}

/// Casts a shape against a compound shape.
pub(super) struct CastShapeVisitor<'a, 'c> {
    inv_direction: RayInvDirection,
    box_center: Vec3,
    box_extent: Vec3,
    cast: &'a ShapeCast<'a>,
    settings: &'a ShapeCastSettings,
    scale: Vec3,
    filter: ShapeFilterArg<'a>,
    center_of_mass_transform2: &'a Mat44,
    id1: SubShapeIDCreator,
    id2: SubShapeIDCreator,
    bits: u32,
    collector: &'a mut CastShapeCollector<'c>,
}

impl<'a, 'c> CastShapeVisitor<'a, 'c> {
    pub(super) fn new(
        cast: &'a ShapeCast<'a>,
        settings: &'a ShapeCastSettings,
        compound: &CompoundData,
        scale: Vec3,
        filter: ShapeFilterArg<'a>,
        center_of_mass_transform2: &'a Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &'a mut CastShapeCollector<'c>,
    ) -> Self {
        Self {
            inv_direction: RayInvDirection::new(cast.direction),
            box_center: cast.shape_world_bounds.get_center(),
            box_extent: cast.shape_world_bounds.get_extent() + Vec3::replicate(settings.extra_convex_radius),
            cast,
            settings,
            scale,
            filter,
            center_of_mass_transform2,
            id1,
            id2,
            bits: compound.get_sub_shape_id_bits(),
            collector,
        }
    }
}

impl CompoundShapeVisitor for CastShapeVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest {
        // Enlarge the boxes by the extent of the shape, so that a ray does the same as the shape
        let bounds = aabox4_enlarge_with_extent(self.box_extent, &aabox4_scale(self.scale, bounds));
        let distances = ray_aabox4(self.box_center, &self.inv_direction, &bounds);
        BoundsTest::Distances(distances, self.collector.get_positive_early_out_fraction())
    }

    #[inline(always)]
    fn should_visit(&self, distance: f32) -> bool {
        distance < self.collector.get_positive_early_out_fraction()
    }

    #[inline(always)]
    fn visit_shape(&mut self, s: &SubShape, index: u32) {
        let local_transform = s.get_local_transform_no_scale(self.scale);
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &self.cast.post_transformed(local_transform.inversed_rotation_translation()),
            self.settings,
            &s.shape,
            s.transform_scale(self.scale),
            self.filter,
            &(*self.center_of_mass_transform2 * local_transform),
            self.id1,
            self.id2.push_id(index, self.bits),
            self.collector,
        );
    }
}

/// Finds the shapes without children that touch a box.
pub(super) struct CollectTransformedShapesVisitor<'a, 'c> {
    bounds: &'a AABox,
    local_box: OrientedBox,
    position_com: Vec3,
    rotation: Quat,
    scale: Vec3,
    id: SubShapeIDCreator,
    bits: u32,
    collector: &'a mut TransformedShapeCollector<'c>,
    filter: ShapeFilterArg<'a>,
}

impl<'a, 'c> CollectTransformedShapesVisitor<'a, 'c> {
    pub(super) fn new(
        bounds: &'a AABox,
        compound: &CompoundData,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
        id: SubShapeIDCreator,
        collector: &'a mut TransformedShapeCollector<'c>,
        filter: ShapeFilterArg<'a>,
    ) -> Self {
        let local_box = OrientedBox::from_box(Mat44::inverse_rotation_translation(rotation, position_com), bounds);
        let bits = compound.get_sub_shape_id_bits();
        Self { bounds, local_box, position_com, rotation, scale, id, bits, collector, filter }
    }
}

/// The default of C++ for a test with an [`OrientedBox`].
pub(super) const ORIENTED_BOX_EPSILON: f32 = 1.0e-6;

impl CompoundShapeVisitor for CollectTransformedShapesVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest {
        let bounds = aabox4_scale(self.scale, bounds);
        BoundsTest::Hits(aabox4_vs_oriented_box(&self.local_box, &bounds, ORIENTED_BOX_EPSILON))
    }

    #[inline(always)]
    fn visit_shape(&mut self, s: &SubShape, index: u32) {
        debug_assert!(s.is_valid_scale(self.scale));
        s.shape.collect_transformed_shapes(
            self.bounds,
            self.position_com + self.rotation * (self.scale * s.get_position_com()),
            self.rotation * s.get_rotation(),
            s.transform_scale(self.scale),
            self.id.push_id(index, self.bits),
            self.collector,
            self.filter,
        );
    }
}

/// A shape in a collision, with its scale, transform and path.
#[derive(Clone, Copy)]
pub(super) struct Collider<'a> {
    pub(super) shape: &'a Shape,
    pub(super) scale: Vec3,
    pub(super) center_of_mass_transform: Mat44,
    pub(super) id: SubShapeIDCreator,
}

/// Collides a compound shape with a shape. With `COMPOUND_IS_1` the compound is shape 1: `CollideCompoundVsShapeVisitor`
/// of C++, else it is shape 2: `CollideShapeVsCompoundVisitor`.
pub(super) struct CollideShapeVisitor<'a, 'c, const COMPOUND_IS_1: bool> {
    compound: Collider<'a>,
    other: Collider<'a>,
    /// The bounds of the other shape in the space of the compound.
    bounds: AABox,
    bits: u32,
    settings: &'a CollideShapeSettings,
    collector: &'a mut CollideShapeCollector<'c>,
    filter: ShapeFilterArg<'a>,
}

impl<'a, 'c, const COMPOUND_IS_1: bool> CollideShapeVisitor<'a, 'c, COMPOUND_IS_1> {
    #[inline(always)] // For speed: otherwise the visitor is built and copied for each pair
    pub(super) fn new(
        data: &CompoundData,
        compound: Collider<'a>,
        other: Collider<'a>,
        settings: &'a CollideShapeSettings,
        collector: &'a mut CollideShapeCollector<'c>,
        filter: ShapeFilterArg<'a>,
    ) -> Self {
        let to_compound =
            compound.center_of_mass_transform.inversed_rotation_translation() * other.center_of_mass_transform;
        let mut bounds = other.shape.get_local_bounds().scaled(other.scale).transformed(to_compound);
        bounds.expand_by(Vec3::replicate(settings.max_separation_distance));
        Self { compound, other, bounds, bits: data.get_sub_shape_id_bits(), settings, collector, filter }
    }
}

impl<const COMPOUND_IS_1: bool> CompoundShapeVisitor for CollideShapeVisitor<'_, '_, COMPOUND_IS_1> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest {
        BoundsTest::Hits(aabox4_vs_box(&self.bounds, &aabox4_scale(self.compound.scale, bounds)))
    }

    #[inline(always)]
    fn visit_shape(&mut self, s: &SubShape, index: u32) {
        let Collider { scale, center_of_mass_transform, id, .. } = self.compound;
        let child = Collider {
            shape: &s.shape,
            scale: s.transform_scale(scale),
            center_of_mass_transform: center_of_mass_transform * s.get_local_transform_no_scale(scale),
            id: id.push_id(index, self.bits),
        };
        let (c1, c2) = if COMPOUND_IS_1 { (child, self.other) } else { (self.other, child) };
        CollisionDispatch::collide_shape_vs_shape(
            c1.shape,
            c2.shape,
            c1.scale,
            c2.scale,
            &c1.center_of_mass_transform,
            &c2.center_of_mass_transform,
            c1.id,
            c2.id,
            self.settings,
            self.collector,
            self.filter,
        );
    }
}

/// Finds the numbers of the children whose bounds pass a test, until `indices` is full.
pub(super) struct GetIntersectingSubShapesVisitor<'a, F> {
    pub(super) test: F,
    pub(super) indices: &'a mut [u32],
    pub(super) num_results: usize,
}

impl<F: Fn(&AABox4) -> UVec4> CompoundShapeVisitor for GetIntersectingSubShapesVisitor<'_, F> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.num_results >= self.indices.len()
    }

    #[inline(always)]
    fn test_bounds(&self, bounds: &AABox4) -> BoundsTest {
        BoundsTest::Hits((self.test)(bounds))
    }

    #[inline(always)]
    fn visit_shape(&mut self, _: &SubShape, index: u32) {
        // The mutable compound does not stop at once. C++ then writes behind the end of the buffer
        if let Some(place) = self.indices.get_mut(self.num_results) {
            *place = index;
            self.num_results += 1;
        }
    }
}
