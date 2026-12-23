// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Rays, collide and cast against the triangles of a height field, and soft body vertices.

use super::HeightFieldShape;
use super::walk::{HeightFieldVisitor, Walk};
use crate::*;
use rustyjolt_geometry::{
    AABox4, ChildrenToVisit, DistanceStack, RayInvDirection, aabox4_distance_sq_to_point, aabox4_enlarge_with_extent,
    aabox4_scale, aabox4_vs_box, aabox4_vs_sphere, ray_aabox4, ray_triangle,
};
use rustyjolt_math::{Mat44, UVec4, Vec3, Vec4};

/// All lanes of a box with collision.
#[inline(always)]
pub(super) fn is_valid(bounds: &AABox4) -> UVec4 {
    Vec4::less_or_equal(bounds.min[1], bounds.max[1])
}

/// The distance of a box without collision.
#[inline(always)]
fn only_valid(bounds: &AABox4, distances: Vec4) -> Vec4 {
    Vec4::select(Vec4::replicate(f32::MAX), distances, is_valid(bounds))
}

impl HeightFieldShape {
    /// The sub shape ID of a triangle of the square at `x`, `y`.
    #[inline(always)]
    pub(super) fn encode_sub_shape_id(&self, id: SubShapeIDCreator, x: u32, y: u32, triangle: u32) -> SubShapeID {
        let value = (x + y * self.sample_count) * 2 + triangle;
        id.push_id(value, self.get_sub_shape_id_bits_recursive()).get_id()
    }

    /// The active edges of a triangle. Only those of the lower triangles are stored, the upper ones are those of their
    /// neighbours. C++ calls it `GetEdgeFlags`.
    #[inline(always)]
    pub(super) fn edge_flags(&self, x: u32, y: u32, triangle: u32) -> u8 {
        let squares = self.sample_count as usize - 1;
        let (x, y) = (x as usize, y as usize);
        let stored = |x: usize, y: usize| self.data.get(self.data.edges + 3 * (x + y * squares)) as u8 & 0b111;
        if triangle == 0 {
            return stored(x, y);
        }
        let diagonal = u8::from(stored(x, y) & 0b100 != 0);
        let vertical = if x == squares - 1 || stored(x + 1, y) & 0b001 != 0 { 0b010 } else { 0 };
        let horizontal = if y == 0 || stored(x, y - 1) & 0b010 != 0 { 0b100 } else { 0 };
        diagonal | vertical | horizontal
    }

    pub(super) fn cast_ray_closest(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let mut visitor = CastRayVisitor {
            shape: self,
            ray,
            inv_direction: RayInvDirection::new(ray.direction),
            id,
            hit,
            is_hit: false,
            distances: DistanceStack::default(),
        };
        Walk::default().run(self, &mut visitor);
        visitor.is_hit
    }

    pub(super) fn cast_ray_collect(
        &self,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
    ) {
        let mut visitor = CastRayAllVisitor {
            shape: self,
            ray,
            inv_direction: RayInvDirection::new(ray.direction),
            back_face_mode: settings.back_face_mode_triangles,
            id,
            collector,
            distances: DistanceStack::default(),
        };
        Walk::default().run(self, &mut visitor);
    }

    pub(super) fn collide_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
        let collider = CollideSoftBodyVerticesVsTriangles::new(center_of_mass_transform, scale);
        let mut visitor = SoftBodyVisitor { collider, distances: DistanceStack::default() };
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            visitor.collider.start_vertex(v);
            Walk::default().run(self, &mut visitor);
            visitor.collider.finish_vertex(v, colliding_shape_index);
        }
    }

    fn collide_convex_vs_height_field(
        shape1: &Shape,
        shape2: &Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: &Mat44,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        settings: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        _filter: ShapeFilterArg,
    ) {
        let Shape::HeightField(shape2) = shape2 else { return };
        let mut buffers = Default::default();
        let collider = CollideConvexVsTriangles::new(
            shape1,
            scale1,
            scale2,
            *center_of_mass_transform1,
            *center_of_mass_transform2,
            id1.get_id(),
            settings,
            collector,
            &mut buffers,
        );
        Walk::default().run(shape2, &mut CollideConvexVisitor { collider, shape: shape2, id: id2 });
    }

    fn collide_sphere_vs_height_field(
        shape1: &Shape,
        shape2: &Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: &Mat44,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        settings: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        _filter: ShapeFilterArg,
    ) {
        let (Shape::Sphere(shape1), Shape::HeightField(shape2)) = (shape1, shape2) else { return };
        let collider = CollideSphereVsTriangles::new(
            shape1,
            scale1,
            scale2,
            *center_of_mass_transform1,
            *center_of_mass_transform2,
            id1.get_id(),
            settings,
            collector,
        );
        Walk::default().run(shape2, &mut CollideSphereVisitor { collider, shape: shape2, id: id2 });
    }

    fn cast_convex_vs_height_field(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        _filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        let Shape::HeightField(shape) = shape else { return };
        let mut buffer = SupportBuffer::default();
        let transform2 = *center_of_mass_transform2;
        let caster = CastConvexVsTriangles::new(shape_cast, settings, scale, transform2, id1, collector, &mut buffer);
        let bounds = &shape_cast.shape_world_bounds;
        let mut visitor = CastConvexVisitor {
            caster,
            shape,
            id: id2,
            inv_direction: RayInvDirection::new(shape_cast.direction),
            box_center: bounds.get_center(),
            box_extent: bounds.get_extent() + Vec3::replicate(settings.extra_convex_radius),
            distances: DistanceStack::default(),
        };
        Walk::default().run(shape, &mut visitor);
    }

    fn cast_sphere_vs_height_field(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        _filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        let (Shape::Sphere(sphere), Shape::HeightField(shape)) = (shape_cast.shape, shape) else { return };
        let transform2 = *center_of_mass_transform2;
        let mut visitor = CastSphereVisitor {
            caster: CastSphereVsTriangles::new(sphere, shape_cast, settings, scale, transform2, id1, collector),
            shape,
            id: id2,
            inv_direction: RayInvDirection::new(shape_cast.direction),
            distances: DistanceStack::default(),
        };
        Walk::default().run(shape, &mut visitor);
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        use EShapeSubType::{HeightField, Sphere};
        for s in EShapeSubType::CONVEX {
            dispatch.register_collide_shape(s, HeightField, Self::collide_convex_vs_height_field);
            dispatch.register_cast_shape(s, HeightField, Self::cast_convex_vs_height_field);

            dispatch.register_cast_shape(HeightField, s, CollisionDispatch::reversed_cast_shape);
            dispatch.register_collide_shape(HeightField, s, CollisionDispatch::reversed_collide_shape);
        }

        // Specialized collision functions
        dispatch.register_collide_shape(Sphere, HeightField, Self::collide_sphere_vs_height_field);
        dispatch.register_cast_shape(Sphere, HeightField, Self::cast_sphere_vs_height_field);
    }
}

/// Finds the closest hit of a ray.
struct CastRayVisitor<'a> {
    shape: &'a HeightFieldShape,
    ray: &'a RayCast,
    inv_direction: RayInvDirection,
    id: SubShapeIDCreator,
    hit: &'a mut RayCastResult,
    is_hit: bool,
    distances: DistanceStack,
}

impl HeightFieldVisitor for CastRayVisitor<'_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.hit.fraction <= 0.0
    }

    #[inline(always)]
    fn should_visit(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.hit.fraction
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let distances = ray_aabox4(self.ray.origin, &self.inv_direction, bounds);
        ChildrenToVisit::from_distances(distances, self.hit.fraction, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        let fraction = ray_triangle(self.ray.origin, self.ray.direction, v0, v1, v2);
        if fraction < self.hit.fraction {
            self.hit.fraction = fraction;
            self.hit.sub_shape_id2 = self.shape.encode_sub_shape_id(self.id, x, y, triangle);
            self.is_hit = true;
        }
    }
}

/// Finds all hits of a ray.
struct CastRayAllVisitor<'a, 'c> {
    shape: &'a HeightFieldShape,
    ray: &'a RayCast,
    inv_direction: RayInvDirection,
    back_face_mode: EBackFaceMode,
    id: SubShapeIDCreator,
    collector: &'a mut CastRayCollector<'c>,
    distances: DistanceStack,
}

impl HeightFieldVisitor for CastRayAllVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn should_visit(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.collector.get_early_out_fraction()
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let distances = ray_aabox4(self.ray.origin, &self.inv_direction, bounds);
        let max_distance = self.collector.get_early_out_fraction();
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        // Back facing check
        if self.back_face_mode == EBackFaceMode::IgnoreBackFaces
            && (v2 - v0).cross(v1 - v0).dot(self.ray.direction) < 0.0
        {
            return;
        }

        let fraction = ray_triangle(self.ray.origin, self.ray.direction, v0, v1, v2);
        if fraction < self.collector.get_early_out_fraction() {
            let body_id = TransformedShape::get_body_id(self.collector.get_context());
            let sub_shape_id2 = self.shape.encode_sub_shape_id(self.id, x, y, triangle);
            self.collector.add_hit(&RayCastResult { body_id, fraction, sub_shape_id2 });
        }
    }
}

struct SoftBodyVisitor {
    collider: CollideSoftBodyVerticesVsTriangles,
    distances: DistanceStack,
}

impl HeightFieldVisitor for SoftBodyVisitor {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        false
    }

    #[inline(always)]
    fn should_visit(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.collider.closest_distance_sq
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let scaled = aabox4_scale(self.collider.scale, bounds);
        let distances = only_valid(bounds, aabox4_distance_sq_to_point(self.collider.local_position, &scaled));
        let max_distance = self.collider.closest_distance_sq;
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, _x: u32, _y: u32, _triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        self.collider.process_triangle(v0, v1, v2);
    }
}

struct CollideConvexVisitor<'a, 'b, 'c> {
    collider: CollideConvexVsTriangles<'b, 'c>,
    shape: &'a HeightFieldShape,
    id: SubShapeIDCreator,
}

impl HeightFieldVisitor for CollideConvexVisitor<'_, '_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collider.collector.should_early_out()
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, _stack_top: usize) -> ChildrenToVisit {
        let scaled = aabox4_scale(self.collider.scale2, bounds);
        let hits = aabox4_vs_box(&self.collider.bounds_of1_in_space_of2, &scaled);
        ChildrenToVisit::from_hits(UVec4::and(hits, is_valid(bounds)))
    }

    #[inline(always)]
    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        let id = self.shape.encode_sub_shape_id(self.id, x, y, triangle);
        self.collider.collide(v0, v1, v2, self.shape.edge_flags(x, y, triangle), id);
    }
}

struct CollideSphereVisitor<'a, 'b, 'c> {
    collider: CollideSphereVsTriangles<'b, 'c>,
    shape: &'a HeightFieldShape,
    id: SubShapeIDCreator,
}

impl HeightFieldVisitor for CollideSphereVisitor<'_, '_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collider.collector.should_early_out()
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, _stack_top: usize) -> ChildrenToVisit {
        let scaled = aabox4_scale(self.collider.scale2, bounds);
        let collider = &self.collider;
        let hits = aabox4_vs_sphere(collider.sphere_center_in2, collider.radius_plus_max_separation_sq, &scaled);
        ChildrenToVisit::from_hits(UVec4::and(hits, is_valid(bounds)))
    }

    #[inline(always)]
    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        let id = self.shape.encode_sub_shape_id(self.id, x, y, triangle);
        self.collider.collide(v0, v1, v2, self.shape.edge_flags(x, y, triangle), id);
    }
}

struct CastConvexVisitor<'a, 'b, 'c> {
    caster: CastConvexVsTriangles<'b, 'c>,
    shape: &'a HeightFieldShape,
    id: SubShapeIDCreator,
    inv_direction: RayInvDirection,
    box_center: Vec3,
    box_extent: Vec3,
    distances: DistanceStack,
}

impl HeightFieldVisitor for CastConvexVisitor<'_, '_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.caster.collector.should_early_out()
    }

    #[inline(always)]
    fn should_visit(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.caster.collector.get_positive_early_out_fraction()
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        // Enlarge the boxes by the extent of the shape, so that a ray does the same as the shape
        let enlarged = aabox4_enlarge_with_extent(self.box_extent, &aabox4_scale(self.caster.scale, bounds));
        let distances = only_valid(bounds, ray_aabox4(self.box_center, &self.inv_direction, &enlarged));
        let max_distance = self.caster.collector.get_positive_early_out_fraction();
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        let id = self.shape.encode_sub_shape_id(self.id, x, y, triangle);
        self.caster.cast(v0, v1, v2, self.shape.edge_flags(x, y, triangle), id);
    }
}

struct CastSphereVisitor<'a, 'b, 'c> {
    caster: CastSphereVsTriangles<'b, 'c>,
    shape: &'a HeightFieldShape,
    id: SubShapeIDCreator,
    inv_direction: RayInvDirection,
    distances: DistanceStack,
}

impl HeightFieldVisitor for CastSphereVisitor<'_, '_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.caster.collector.should_early_out()
    }

    #[inline(always)]
    fn should_visit(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.caster.collector.get_positive_early_out_fraction()
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let enlarged =
            aabox4_enlarge_with_extent(Vec3::replicate(self.caster.radius), &aabox4_scale(self.caster.scale, bounds));
        let distances = only_valid(bounds, ray_aabox4(self.caster.start, &self.inv_direction, &enlarged));
        let max_distance = self.caster.collector.get_positive_early_out_fraction();
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        let id = self.shape.encode_sub_shape_id(self.id, x, y, triangle);
        self.caster.cast(v0, v1, v2, self.shape.edge_flags(x, y, triangle), id);
    }
}
