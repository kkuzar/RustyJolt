// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[cfg(feature = "debug-renderer")]
mod draw;

use super::base::invalid;
use super::get_triangles_context::{GetTrianglesContext, Triangles};
use crate::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_core::UnorderedMap;
use rustyjolt_geometry::{
    AABox, AABox4, ChildrenToVisit, DistanceStack, IndexedTriangle, OrientedBox, Plane, RayInvDirection, TreeVisitor,
    TreeWalk, TriangleBlock, TriangleSplitter, TriangleTree, ValidationContext, aabox4_distance_sq_to_point,
    aabox4_enlarge_with_extent, aabox4_scale, aabox4_vs_box, aabox4_vs_oriented_box, aabox4_vs_sphere, ray_aabox4,
    ray_triangle,
};
use rustyjolt_math::{Float3, Mat44, Quat, UVec4, Vec3, Vec4};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};
use std::num::NonZeroU32;

/// The bits of the index of a triangle in its block. C++ calls it `NumTriangleBits`.
const NUM_TRIANGLE_BITS: u32 = 3;
const MAX_TRIANGLES_PER_LEAF: u32 = 1 << NUM_TRIANGLE_BITS;

// The flags of a triangle: the index of its material, then a bit for each active edge
const FLAGS_MATERIAL_BITS: u32 = 5;
const FLAGS_MATERIAL_MASK: u8 = (1 << FLAGS_MATERIAL_BITS) - 1;

/// Triangles, mostly for the static world. Create it with [`MeshShapeSettings`].
///
/// A body that moves can have this shape, but it does not collide with other meshes or height fields, and it needs its mass
/// and inertia from [`BodyCreationSettings`]: triangles have no volume. For this the mesh should be closed.
pub struct MeshShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ShapeBase,
    materials: Vec<Option<PhysicsMaterialRef>>,
    /// `None` only before the shape is restored.
    tree: Option<TriangleTree>,
    /// What was drawn: not part of a clone or of the saved data.
    #[cfg(feature = "debug-renderer")]
    draw_cache: super::draw::DrawCache<(bool, bool), rustyjolt_debug::GeometryRef>,
}

fn error<T>(text: impl Into<std::borrow::Cow<'static, str>>) -> std::result::Result<T, ShapeError> {
    Err(ShapeError(text.into()))
}

/// The triangles with the bits of their active edges in the material index. C++ calls it `sFindActiveEdges`.
fn find_active_edges(settings: &MeshShapeSettings) -> Vec<IndexedTriangle> {
    const ALL: u32 = 0b111 << FLAGS_MATERIAL_BITS;
    let mut triangles = settings.indexed_triangles.clone();
    let threshold = settings.active_edge_cos_threshold_angle;
    if threshold < 0.0 {
        triangles.iter_mut().for_each(|t| t.material_index |= ALL);
        return triangles;
    }

    // For each edge 1 + the number of triangles, and the first two of them, each as `triangle * 4 + edge`, which fits
    // because `from_settings` limits the triangles. Small entries: the map has 3 to 7 buckets per triangle. The number is
    // never 0, so that an empty bucket needs no extra word.
    let mut edges = UnorderedMap::<u64, (NonZeroU32, [u32; 2])>::default();
    edges.reserve(triangles.len() * 3);
    for (t, triangle) in triangles.iter_mut().enumerate() {
        for edge in 0..3 {
            let (a, b) = (u64::from(triangle.idx[edge]), u64::from(triangle.idx[(edge + 1) % 3]));
            let (count, users) = edges.try_emplace(a.min(b) << 32 | a.max(b), (NonZeroU32::MIN, [0; 2])).0;
            if let Some(user) = users.get_mut(count.get() as usize - 1) {
                *user = (t * 4 + edge) as u32;
                *count = count.saturating_add(1);
            } else {
                // 3 or more triangles share the edge, so it is active
                triangle.material_index |= 1 << (edge as u32 + FLAGS_MATERIAL_BITS);
                *count = NonZeroU32::MIN.saturating_add(3);
            }
        }
    }

    for (_, (count, users)) in edges.iter() {
        // The vertices of the edge and the normal
        let split = |user: u32| (user as usize / 4, user as usize % 4);
        let side = |user: u32| {
            let (t, edge) = split(user);
            let v =
                [0, 1, 2].map(|i| Vec3::from(settings.triangle_vertices[triangles[t].idx[(edge + i) % 3] as usize]));
            (v[0], v[1], Plane::from_points_ccw(v[0], v[1], v[2]).get_normal())
        };
        let num_active = match count.get() - 1 {
            1 => 1,
            2 => {
                let ((e1, e2, normal1), (_, _, normal2)) = (side(users[0]), side(users[1]));
                if active_edges::is_edge_active(normal1, normal2, e2 - e1, threshold) { 2 } else { 0 }
            }
            _ => 2,
        };
        for &user in &users[..num_active] {
            let (t, edge) = split(user);
            triangles[t].material_index |= 1 << (edge as u32 + FLAGS_MATERIAL_BITS);
        }
    }
    triangles
}

impl MeshShape {
    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self {
            base: ShapeBase::default(),
            materials: Vec::new(),
            tree: None,
            #[cfg(feature = "debug-renderer")]
            draw_cache: Default::default(),
        }
    }

    /// The mesh of the settings.
    ///
    /// In C++ a wrong vertex index is undefined behaviour, and so are vertices that are not finite or so far away that a
    /// normal is not finite. Here these are errors.
    pub fn from_settings(settings: &MeshShapeSettings) -> std::result::Result<Self, ShapeError> {
        let (vertices, triangles) = (&settings.triangle_vertices, &settings.indexed_triangles);
        if triangles.is_empty() {
            return error("Need triangles to create a mesh shape!");
        }

        // `find_active_edges` puts the index of a triangle and of its edge in a `u32`
        if triangles.len() > u32::MAX as usize / 4 {
            return error("Too many triangles"); // C++ has no test
        }

        let context = ValidationContext::new(triangles, vertices);
        for (t, triangle) in triangles.iter().enumerate().rev() {
            if let Some(i) = triangle.idx.into_iter().find(|&i| i as usize >= vertices.len()) {
                return error(format!("Vertex index {i} is beyond vertex list (size: {})", vertices.len()));
            }
            let [v0, v1, v2] = triangle.idx.map(|i| Vec3::from(vertices[i as usize]));
            if triangle.is_degenerate(vertices)
                || context.is_degenerate(triangle)
                || !(v1 - v0).cross(v2 - v0).length_sq().is_finite()
            {
                return error(format!("Triangle {t} is degenerate!"));
            }
        }

        let num_materials = settings.materials.len();
        if num_materials > 1 << FLAGS_MATERIAL_BITS {
            return error(format!("Supporting max {} materials per mesh", 1 << FLAGS_MATERIAL_BITS));
        }
        if num_materials > 0 {
            if let Some(t) = triangles.iter().find(|t| t.material_index as usize >= num_materials) {
                return error(format!(
                    "Triangle material {} is beyond material list (size: {num_materials})",
                    t.material_index
                ));
            }
        } else if triangles.iter().any(|t| t.material_index != 0) {
            return error("No materials present, all triangles should have material index 0");
        }

        if !(1..=MAX_TRIANGLES_PER_LEAF).contains(&settings.max_triangles_per_leaf) {
            return error("Invalid max triangles per leaf");
        }
        if settings.active_edge_cos_threshold_angle.is_nan() {
            return error("Invalid active edge threshold"); // C++ has no test
        }

        // A block ID has at most 28 bits, so there are always enough bits for the sub shape ID, which C++ tests
        let tree = TriangleTree::new(
            vertices,
            &find_active_edges(settings),
            match settings.build_quality {
                EBuildQuality::FavorRuntimePerformance => TriangleSplitter::Binning,
                EBuildQuality::FavorBuildSpeed => TriangleSplitter::Mean,
            },
            settings.max_triangles_per_leaf as usize,
            settings.per_triangle_user_data,
        );
        Ok(Self {
            base: ShapeBase::new(settings.base.user_data),
            materials: settings.materials.clone(),
            tree: Some(tree.map_err(|e| ShapeError(e.to_string().into()))?),
            #[cfg(feature = "debug-renderer")]
            draw_cache: Default::default(),
        })
    }

    /// The materials.
    pub fn get_material_list(&self) -> &[Option<PhysicsMaterialRef>] {
        &self.materials
    }

    /// The index of the material of a triangle in [`Self::get_material_list`]. It is also 0 when there are no materials.
    pub fn get_material_index(&self, id: SubShapeID) -> usize {
        let flags = self.decode_sub_shape_id(id).and_then(|(block, triangle)| block.get_flags(triangle));
        (flags.unwrap_or(0) & FLAGS_MATERIAL_MASK).into()
    }

    /// The user data of a triangle, 0 without [`MeshShapeSettings::per_triangle_user_data`].
    pub fn get_triangle_user_data(&self, id: SubShapeID) -> u32 {
        self.decode_sub_shape_id(id).map_or(0, |(block, triangle)| block.get_user_data(triangle))
    }

    fn get_material_of_flags(&self, flags: u8) -> &PhysicsMaterialRef {
        let material = self.materials.get(usize::from(flags & FLAGS_MATERIAL_MASK));
        material.and_then(Option::as_ref).unwrap_or_else(|| default_physics_material())
    }

    /// The block and the index in it. A wrong ID is undefined behaviour in C++. Here it gives `None`, another triangle, or
    /// one that only fills a group of 4 and whose normal is NaN.
    fn decode_sub_shape_id(&self, id: SubShapeID) -> Option<(TriangleBlock<'_>, usize)> {
        let tree = self.tree.as_ref()?;
        let (block_id, id) = id.pop_id(tree.get_triangle_block_id_bits());
        let (triangle, remainder) = id.pop_id(NUM_TRIANGLE_BITS);
        debug_assert!(remainder.is_empty(), "Invalid subshape ID");
        Some((tree.get_triangle_block(block_id)?, triangle as usize))
    }

    /// The vertices of a triangle.
    fn get_triangle(&self, id: SubShapeID) -> Option<[Vec3; 3]> {
        let (block, triangle) = self.decode_sub_shape_id(id)?;
        block.get_triangle(triangle)
    }

    #[inline(always)]
    fn walk_tree(&self, visitor: &mut impl TreeVisitor) {
        if let Some(tree) = &self.tree {
            tree.walk(visitor);
        }
    }

    /// As [`Self::walk_tree`], for a visitor of single triangles.
    #[inline(always)]
    fn walk_tree_per_triangle(&self, id2: SubShapeIDCreator, visitor: &mut impl TriangleVisitor) {
        if let Some(tree) = &self.tree {
            tree.walk(&mut PerTriangle { visitor, id2, block_id_bits: tree.get_triangle_block_id_bits() });
        }
    }

    fn collide_convex_vs_mesh(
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
        let Shape::Mesh(shape2) = shape2 else { return };
        let mut buffers = Default::default();
        let mut visitor = CollideConvexVsTriangles::new(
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
        shape2.walk_tree_per_triangle(id2, &mut visitor);
    }

    fn collide_sphere_vs_mesh(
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
        let (Shape::Sphere(shape1), Shape::Mesh(shape2)) = (shape1, shape2) else { return };
        let mut visitor = CollideSphereVsTriangles::new(
            shape1,
            scale1,
            scale2,
            *center_of_mass_transform1,
            *center_of_mass_transform2,
            id1.get_id(),
            settings,
            collector,
        );
        shape2.walk_tree_per_triangle(id2, &mut visitor);
    }

    fn cast_convex_vs_mesh(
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
        let Shape::Mesh(shape) = shape else { return };
        let mut buffer = SupportBuffer::default();
        let transform2 = *center_of_mass_transform2;
        let caster = CastConvexVsTriangles::new(shape_cast, settings, scale, transform2, id1, collector, &mut buffer);
        let bounds = &shape_cast.shape_world_bounds;
        let mut visitor = CastConvexVisitor {
            caster,
            inv_direction: RayInvDirection::new(shape_cast.direction),
            box_center: bounds.get_center(),
            box_extent: bounds.get_extent() + Vec3::replicate(settings.extra_convex_radius),
            distances: DistanceStack::default(),
        };
        shape.walk_tree_per_triangle(id2, &mut visitor);
    }

    fn cast_sphere_vs_mesh(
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
        let (Shape::Sphere(sphere), Shape::Mesh(shape)) = (shape_cast.shape, shape) else { return };
        let transform2 = *center_of_mass_transform2;
        let mut visitor = CastSphereVisitor {
            caster: CastSphereVsTriangles::new(sphere, shape_cast, settings, scale, transform2, id1, collector),
            inv_direction: RayInvDirection::new(shape_cast.direction),
            distances: DistanceStack::default(),
        };
        shape.walk_tree_per_triangle(id2, &mut visitor);
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        use EShapeSubType::{Mesh, Sphere};
        for s in EShapeSubType::CONVEX {
            dispatch.register_collide_shape(s, Mesh, Self::collide_convex_vs_mesh);
            dispatch.register_cast_shape(s, Mesh, Self::cast_convex_vs_mesh);

            dispatch.register_cast_shape(Mesh, s, CollisionDispatch::reversed_cast_shape);
            dispatch.register_collide_shape(Mesh, s, CollisionDispatch::reversed_collide_shape);
        }

        // Specialized collision functions
        dispatch.register_collide_shape(Sphere, Mesh, Self::collide_sphere_vs_mesh);
        dispatch.register_cast_shape(Sphere, Mesh, Self::cast_sphere_vs_mesh);
    }
}

/// A [`TreeVisitor`] that gets the triangles one by one.
trait TriangleVisitor {
    fn should_abort(&self) -> bool;

    #[inline(always)]
    fn should_visit_node(&self, _stack_top: usize) -> bool {
        true
    }

    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit;

    fn visit_triangle(&mut self, vertices: &[Vec3; 3], active_edges: u8, sub_shape_id2: SubShapeID);
}

/// Calls a [`TriangleVisitor`]. C++ calls it `ChainedVisitor`.
struct PerTriangle<'a, V> {
    visitor: &'a mut V,
    id2: SubShapeIDCreator,
    block_id_bits: u32,
}

impl<V: TriangleVisitor> TreeVisitor for PerTriangle<'_, V> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.visitor.should_abort()
    }

    #[inline(always)]
    fn should_visit_node(&self, stack_top: usize) -> bool {
        self.visitor.should_visit_node(stack_top)
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        self.visitor.visit_nodes(bounds, stack_top)
    }

    #[inline(always)]
    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, block_id: u32) {
        let id2 = self.id2.push_id(block_id, self.block_id_bits);
        block.for_each(num_triangles, |i, vertices, flags| {
            let id2 = id2.push_id(i as u32, NUM_TRIANGLE_BITS).get_id();
            self.visitor.visit_triangle(vertices, flags >> FLAGS_MATERIAL_BITS, id2);
            !self.visitor.should_abort()
        });
    }
}

impl TriangleVisitor for CollideConvexVsTriangles<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, _stack_top: usize) -> ChildrenToVisit {
        let bounds = aabox4_scale(self.scale2, bounds);
        ChildrenToVisit::from_hits(aabox4_vs_box(&self.bounds_of1_in_space_of2, &bounds))
    }

    #[inline(always)]
    fn visit_triangle(&mut self, &[v0, v1, v2]: &[Vec3; 3], active_edges: u8, sub_shape_id2: SubShapeID) {
        self.collide(v0, v1, v2, active_edges, sub_shape_id2);
    }
}

impl TriangleVisitor for CollideSphereVsTriangles<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, _stack_top: usize) -> ChildrenToVisit {
        let bounds = aabox4_scale(self.scale2, bounds);
        let hits = aabox4_vs_sphere(self.sphere_center_in2, self.radius_plus_max_separation_sq, &bounds);
        ChildrenToVisit::from_hits(hits)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, &[v0, v1, v2]: &[Vec3; 3], active_edges: u8, sub_shape_id2: SubShapeID) {
        self.collide(v0, v1, v2, active_edges, sub_shape_id2);
    }
}

struct CastConvexVisitor<'a, 'c> {
    caster: CastConvexVsTriangles<'a, 'c>,
    inv_direction: RayInvDirection,
    box_center: Vec3,
    box_extent: Vec3,
    distances: DistanceStack,
}

impl TriangleVisitor for CastConvexVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.caster.collector.should_early_out()
    }

    #[inline(always)]
    fn should_visit_node(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.caster.collector.get_positive_early_out_fraction()
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        // Enlarge the boxes by the extent of the shape, so that a ray does the same as the shape
        let bounds = aabox4_enlarge_with_extent(self.box_extent, &aabox4_scale(self.caster.scale, bounds));
        let distances = ray_aabox4(self.box_center, &self.inv_direction, &bounds);
        let max_distance = self.caster.collector.get_positive_early_out_fraction();
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, &[v0, v1, v2]: &[Vec3; 3], active_edges: u8, sub_shape_id2: SubShapeID) {
        self.caster.cast(v0, v1, v2, active_edges, sub_shape_id2);
    }
}

struct CastSphereVisitor<'a, 'c> {
    caster: CastSphereVsTriangles<'a, 'c>,
    inv_direction: RayInvDirection,
    distances: DistanceStack,
}

impl TriangleVisitor for CastSphereVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.caster.collector.should_early_out()
    }

    #[inline(always)]
    fn should_visit_node(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.caster.collector.get_positive_early_out_fraction()
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let bounds = aabox4_scale(self.caster.scale, bounds);
        let bounds = aabox4_enlarge_with_extent(Vec3::replicate(self.caster.radius), &bounds);
        let distances = ray_aabox4(self.caster.start, &self.inv_direction, &bounds);
        let max_distance = self.caster.collector.get_positive_early_out_fraction();
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, &[v0, v1, v2]: &[Vec3; 3], active_edges: u8, sub_shape_id2: SubShapeID) {
        self.caster.cast(v0, v1, v2, active_edges, sub_shape_id2);
    }
}

/// Finds the closest hit of a ray.
struct CastRayVisitor<'a> {
    hit: &'a mut RayCastResult,
    ray: &'a RayCast,
    inv_direction: RayInvDirection,
    id: SubShapeIDCreator,
    block_id_bits: u32,
    is_hit: bool,
    distances: DistanceStack,
}

impl TreeVisitor for CastRayVisitor<'_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.hit.fraction <= 0.0
    }

    #[inline(always)]
    fn should_visit_node(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.hit.fraction
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let distances = ray_aabox4(self.ray.origin, &self.inv_direction, bounds);
        ChildrenToVisit::from_distances(distances, self.hit.fraction, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, block_id: u32) {
        let (fraction, triangle) =
            block.test_ray(self.ray.origin, self.ray.direction, num_triangles, self.hit.fraction);
        if fraction < self.hit.fraction {
            self.hit.fraction = fraction;
            let id = self.id.push_id(block_id, self.block_id_bits).push_id(triangle, NUM_TRIANGLE_BITS);
            self.hit.sub_shape_id2 = id.get_id();
            self.is_hit = true;
        }
    }
}

/// Finds all hits of a ray.
struct CastRayAllVisitor<'a, 'c> {
    collector: &'a mut CastRayCollector<'c>,
    ray: &'a RayCast,
    inv_direction: RayInvDirection,
    back_face_mode: EBackFaceMode,
    distances: DistanceStack,
}

impl TriangleVisitor for CastRayAllVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.collector.should_early_out()
    }

    #[inline(always)]
    fn should_visit_node(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.collector.get_early_out_fraction()
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let distances = ray_aabox4(self.ray.origin, &self.inv_direction, bounds);
        let max_distance = self.collector.get_early_out_fraction();
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, &[v0, v1, v2]: &[Vec3; 3], _active_edges: u8, sub_shape_id2: SubShapeID) {
        // Back facing check
        if self.back_face_mode == EBackFaceMode::IgnoreBackFaces
            && (v2 - v0).cross(v1 - v0).dot(self.ray.direction) < 0.0
        {
            return;
        }

        let fraction = ray_triangle(self.ray.origin, self.ray.direction, v0, v1, v2);
        if fraction < self.collector.get_early_out_fraction() {
            let body_id = TransformedShape::get_body_id(self.collector.get_context());
            self.collector.add_hit(&RayCastResult { body_id, fraction, sub_shape_id2 });
        }
    }
}

struct SoftBodyVisitor {
    collider: CollideSoftBodyVerticesVsTriangles,
    distances: DistanceStack,
}

impl TriangleVisitor for SoftBodyVisitor {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        false
    }

    #[inline(always)]
    fn should_visit_node(&self, stack_top: usize) -> bool {
        self.distances.get(stack_top) < self.collider.closest_distance_sq
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let bounds = aabox4_scale(self.collider.scale, bounds);
        let distances = aabox4_distance_sq_to_point(self.collider.local_position, &bounds);
        let max_distance = self.collider.closest_distance_sq;
        ChildrenToVisit::from_distances(distances, max_distance, &mut self.distances, stack_top)
    }

    #[inline(always)]
    fn visit_triangle(&mut self, &[v0, v1, v2]: &[Vec3; 3], _active_edges: u8, _sub_shape_id2: SubShapeID) {
        self.collider.process_triangle(v0, v1, v2);
    }
}

/// Counts the triangles.
struct CountVisitor(u32);

impl TreeVisitor for CountVisitor {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        false
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, _stack_top: usize) -> ChildrenToVisit {
        let [x, y, z] = [0, 1, 2].map(|i| Vec4::less(bounds.min[i], bounds.max[i]));
        ChildrenToVisit::from_hits(UVec4::or(UVec4::or(x, y), z))
    }

    #[inline(always)]
    fn visit_triangles(&mut self, _: TriangleBlock<'_>, num_triangles: usize, _: u32) {
        self.0 += num_triangles as u32;
    }
}

/// The triangles in a box that were not returned yet. C++ calls it `MSGetTrianglesContext`.
pub(super) struct MeshTriangles<'a> {
    shape: &'a MeshShape,
    walk: Option<TreeWalk>,
    local_box: OrientedBox,
    scale: Vec3,
    local_to_world: Mat44,
    is_inside_out: bool,
}

/// Writes triangles until the next block does not fit.
struct GetTrianglesVisitor<'a, 'b> {
    context: &'a MeshTriangles<'b>,
    max_triangles: usize,
    num_triangles: usize,
    vertices: &'a mut [Float3],
    materials: Option<&'a mut [PhysicsMaterialRef]>,
    is_full: bool,
}

impl TreeVisitor for GetTrianglesVisitor<'_, '_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.is_full
    }

    #[inline(always)]
    fn visit_nodes(&mut self, bounds: &AABox4, _stack_top: usize) -> ChildrenToVisit {
        let bounds = aabox4_scale(self.context.scale, bounds);
        ChildrenToVisit::from_hits(aabox4_vs_oriented_box(&self.context.local_box, &bounds, 1.0e-6))
    }

    #[inline(always)]
    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, _block_id: u32) {
        // The next call starts with this block
        if self.num_triangles + num_triangles > self.max_triangles {
            self.is_full = true;
            return;
        }

        block.for_each(num_triangles, |i, &[v0, v1, v2], flags| {
            let i = self.num_triangles + i;
            let triangle = if self.context.is_inside_out { [v0, v2, v1] } else { [v0, v1, v2] };
            self.vertices[3 * i..][..3]
                .copy_from_slice(&triangle.map(|v| (self.context.local_to_world * v).store_float3()));
            if let Some(materials) = &mut self.materials {
                materials[i] = self.context.shape.get_material_of_flags(flags).clone();
            }
            true
        });
        self.num_triangles += num_triangles;
    }
}

impl MeshTriangles<'_> {
    /// See [`GetTrianglesContext::get_triangles_next`].
    pub(super) fn get_triangles_next(
        &mut self,
        max_triangles: usize,
        vertices: &mut [Float3],
        materials: Option<&mut [PhysicsMaterialRef]>,
    ) -> usize {
        let (Some(tree), Some(mut walk)) = (&self.shape.tree, self.walk.take()) else { return 0 };
        let mut visitor =
            GetTrianglesVisitor { context: self, max_triangles, num_triangles: 0, vertices, materials, is_full: false };
        tree.continue_walk(&mut walk, &mut visitor);
        let num_triangles = visitor.num_triangles;
        self.walk = Some(walk);
        num_triangles
    }
}

impl CustomShape for MeshShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Mesh
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Mesh
    }

    fn base(&self) -> &ShapeBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base
    }

    fn must_be_static(&self) -> bool {
        true
    }

    fn get_local_bounds(&self) -> AABox {
        self.tree.as_ref().map_or(AABox::new(Vec3::zero(), Vec3::zero()), TriangleTree::get_bounds)
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        self.tree.as_ref().map_or(0, TriangleTree::get_triangle_block_id_bits) + NUM_TRIANGLE_BITS
    }

    fn get_inner_radius(&self) -> f32 {
        0.0
    }

    fn get_volume(&self) -> f32 {
        0.0
    }

    /// Triangles have no volume, so this is not valid. See [`MeshShape`].
    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_stats(&self) -> Stats {
        let mut visitor = CountVisitor(0);
        self.walk_tree(&mut visitor);
        let size_bytes = size_of::<Self>()
            + size_of_val(&self.materials[..])
            + self.tree.as_ref().map_or(0, |tree| tree.as_bytes().len());
        Stats { size_bytes, num_triangles: visitor.0 }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        let flags = if self.materials.is_empty() { 0 } else { self.get_material_index(id) as u8 };
        self.get_material_of_flags(flags).clone()
    }

    fn get_surface_normal(&self, id: SubShapeID, _local_surface_position: Vec3) -> Vec3 {
        self.get_triangle(id).map_or(Vec3::zero(), |[v1, v2, v3]| (v3 - v2).cross(v1 - v2).normalized())
    }

    fn get_supporting_face(
        &self,
        id: SubShapeID,
        _direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        let Some([v1, v2, v3]) = self.get_triangle(id) else { return };
        let transform = center_of_mass_transform.pre_scaled(scale);
        // Flip triangle if scaled inside out
        for v in if is_inside_out(scale) { [v1, v3, v2] } else { [v1, v2, v3] } {
            vertices.push(transform * v);
        }
    }

    fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
        debug_assert!(false, "Not supported");
        SubmergedVolume::default()
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let Some(tree) = &self.tree else { return false };
        let mut visitor = CastRayVisitor {
            hit,
            ray,
            inv_direction: RayInvDirection::new(ray.direction),
            id,
            block_id_bits: tree.get_triangle_block_id_bits(),
            is_hit: false,
            distances: DistanceStack::default(),
        };
        tree.walk(&mut visitor);
        visitor.is_hit
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        if !filter.should_collide(this, id.get_id()) {
            return;
        }
        let mut visitor = CastRayAllVisitor {
            collector,
            ray,
            inv_direction: RayInvDirection::new(ray.direction),
            back_face_mode: settings.back_face_mode_triangles,
            distances: DistanceStack::default(),
        };
        self.walk_tree_per_triangle(id, &mut visitor);
    }

    /// The mesh must be closed, or consist of closed parts that do not touch each other. Their front can be inside.
    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        collide_point_using_ray_cast(this, point, id, collector, filter);
    }

    fn collide_soft_body_vertices(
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
            self.walk_tree_per_triangle(SubShapeIDCreator::default(), &mut visitor);
            visitor.collider.finish_vertex(v, colliding_shape_index);
        }
    }

    fn get_triangles_start<'a>(
        &'a self,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        let world_to_local = Mat44::inverse_rotation_translation(rotation, position_com);
        GetTrianglesContext(Triangles::Mesh(Box::new(MeshTriangles {
            shape: self,
            walk: self.tree.as_ref().map(TriangleTree::start_walk),
            local_box: OrientedBox::from_box(world_to_local, bounds),
            scale,
            local_to_world: Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale),
            is_inside_out: is_inside_out(scale),
        })))
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Mesh, stream)?;
        let bytes = self.tree.as_ref().map_or(&[][..], TriangleTree::as_bytes);
        (bytes.len() as u32).save_binary_state(stream)?;
        stream.write_all(bytes)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        let mut bytes = Vec::<u8>::new();
        bytes.restore_binary_state(stream)?;
        self.tree = Some(TriangleTree::restore(bytes).map_err(invalid)?);
        Ok(())
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.materials.clone()
    }

    /// A triangle whose material is missing gets the default material.
    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        self.materials = materials.to_vec();
        Ok(())
    }
}
