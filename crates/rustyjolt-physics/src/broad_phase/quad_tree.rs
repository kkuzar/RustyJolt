// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_core::sync::{AtomicBool, AtomicU32, AtomicU64};
use rustyjolt_core::{Batch, FixedSizeFreeList};
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::Vec3;
use std::sync::Arc;

/// Where a body is in the trees. Queries only read this and the nodes.
pub struct Tracking {
    /// The layers for which the body was added. A body can already have others.
    broad_phase_layer: AtomicU32,
    object_layer: AtomicU32,
    /// The node, and the child of the node in the 2 highest bits; `!0` when the body is not in a tree.
    body_location: AtomicU32,
}

/// For a body that is in no tree.
impl Default for Tracking {
    fn default() -> Self {
        todo!()
    }
}

impl Tracking {
    /// The layer of the tree with this body.
    pub fn broad_phase_layer(&self) -> BroadPhaseLayer {
        todo!()
    }

    /// The object layer for the filters of queries.
    pub fn object_layer(&self) -> ObjectLayer {
        todo!()
    }

    /// Changes the layers.
    pub fn set_layers(&self, broad_phase_layer: BroadPhaseLayer, object_layer: ObjectLayer) {
        todo!()
    }
}

/// A node with 4 children. A changed box is written so that a query at the same time sees at least the old or the new
/// one.
#[repr(C, align(64))]
pub struct QuadTreeNode {
    /// Minimum x, y, z, maximum x, y, z. Two children in one atomic.
    bounds: [[AtomicU64; 2]; 6],
    /// The ID of a body, or the index of a node with the highest bit set.
    children: [AtomicU32; 4],
    parent: AtomicU32,
    is_changed: AtomicU32,
}

#[cfg(not(loom))]
const _: () = assert!(size_of::<QuadTreeNode>() == 128);

/// The nodes for the trees of all layers.
pub type QuadTreeAllocator = FixedSizeFreeList<QuadTreeNode>;

/// The tree of one broad phase layer.
pub struct QuadTree {
    allocator: Arc<QuadTreeAllocator>,
    /// The current and the next root.
    roots: [AtomicU32; 2],
    root_index: AtomicU32,
    num_bodies: AtomicU32,
    is_dirty: AtomicBool,
    /// The nodes of the old tree.
    free_nodes: rustyjolt_core::sync::Mutex<Batch>,
}

/// The new root of [`QuadTree::update_prepare`].
pub struct QuadTreeUpdateState {
    root: u32,
}

/// The tree of [`QuadTree::add_bodies_prepare`].
pub struct QuadTreeAddState {
    leaf: u32,
    leaf_bounds: AABox,
}

/// `tracking` is by body index, and `ids` are of bodies in the layer of the tree.
impl QuadTree {
    /// Enough nodes for all trees. C++ calculates the number in `BroadPhaseQuadTree::Init`.
    pub fn new_allocator(max_bodies: u32) -> QuadTreeAllocator {
        todo!()
    }

    /// An empty tree.
    pub fn new(allocator: Arc<QuadTreeAllocator>) -> Self {
        todo!()
    }

    /// If there are bodies.
    pub fn has_bodies(&self) -> bool {
        todo!()
    }

    /// If something changed after the last update.
    pub fn is_dirty(&self) -> bool {
        todo!()
    }

    /// If the old tree of the last update was freed.
    pub fn can_be_updated(&self) -> bool {
        todo!()
    }

    /// The bounding box of all bodies.
    pub fn get_bounds(&self) -> AABox {
        todo!()
    }

    /// Frees the old tree. No query may run on it.
    pub fn discard_old_tree(&self) {
        todo!()
    }

    /// Builds a new tree. Without `full_rebuild` it keeps the nodes that did not change.
    pub fn update_prepare(
        &self,
        arrays: &BodyArrays,
        tracking: &[Tracking],
        full_rebuild: bool,
    ) -> Result<QuadTreeUpdateState, OutOfNodes> {
        todo!()
    }

    /// Uses the new tree.
    pub fn update_finalize(&self, arrays: &BodyArrays, tracking: &[Tracking], state: QuadTreeUpdateState) {
        todo!()
    }

    /// Frees the new tree, after a panic in the step. The next update must be a full rebuild. Not in C++.
    pub fn discard_update(&self, tracking: &[Tracking], state: QuadTreeUpdateState) {
        todo!()
    }

    /// Builds a tree of new bodies.
    pub fn add_bodies_prepare(
        &self,
        arrays: &BodyArrays,
        tracking: &[Tracking],
        ids: &mut [BodyID],
    ) -> Result<QuadTreeAddState, OutOfNodes> {
        todo!()
    }

    /// Adds that tree. After an error the caller must abort with the same bodies.
    pub fn add_bodies_finalize(
        &self,
        tracking: &[Tracking],
        num_bodies: u32,
        state: QuadTreeAddState,
    ) -> Result<(), OutOfNodes> {
        todo!()
    }

    /// Frees that tree.
    pub fn add_bodies_abort(&self, tracking: &[Tracking], state: QuadTreeAddState) {
        todo!()
    }

    /// Removes bodies.
    pub fn remove_bodies(&self, tracking: &[Tracking], ids: &[BodyID]) {
        todo!()
    }

    /// Makes the boxes of the nodes larger.
    pub fn notify_bodies_aabb_changed(&self, arrays: &BodyArrays, tracking: &[Tracking], ids: &[BodyID]) {
        todo!()
    }

    /// See [`BroadPhaseQuery::cast_ray`].
    pub fn cast_ray(
        &self,
        ray: &RayCast,
        collector: &mut RayCastBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        todo!()
    }

    /// See [`BroadPhaseQuery::collide_aabox`].
    pub fn collide_aabox(
        &self,
        box_: &AABox,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        todo!()
    }

    /// See [`BroadPhaseQuery::collide_sphere`].
    pub fn collide_sphere(
        &self,
        center: Vec3,
        radius: f32,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        todo!()
    }

    /// See [`BroadPhaseQuery::collide_point`].
    pub fn collide_point(
        &self,
        point: Vec3,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        todo!()
    }

    /// See [`BroadPhaseQuery::collide_oriented_box`].
    pub fn collide_oriented_box(
        &self,
        box_: &OrientedBox,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        todo!()
    }

    /// See [`BroadPhaseQuery::cast_aabox`].
    pub fn cast_aabox(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        todo!()
    }

    /// See [`BroadPhase::find_colliding_pairs`].
    pub fn find_colliding_pairs(
        &self,
        bodies: Bodies,
        active_ids: &[BodyID],
        speculative_contact_distance: f32,
        filter: &dyn ObjectLayerPairFilter,
        collector: &mut BodyPairCollector,
    ) {
        todo!()
    }
}
