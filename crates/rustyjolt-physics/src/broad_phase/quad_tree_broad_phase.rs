// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_core::sync::{AtomicU32, Mutex, MutexGuard, RwLock};
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::Vec3;
use std::sync::Arc;

/// The broad phase of the simulation: a [`QuadTree`] for each broad phase layer.
pub struct BroadPhaseQuadTree {
    arrays: Arc<BodyArrays>,
    tracking: Box<[Tracking]>,
    layers: Box<[QuadTree]>,
    /// The layers that a step updates in turn.
    next_layer_to_update: AtomicU32,
    update_lock: Mutex<()>,
    /// A query has the current one for reading, and `frame_sync` waits for the other one before it frees the old trees.
    query_locks: [RwLock<()>; 2],
    query_lock_index: AtomicU32,
}

impl BroadPhaseQuadTree {
    /// For the bodies of `manager`. C++ calls it `Init`.
    pub fn new(manager: &BodyManager) -> Self {
        todo!()
    }
}

impl BroadPhaseQuery for BroadPhaseQuadTree {
    fn cast_ray(
        &self,
        ray: &RayCast,
        collector: &mut RayCastBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }

    fn collide_aabox(
        &self,
        box_: &AABox,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }

    fn collide_sphere(
        &self,
        center: Vec3,
        radius: f32,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }

    fn collide_point(
        &self,
        point: Vec3,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }

    fn collide_oriented_box(
        &self,
        box_: &OrientedBox,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }

    fn cast_aabox(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }

    fn get_bounds(&self) -> AABox {
        todo!()
    }
}

impl BroadPhase for BroadPhaseQuadTree {
    fn optimize(&self) -> Result<(), OutOfNodes> {
        todo!()
    }

    fn frame_sync(&self) {
        todo!()
    }

    fn lock_modifications(&self) -> MutexGuard<'_, ()> {
        todo!()
    }

    fn update_prepare(&self) -> Result<UpdateState, OutOfNodes> {
        todo!()
    }

    fn update_finalize(&self, state: UpdateState) {
        todo!()
    }

    fn add_bodies_prepare(&self, ids: &mut [BodyID]) -> Result<AddState, OutOfNodes> {
        todo!()
    }

    fn add_bodies_finalize(&self, ids: &mut [BodyID], state: AddState) -> Result<(), OutOfNodes> {
        todo!()
    }

    fn add_bodies_abort(&self, ids: &mut [BodyID], state: AddState) {
        todo!()
    }

    fn remove_bodies(&self, ids: &mut [BodyID]) {
        todo!()
    }

    fn notify_bodies_aabb_changed(&self, ids: &mut [BodyID], take_lock: bool) {
        todo!()
    }

    fn notify_bodies_layer_changed(&self, ids: &mut [BodyID]) -> Result<(), OutOfNodes> {
        todo!()
    }

    fn find_colliding_pairs(
        &self,
        bodies: Bodies,
        active_ids: &mut [BodyID],
        speculative_contact_distance: f32,
        object_vs_broad_phase_layer_filter: &dyn ObjectVsBroadPhaseLayerFilter,
        object_layer_pair_filter: &dyn ObjectLayerPairFilter,
        collector: &mut BodyPairCollector,
    ) {
        todo!()
    }

    fn cast_aabox_no_lock(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }
}
