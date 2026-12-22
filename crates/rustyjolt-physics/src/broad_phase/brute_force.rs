// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_core::sync::{Mutex, MutexGuard, RwLock};
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::Vec3;
use std::sync::Arc;

/// Tests all bodies in each query: a reference for tests.
pub struct BroadPhaseBruteForce {
    arrays: Arc<BodyArrays>,
    /// Sorted.
    ids: RwLock<Vec<BodyID>>,
    update_lock: Mutex<()>,
}

impl BroadPhaseBruteForce {
    /// For the bodies of `manager`. C++ calls it `Init`.
    pub fn new(manager: &BodyManager) -> Self {
        todo!()
    }
}

impl BroadPhaseQuery for BroadPhaseBruteForce {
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

impl BroadPhase for BroadPhaseBruteForce {
    fn lock_modifications(&self) -> MutexGuard<'_, ()> {
        todo!()
    }

    fn add_bodies_finalize(&self, ids: &mut [BodyID], state: AddState) -> Result<(), OutOfNodes> {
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
