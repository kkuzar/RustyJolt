// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::quick_sort;
use rustyjolt_core::sync::{Mutex, MutexGuard, RwLock, RwLockReadGuard, RwLockWriteGuard};
use rustyjolt_geometry::{AABox, OrientedBox, RayInvDirection, ray_aabox};
use rustyjolt_math::{Vec3, square};
use std::sync::{Arc, PoisonError};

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
        Self { arrays: manager.arrays().clone(), ids: RwLock::default(), update_lock: Mutex::default() }
    }

    fn read(&self) -> RwLockReadGuard<'_, Vec<BodyID>> {
        self.ids.read().unwrap_or_else(PoisonError::into_inner)
    }

    fn write(&self) -> RwLockWriteGuard<'_, Vec<BodyID>> {
        self.ids.write().unwrap_or_else(PoisonError::into_inner)
    }

    /// Calls `test` for each body in the layers of the filter, until it returns true. The filter and the collector can add
    /// and remove bodies, so it goes through a copy without the lock.
    fn find(&self, filter: &dyn ObjectLayerFilter, mut test: impl FnMut(BodyID, &AABox) -> bool) {
        let ids = self.read().clone();
        for id in ids {
            let index = id.get_index();
            if self.arrays.get_flag(index, body_flags::IS_IN_BROAD_PHASE)
                && filter.should_collide(self.arrays.get_object_layer(index))
                && test(id, &self.arrays.get_bounds(index))
            {
                break;
            }
        }
    }

    fn collide(
        &self,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        overlaps: impl Fn(&AABox) -> bool,
    ) {
        self.find(filter, |id, bounds| {
            overlaps(bounds) && {
                collector.add_hit(&id);
                collector.should_early_out()
            }
        });
    }
}

impl BroadPhaseQuery for BroadPhaseBruteForce {
    fn cast_ray(
        &self,
        ray: &RayCast,
        collector: &mut RayCastBodyCollector,
        _broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        let inv_direction = RayInvDirection::new(ray.direction);
        let mut early_out_fraction = collector.get_early_out_fraction();
        self.find(object_layer_filter, |body_id, bounds| {
            let fraction = ray_aabox(ray.origin, &inv_direction, bounds);
            if fraction < early_out_fraction {
                collector.add_hit(&BroadPhaseCastResult { body_id, fraction });
                early_out_fraction = collector.get_early_out_fraction();
                return collector.should_early_out();
            }
            false
        });
    }

    fn collide_aabox(
        &self,
        box_: &AABox,
        collector: &mut CollideShapeBodyCollector,
        _broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        self.collide(collector, object_layer_filter, |bounds| bounds.overlaps(box_));
    }

    fn collide_sphere(
        &self,
        center: Vec3,
        radius: f32,
        collector: &mut CollideShapeBodyCollector,
        _broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        let radius_sq = square(radius);
        self.collide(collector, object_layer_filter, |bounds| bounds.get_sq_distance_to(center) <= radius_sq);
    }

    fn collide_point(
        &self,
        point: Vec3,
        collector: &mut CollideShapeBodyCollector,
        _broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        self.collide(collector, object_layer_filter, |bounds| bounds.contains(point));
    }

    fn collide_oriented_box(
        &self,
        box_: &OrientedBox,
        collector: &mut CollideShapeBodyCollector,
        _broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        self.collide(collector, object_layer_filter, |bounds| box_.overlaps_box(bounds, 1.0e-6));
    }

    fn cast_aabox(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        self.cast_aabox_no_lock(box_, collector, broad_phase_layer_filter, object_layer_filter);
    }

    fn get_bounds(&self) -> AABox {
        let mut bounds = AABox::default();
        self.read().iter().for_each(|id| bounds.encapsulate_box(&self.arrays.get_bounds(id.get_index())));
        bounds
    }
}

impl BroadPhase for BroadPhaseBruteForce {
    fn lock_modifications(&self) -> MutexGuard<'_, ()> {
        self.update_lock.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn add_bodies_finalize(&self, ids: &mut [BodyID], _state: AddState) -> Result<(), OutOfNodes> {
        let mut all = self.write();
        for id in &*ids {
            let was_in = self.arrays.set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, true);
            debug_assert!(!was_in, "{id:?} is already in the broad phase");
        }
        all.extend_from_slice(ids);
        quick_sort(&mut all, |a, b| a < b);
        Ok(())
    }

    fn remove_bodies(&self, ids: &mut [BodyID]) {
        let mut all = self.write();
        for id in ids {
            let was_in = self.arrays.set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, false);
            debug_assert!(was_in, "{id:?} is not in the broad phase");
            if let Ok(i) = all.binary_search(id) {
                all.remove(i);
            }
        }
    }

    fn notify_bodies_aabb_changed(&self, _ids: &mut [BodyID], _take_lock: bool) {
        // The queries read the bounds of the bodies
    }

    fn notify_bodies_layer_changed(&self, _ids: &mut [BodyID]) -> Result<(), OutOfNodes> {
        Ok(())
    }

    fn find_colliding_pairs(
        &self,
        bodies: Bodies,
        active_ids: &mut [BodyID],
        speculative_contact_distance: f32,
        _object_vs_broad_phase_layer_filter: &dyn ObjectVsBroadPhaseLayerFilter,
        object_layer_pair_filter: &dyn ObjectLayerPairFilter,
        collector: &mut BodyPairCollector,
    ) {
        let all = self.read();
        for &body_a in &*active_ids {
            let body1 = bodies.get(body_a.get_index());
            let mut bounds = body1.get_world_space_bounds();
            bounds.expand_by(Vec3::replicate(speculative_contact_distance));
            for &body_b in &*all {
                let body2 = bodies.get(body_b.get_index());
                if body1.find_colliding_pairs_can_collide(body2)
                    && object_layer_pair_filter.should_collide(body1.get_object_layer(), body2.get_object_layer())
                    && bounds.overlaps(&body2.get_world_space_bounds())
                {
                    collector.add_hit(&BodyPair { body_a, body_b });
                }
            }
        }
    }

    fn cast_aabox_no_lock(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        _broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        let (origin, extent) = (box_.box_.get_center(), box_.box_.get_extent());
        let inv_direction = RayInvDirection::new(box_.direction);
        let mut early_out_fraction = collector.get_positive_early_out_fraction();
        self.find(object_layer_filter, |body_id, bounds| {
            let bounds = AABox::new(bounds.min - extent, bounds.max + extent);
            let fraction = ray_aabox(origin, &inv_direction, &bounds);
            if fraction < early_out_fraction {
                collector.add_hit(&BroadPhaseCastResult { body_id, fraction });
                early_out_fraction = collector.get_positive_early_out_fraction();
                return collector.should_early_out();
            }
            false
        });
    }
}
