// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[path = "query_locks.rs"]
mod query_locks;

use crate::physics_lock::{EPhysicsLockTypes, LockScope, PhysicsLockContext, StepScope};
use crate::*;
use query_locks::QueryLocks;
use rustyjolt_core::quick_sort;
use rustyjolt_core::sync::{AtomicU32, Mutex, MutexGuard, Ordering::*, RwLockReadGuard};
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::Vec3;
use std::sync::{Arc, PoisonError};

/// The broad phase of the simulation: a [`QuadTree`] for each broad phase layer.
///
/// Queries can run at any time. Changes wait for each other; in C++ they can run at the same time. `optimize` must not run
/// at the same time as another `optimize`, a step, or a change of a body in another thread.
///
/// Only a step or `optimize` frees the nodes of removed bodies. After [`OutOfNodes`] call `optimize` and try again. A step
/// alone is not enough when a layer has no bodies any more. A collector must not call `optimize` or a step: it panics.
pub struct BroadPhaseQuadTree {
    arrays: Arc<BodyArrays>,
    tracking: Box<[Tracking]>,
    layers: Box<[QuadTree]>,
    /// The layers that a step updates in turn.
    next_layer_to_update: AtomicU32,
    update_lock: Mutex<()>,
    query_locks: QueryLocks,
    context: PhysicsLockContext,
}

/// Sorts the IDs by layer and returns the IDs of each layer.
fn split_by<K: PartialOrd>(ids: &mut [BodyID], key: impl Fn(BodyID) -> K) -> impl Iterator<Item = &mut [BodyID]> {
    quick_sort(ids, |&a, &b| key(a) < key(b));
    ids.chunk_by_mut(move |&a, &b| key(a) == key(b))
}

impl BroadPhaseQuadTree {
    /// For the bodies of `manager`. C++ calls it `Init`.
    pub fn new(manager: &BodyManager) -> Self {
        let num_layers = manager.get_broad_phase_layer_interface().get_num_broad_phase_layers();
        debug_assert!(num_layers < BROAD_PHASE_LAYER_INVALID.0.into());
        let allocator = Arc::new(QuadTree::new_allocator(manager.get_max_bodies()));
        Self {
            arrays: manager.arrays().clone(),
            tracking: (0..manager.get_max_bodies()).map(|_| Tracking::default()).collect(),
            layers: (0..num_layers).map(|_| QuadTree::new(allocator.clone())).collect(),
            next_layer_to_update: AtomicU32::new(0),
            update_lock: Mutex::new(()),
            query_locks: QueryLocks::new(num_layers),
            context: manager.lock_context(),
        }
    }

    fn tracking(&self, id: BodyID) -> &Tracking {
        &self.tracking[id.get_index() as usize]
    }

    /// For a function that a step never calls.
    #[track_caller]
    fn lock_update(&self, function: &str) -> (MutexGuard<'_, ()>, LockScope) {
        self.context.check(function);
        let scope = self.context.lock(EPhysicsLockTypes::BroadPhaseUpdate);
        (self.lock_modifications(), scope)
    }

    /// Keeps the nodes that a query can visit. It is not in the check of the order of the locks, because nothing waits for a
    /// query while it has another lock. A job of a step needs no lock, because the nodes become free only between the updates.
    fn lock_query(&self) -> Option<(RwLockReadGuard<'_, ()>, StepScope)> {
        (!self.context.is_in_job()).then(|| (self.query_locks.read(), self.context.enter_query()))
    }

    /// Calls `query` for the trees with bodies in the layers of the filter, until it returns true.
    fn find(&self, filter: &dyn BroadPhaseLayerFilter, mut query: impl FnMut(&QuadTree) -> bool) {
        for (layer, tree) in (0..).map(BroadPhaseLayer).zip(&self.layers) {
            if tree.has_bodies() && filter.should_collide(layer) && query(tree) {
                break;
            }
        }
    }

    fn reset_tracking(&self, ids: &[BodyID]) {
        ids.iter().for_each(|&id| self.tracking(id).set_layers(BROAD_PHASE_LAYER_INVALID, OBJECT_LAYER_INVALID));
    }

    fn abort(&self, ids: &[BodyID], layers: impl IntoIterator<Item = (std::ops::Range<usize>, QuadTreeAddState)>) {
        for (range, state) in layers {
            let ids = &ids[range];
            self.layers[self.tracking(ids[0]).broad_phase_layer().0 as usize].add_bodies_abort(&self.tracking, state);
            self.reset_tracking(ids);
        }
    }

    /// Builds the trees that `is_old` selects again.
    fn rebuild(
        &self,
        is_old: impl Fn(&QuadTree) -> bool,
        build: impl Fn(&QuadTree) -> Result<QuadTreeUpdateState, OutOfNodes>,
    ) -> Result<(), OutOfNodes> {
        profile!("BroadPhaseQuadTree::Optimize");
        self.context.check("BroadPhase::optimize");
        for tree in &self.layers {
            // Frees the nodes of the tree before. C++ frees them after all trees, and there it does not wait for the queries
            // that still use them.
            self.frame_sync();
            let _lock = self.lock_update("BroadPhase::optimize");
            if is_old(tree) {
                let state = build(tree)?;
                tree.update_finalize(&self.arrays, &self.tracking, state);
                self.query_locks.switch();
            }
        }
        self.frame_sync();
        self.next_layer_to_update.store(0, Relaxed);
        Ok(())
    }

    /// `remove_bodies` with the lock.
    fn remove(&self, ids: &mut [BodyID]) {
        for ids in split_by(ids, |id| self.tracking(id).broad_phase_layer()) {
            let layer = self.tracking(ids[0]).broad_phase_layer();
            assert!(layer != BROAD_PHASE_LAYER_INVALID, "{:?} is not in the broad phase", ids[0]);
            self.layers[layer.0 as usize].remove_bodies(&self.tracking, ids);
            self.reset_tracking(ids);
            for id in ids {
                self.arrays.set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, false);
            }
        }
    }

    /// `add_bodies_finalize` with the lock.
    fn add(&self, ids: &[BodyID], state: AddState) -> Result<(), OutOfNodes> {
        for (i, (range, tree_state)) in state.layers.iter().enumerate() {
            let layer = self.tracking(ids[range.start]).broad_phase_layer();
            let tree = &self.layers[layer.0 as usize];
            if let Err(error) = tree.add_bodies_finalize(&self.tracking, range.len() as u32, *tree_state) {
                self.remove(&mut ids[..range.start].to_vec());
                self.abort(ids, state.layers.into_iter().skip(i));
                return Err(error);
            }
            for id in &ids[range.clone()] {
                let index = id.get_index();
                debug_assert_eq!(self.tracking(*id).object_layer(), self.arrays.get_object_layer(index));
                self.arrays.set_flag(index, body_flags::IS_IN_BROAD_PHASE, true);
            }
        }
        Ok(())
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
        profile!("BroadPhaseQuadTree::CastRay");
        let _lock = self.lock_query();
        self.find(broad_phase_layer_filter, |tree| {
            tree.cast_ray(ray, collector, object_layer_filter, &self.tracking);
            collector.should_early_out()
        });
    }

    fn collide_aabox(
        &self,
        box_: &AABox,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        profile!("BroadPhaseQuadTree::CollideAABox");
        let _lock = self.lock_query();
        self.find(broad_phase_layer_filter, |tree| {
            tree.collide_aabox(box_, collector, object_layer_filter, &self.tracking);
            collector.should_early_out()
        });
    }

    fn collide_sphere(
        &self,
        center: Vec3,
        radius: f32,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        profile!("BroadPhaseQuadTree::CollideSphere");
        let _lock = self.lock_query();
        self.find(broad_phase_layer_filter, |tree| {
            tree.collide_sphere(center, radius, collector, object_layer_filter, &self.tracking);
            collector.should_early_out()
        });
    }

    fn collide_point(
        &self,
        point: Vec3,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        profile!("BroadPhaseQuadTree::CollidePoint");
        let _lock = self.lock_query();
        self.find(broad_phase_layer_filter, |tree| {
            tree.collide_point(point, collector, object_layer_filter, &self.tracking);
            collector.should_early_out()
        });
    }

    fn collide_oriented_box(
        &self,
        box_: &OrientedBox,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        profile!("BroadPhaseQuadTree::CollideOrientedBox");
        let _lock = self.lock_query();
        self.find(broad_phase_layer_filter, |tree| {
            tree.collide_oriented_box(box_, collector, object_layer_filter, &self.tracking);
            collector.should_early_out()
        });
    }

    fn cast_aabox(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        let _lock = self.lock_query();
        self.cast_aabox_no_lock(box_, collector, broad_phase_layer_filter, object_layer_filter);
    }

    fn get_bounds(&self) -> AABox {
        let _lock = self.lock_query();
        let mut bounds = AABox::default();
        self.layers.iter().for_each(|tree| bounds.encapsulate_box(&tree.get_bounds()));
        bounds
    }
}

impl BroadPhase for BroadPhaseQuadTree {
    fn optimize(&self) -> Result<(), OutOfNodes> {
        let build = |tree: &QuadTree| tree.update_prepare(&self.arrays, &self.tracking, true);
        self.rebuild(|tree| tree.has_bodies() || tree.is_dirty(), build)
    }

    fn optimize_changed(&self) -> Result<(), OutOfNodes> {
        self.rebuild(QuadTree::is_out_of_order, |tree| tree.rebuild_prepare(&self.arrays, &self.tracking))
    }

    fn frame_sync(&self) {
        profile!("BroadPhaseQuadTree::FrameSync");
        self.context.check_query("BroadPhase::frame_sync");
        let _scope = self.context.lock(EPhysicsLockTypes::BroadPhaseQuery);
        self.query_locks.wait_for_old_queries();
        self.layers.iter().for_each(QuadTree::discard_old_tree);
    }

    fn lock_modifications(&self) -> MutexGuard<'_, ()> {
        self.update_lock.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn update_prepare(&self) -> Result<UpdateState, OutOfNodes> {
        debug_assert!(self.update_lock.try_lock().is_err(), "call lock_modifications first");
        let num_layers = self.layers.len() as u32;
        for _ in 0..num_layers {
            let layer = self.next_layer_to_update.load(Relaxed);
            self.next_layer_to_update.store((layer + 1) % num_layers, Relaxed);
            let tree = &self.layers[layer as usize];
            if tree.has_bodies() && tree.is_dirty() && tree.can_be_updated() {
                let state = tree.update_prepare(&self.arrays, &self.tracking, false)?;
                return Ok(UpdateState { tree: Some((layer, state)) });
            }
        }
        Ok(UpdateState::default())
    }

    fn update_finalize(&self, state: UpdateState) {
        debug_assert!(self.update_lock.try_lock().is_err(), "call lock_modifications first");
        if let Some((layer, state)) = state.tree {
            self.layers[layer as usize].update_finalize(&self.arrays, &self.tracking, state);
            self.query_locks.switch();
        }
    }

    fn add_bodies_prepare(&self, ids: &mut [BodyID]) -> Result<AddState, OutOfNodes> {
        profile!("BroadPhaseQuadTree::AddBodiesPrepare");
        let mut state = AddState::default();
        let mut start = 0;
        let mut result = Ok(());
        for ids in split_by(ids, |id| self.arrays.get_broad_phase_layer(id.get_index())) {
            let layer = self.arrays.get_broad_phase_layer(ids[0].get_index());
            debug_assert!(ids.iter().all(|&id| self.tracking(id).broad_phase_layer() == BROAD_PHASE_LAYER_INVALID));
            match self.layers[layer.0 as usize].add_bodies_prepare(&self.arrays, &self.tracking, ids) {
                Ok(tree_state) => state.layers.push((start..start + ids.len(), tree_state)),
                Err(error) => {
                    result = Err(error);
                    break;
                }
            }
            for &mut id in &mut *ids {
                self.tracking(id).set_layers(layer, self.arrays.get_object_layer(id.get_index()));
            }
            start += ids.len();
        }
        if let Err(error) = result {
            self.abort(ids, state.layers);
            return Err(error);
        }
        Ok(state)
    }

    fn add_bodies_finalize(&self, ids: &mut [BodyID], state: AddState) -> Result<(), OutOfNodes> {
        profile!("BroadPhaseQuadTree::AddBodiesFinalize");
        let _lock = self.lock_update("BroadPhase::add_bodies_finalize");
        self.add(ids, state)
    }

    fn add_bodies_abort(&self, ids: &mut [BodyID], state: AddState) {
        profile!("BroadPhaseQuadTree::AddBodiesAbort");
        self.abort(ids, state.layers);
    }

    fn remove_bodies(&self, ids: &mut [BodyID]) {
        profile!("BroadPhaseQuadTree::RemoveBodies");
        let _lock = self.lock_update("BroadPhase::remove_bodies");
        self.remove(ids);
    }

    fn notify_bodies_aabb_changed(&self, ids: &mut [BodyID], take_lock: bool) {
        profile!("BroadPhaseQuadTree::NotifyBodiesAABBChanged");
        let _lock = take_lock.then(|| self.lock_update("BroadPhase::notify_bodies_aabb_changed"));
        debug_assert!(self.update_lock.try_lock().is_err(), "call lock_modifications first");
        for ids in split_by(ids, |id| self.tracking(id).broad_phase_layer()) {
            let layer = self.tracking(ids[0]).broad_phase_layer();
            self.layers[layer.0 as usize].notify_bodies_aabb_changed(&self.arrays, &self.tracking, ids);
        }
    }

    fn notify_bodies_layer_changed(&self, ids: &mut [BodyID]) -> Result<(), OutOfNodes> {
        profile!("BroadPhaseQuadTree::NotifyBodiesLayerChanged");
        // The bodies that go to another tree move to the start
        let mut num_changed = ids.len();
        for i in (0..ids.len()).rev() {
            let (index, tracking) = (ids[i].get_index(), self.tracking(ids[i]));
            let layer = self.arrays.get_broad_phase_layer(index);
            if tracking.broad_phase_layer() == layer {
                tracking.set_layers(layer, self.arrays.get_object_layer(index));
                num_changed -= 1;
                ids.swap(i, num_changed);
            }
        }
        let ids = &mut ids[..num_changed];
        if ids.is_empty() {
            return Ok(());
        }
        // Not before, as in C++: a step listener can change the object layer while the step has this lock
        let _lock = self.lock_update("BroadPhase::notify_bodies_layer_changed");
        self.remove(ids);
        let state = self.add_bodies_prepare(ids)?;
        self.add(ids, state)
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
        profile!("BroadPhaseQuadTree::FindCollidingPairs");
        // No lock, because the step does not change the tree during the search
        for ids in split_by(active_ids, |id| self.tracking(id).object_layer()) {
            let object_layer = self.tracking(ids[0]).object_layer();
            debug_assert!(object_layer != OBJECT_LAYER_INVALID);
            for (layer, tree) in (0..).map(BroadPhaseLayer).zip(&self.layers) {
                if tree.has_bodies() && object_vs_broad_phase_layer_filter.should_collide(object_layer, layer) {
                    let distance = speculative_contact_distance;
                    tree.find_colliding_pairs(bodies, ids, distance, object_layer_pair_filter, collector);
                }
            }
        }
    }

    fn cast_aabox_no_lock(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        profile!("BroadPhaseQuadTree::CastAABoxNoLock");
        self.find(broad_phase_layer_filter, |tree| {
            tree.cast_aabox(box_, collector, object_layer_filter, &self.tracking);
            collector.should_early_out()
        });
    }
}
