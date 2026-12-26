// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Finds bodies by their bounding boxes.

mod brute_force;
mod quad_tree;
mod quad_tree_broad_phase;

pub use brute_force::BroadPhaseBruteForce;
pub use quad_tree::*;
pub use quad_tree_broad_phase::BroadPhaseQuadTree;

use crate::*;
use rustyjolt_core::sync::MutexGuard;
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::Vec3;

/// A box that moves.
#[derive(Clone, Copy, Debug)]
pub struct AABoxCast {
    /// The box at the start.
    pub box_: AABox,
    /// Its movement. The length is also that of the cast.
    pub direction: Vec3,
}

/// All nodes of the tree are in use. There are enough for the maximum number of bodies, unless bodies are added in many
/// small groups without an update between them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OutOfNodes;

impl std::fmt::Display for OutOfNodes {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str("all nodes of the broad phase tree are in use")
    }
}

impl std::error::Error for OutOfNodes {}

/// The new tree of [`BroadPhase::update_prepare`].
#[derive(Default)]
pub struct UpdateState {
    /// The broad phase layer and its new root. `None` when nothing changed.
    pub tree: Option<(u32, QuadTreeUpdateState)>,
}

/// The trees of [`BroadPhase::add_bodies_prepare`]: for each broad phase layer the part of the sorted IDs and their
/// tree.
#[derive(Default)]
pub struct AddState {
    /// Empty for a broad phase that prepares nothing.
    pub layers: Vec<(std::ops::Range<usize>, QuadTreeAddState)>,
}

/// Finds bodies by their bounding boxes. The exact shapes are not tested. It is also possible during a step, from any
/// thread, and gives the bodies before or after the step.
pub trait BroadPhaseQuery: Send + Sync {
    /// The bodies that a ray hits.
    fn cast_ray(
        &self,
        ray: &RayCast,
        collector: &mut RayCastBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    );

    /// The bodies in a box.
    fn collide_aabox(
        &self,
        box_: &AABox,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    );

    /// The bodies in a sphere.
    fn collide_sphere(
        &self,
        center: Vec3,
        radius: f32,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    );

    /// The bodies at a point.
    fn collide_point(
        &self,
        point: Vec3,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    );

    /// The bodies in a box with a rotation.
    fn collide_oriented_box(
        &self,
        box_: &OrientedBox,
        collector: &mut CollideShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    );

    /// The bodies that a moving box hits.
    fn cast_aabox(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    );

    /// The bounding box of all bodies.
    fn get_bounds(&self) -> AABox;
}

/// The broad phase as the simulation uses it. The functions sort the IDs they get, and the caller has these bodies
/// locked.
pub trait BroadPhase: BroadPhaseQuery {
    /// Builds the trees again.
    fn optimize(&self) -> Result<(), OutOfNodes> {
        Ok(())
    }

    /// Builds the trees that changed since the last call again, so that each tree depends only on the IDs and the boxes of
    /// its bodies: two simulations with the same bodies then have the same trees. Not in C++.
    fn optimize_changed(&self) -> Result<(), OutOfNodes> {
        self.optimize()
    }

    /// Frees the old trees. No query of the simulation may run.
    fn frame_sync(&self) {
        {}
    }

    /// Blocks changes by other threads until the guard is dropped. A step has it, and passes `take_lock = false` to the
    /// functions below. C++ has a separate `UnlockModifications`.
    fn lock_modifications(&self) -> MutexGuard<'_, ()>;

    /// Builds a new tree, while queries use the old one.
    fn update_prepare(&self) -> Result<UpdateState, OutOfNodes> {
        Ok(UpdateState::default())
    }

    /// Uses the new tree.
    fn update_finalize(&self, _state: UpdateState) {
        {}
    }

    /// Prepares to add bodies, without a lock. Pass the same IDs in the new order to
    /// [`add_bodies_finalize`](Self::add_bodies_finalize) or [`add_bodies_abort`](Self::add_bodies_abort).
    fn add_bodies_prepare(&self, _ids: &mut [BodyID]) -> Result<AddState, OutOfNodes> {
        Ok(AddState::default())
    }

    /// Adds the bodies. After an error none of them is added.
    fn add_bodies_finalize(&self, ids: &mut [BodyID], state: AddState) -> Result<(), OutOfNodes>;

    /// Does not add the bodies.
    fn add_bodies_abort(&self, _ids: &mut [BodyID], _state: AddState) {
        {}
    }

    /// Removes bodies.
    fn remove_bodies(&self, ids: &mut [BodyID]);

    /// Call it when bounding boxes changed.
    fn notify_bodies_aabb_changed(&self, ids: &mut [BodyID], take_lock: bool);

    /// Call it when object layers changed.
    fn notify_bodies_layer_changed(&self, ids: &mut [BodyID]) -> Result<(), OutOfNodes>;

    /// The pairs of active bodies and other bodies. The step calls it, so it does not lock.
    fn find_colliding_pairs(
        &self,
        bodies: Bodies,
        active_ids: &mut [BodyID],
        speculative_contact_distance: f32,
        object_vs_broad_phase_layer_filter: &dyn ObjectVsBroadPhaseLayerFilter,
        object_layer_pair_filter: &dyn ObjectLayerPairFilter,
        collector: &mut BodyPairCollector,
    );

    /// As [`BroadPhaseQuery::cast_aabox`], for the step.
    fn cast_aabox_no_lock(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    );
}
