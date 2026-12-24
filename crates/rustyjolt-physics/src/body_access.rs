// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! How a [`BodyInterface`] gets to the bodies: with their locks, or without them in a step listener.

use crate::*;

/// Sealed: only [`Locked`] and [`InStep`].
pub trait Access: sealed::Sealed + Copy {}

/// The functions of a [`BodyInterface`] lock the bodies. C++ calls it `BodyLockInterfaceLocking`.
#[derive(Clone, Copy)]
pub struct Locked;

/// The interface of a [`StepListenerContext`]: the step has locked all bodies, so it takes no lock. C++ calls it
/// `BodyLockInterfaceNoLock`.
#[derive(Clone, Copy)]
pub struct InStep<'a>(pub(crate) Bodies<'a>);

impl Access for Locked {}
impl Access for InStep<'_> {}

/// What the functions of a [`Character`] or a [`Ragdoll`] need: a [`PhysicsSystem`], or in a step listener the
/// [`StepListenerContext`], which takes no lock. C++ has `inLockBodies` for this.
pub trait BodySystem {
    /// If the interface locks.
    type Access: Access;

    /// The bodies.
    fn body_interface(&self) -> BodyInterface<'_, Self::Access>;

    /// See [`PhysicsSystem::get_narrow_phase_query`].
    fn narrow_phase_query(&self) -> NarrowPhaseQuery<'_>;

    /// See [`PhysicsSystem::get_default_broad_phase_layer_filter`] and [`PhysicsSystem::get_default_layer_filter`].
    fn default_filters(&self, layer: ObjectLayer) -> (DefaultBroadPhaseLayerFilter<'_>, DefaultObjectLayerFilter<'_>);

    /// See [`PhysicsSystem::with_constraint`].
    fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R>;
}

impl BodySystem for PhysicsSystem {
    type Access = Locked;

    fn body_interface(&self) -> BodyInterface<'_> {
        self.get_body_interface()
    }

    fn narrow_phase_query(&self) -> NarrowPhaseQuery<'_> {
        self.get_narrow_phase_query()
    }

    fn default_filters(&self, layer: ObjectLayer) -> (DefaultBroadPhaseLayerFilter<'_>, DefaultObjectLayerFilter<'_>) {
        (self.get_default_broad_phase_layer_filter(layer), self.get_default_layer_filter(layer))
    }

    fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        self.with_constraint(id, f)
    }
}

impl<T: BodySystem> BodySystem for std::sync::Arc<T> {
    type Access = T::Access;

    fn body_interface(&self) -> BodyInterface<'_, T::Access> {
        (**self).body_interface()
    }

    fn narrow_phase_query(&self) -> NarrowPhaseQuery<'_> {
        (**self).narrow_phase_query()
    }

    fn default_filters(&self, layer: ObjectLayer) -> (DefaultBroadPhaseLayerFilter<'_>, DefaultObjectLayerFilter<'_>) {
        (**self).default_filters(layer)
    }

    fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        (**self).with_constraint(id, f)
    }
}

impl<'a> BodySystem for StepListenerContext<'a> {
    type Access = InStep<'a>;

    fn body_interface(&self) -> BodyInterface<'_, InStep<'a>> {
        self.body_interface()
    }

    fn narrow_phase_query(&self) -> NarrowPhaseQuery<'_> {
        self.step.narrow_phase_query()
    }

    fn default_filters(&self, layer: ObjectLayer) -> (DefaultBroadPhaseLayerFilter<'_>, DefaultObjectLayerFilter<'_>) {
        (self.get_default_broad_phase_layer_filter(layer), self.get_default_layer_filter(layer))
    }

    fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        self.with_constraint(id, f)
    }
}

mod sealed {
    use super::*;

    /// `function` is the name for the message when this would be a deadlock.
    pub trait Sealed {
        fn check(&self, manager: &BodyManager, function: &str);

        fn read<R>(
            &self,
            manager: &BodyManager,
            function: &str,
            id: BodyID,
            default: R,
            f: impl FnOnce(BodyRef) -> R,
        ) -> R;

        /// Calls `f` for each ID, with all bodies locked at the same time.
        fn read_multi(
            &self,
            manager: &BodyManager,
            function: &str,
            ids: &[BodyID],
            f: impl FnMut(usize, Option<BodyRef>),
        );

        /// Calls `f` with two bodies, both locked.
        fn read_pair<R>(
            &self,
            manager: &BodyManager,
            function: &str,
            ids: [BodyID; 2],
            f: impl FnOnce([Option<BodyRef>; 2]) -> R,
        ) -> R;

        /// Gives each body the group that `f` makes of its group, with all bodies locked at the same time.
        fn set_collision_groups(
            &self,
            manager: &BodyManager,
            function: &str,
            ids: &[BodyID],
            f: impl Fn(&CollisionGroup) -> CollisionGroup,
        );

        fn write<R: Default>(
            &self,
            manager: &BodyManager,
            function: &str,
            id: BodyID,
            f: impl FnOnce(BodyStep) -> R,
        ) -> R;

        /// Puts a body that the caller has locked in the active list.
        fn activate(&self, manager: &BodyManager, body: BodyStep);

        fn activate_ids(&self, manager: &BodyManager, function: &str, ids: &[BodyID]);

        fn deactivate(&self, manager: &BodyManager, body: BodyStep);

        /// Before a body in the world goes to another broad phase layer.
        fn check_broad_phase_layer(&self, body: BodyRef, layer: BroadPhaseLayer);
    }

    impl Sealed for Locked {
        fn check(&self, manager: &BodyManager, function: &str) {
            manager.lock_context().check(function);
        }

        fn read<R>(
            &self,
            manager: &BodyManager,
            function: &str,
            id: BodyID,
            default: R,
            f: impl FnOnce(BodyRef) -> R,
        ) -> R {
            manager.body_lock_interface().read_for(function, id).map_or(default, |lock| f(lock.body()))
        }

        fn read_multi(
            &self,
            manager: &BodyManager,
            function: &str,
            ids: &[BodyID],
            mut f: impl FnMut(usize, Option<BodyRef>),
        ) {
            let bodies = manager.body_lock_interface().read_multi_for(function, ids);
            (0..ids.len()).for_each(|i| f(i, bodies.body(i)));
        }

        fn read_pair<R>(
            &self,
            manager: &BodyManager,
            function: &str,
            ids: [BodyID; 2],
            f: impl FnOnce([Option<BodyRef>; 2]) -> R,
        ) -> R {
            let bodies = manager.body_lock_interface().read_multi_for(function, &ids);
            f([bodies.body(0), bodies.body(1)])
        }

        fn set_collision_groups(
            &self,
            manager: &BodyManager,
            function: &str,
            ids: &[BodyID],
            f: impl Fn(&CollisionGroup) -> CollisionGroup,
        ) {
            let mut bodies = manager.body_lock_interface().write_multi_for(function, ids);
            for i in 0..ids.len() {
                if let Some(mut body) = bodies.body(i) {
                    let group = f(body.as_ref().get_collision_group());
                    body.set_collision_group(group);
                }
            }
        }

        fn write<R: Default>(
            &self,
            manager: &BodyManager,
            function: &str,
            id: BodyID,
            f: impl FnOnce(BodyStep) -> R,
        ) -> R {
            let locks = manager.body_lock_interface();
            locks.write_for(function, id).map_or_else(R::default, |mut lock| f(lock.body().as_step()))
        }

        fn activate(&self, manager: &BodyManager, body: BodyStep) {
            manager.activate_bodies([body]);
        }

        fn activate_ids(&self, manager: &BodyManager, function: &str, ids: &[BodyID]) {
            manager.activate_bodies(manager.body_lock_interface().write_multi_for(function, ids).steps());
        }

        fn deactivate(&self, manager: &BodyManager, body: BodyStep) {
            manager.deactivate_bodies([body]);
        }

        fn check_broad_phase_layer(&self, _body: BodyRef, _layer: BroadPhaseLayer) {}
    }

    impl Sealed for InStep<'_> {
        fn check(&self, _manager: &BodyManager, _function: &str) {}

        fn read<R>(
            &self,
            _manager: &BodyManager,
            _function: &str,
            id: BodyID,
            default: R,
            f: impl FnOnce(BodyRef) -> R,
        ) -> R {
            self.0.try_get(id).map_or(default, f)
        }

        fn read_multi(
            &self,
            _manager: &BodyManager,
            _function: &str,
            ids: &[BodyID],
            mut f: impl FnMut(usize, Option<BodyRef>),
        ) {
            ids.iter().enumerate().for_each(|(i, &id)| f(i, self.0.try_get(id)));
        }

        fn read_pair<R>(
            &self,
            _manager: &BodyManager,
            _function: &str,
            ids: [BodyID; 2],
            f: impl FnOnce([Option<BodyRef>; 2]) -> R,
        ) -> R {
            f(ids.map(|id| self.0.try_get(id)))
        }

        fn set_collision_groups(
            &self,
            manager: &BodyManager,
            _function: &str,
            ids: &[BodyID],
            f: impl Fn(&CollisionGroup) -> CollisionGroup,
        ) {
            for body in ids.iter().filter_map(|&id| self.0.try_get(id)) {
                manager.set_collision_group_in_step(BodyStep::for_listener(body), f(body.get_collision_group()));
            }
        }

        fn write<R: Default>(
            &self,
            _manager: &BodyManager,
            _function: &str,
            id: BodyID,
            f: impl FnOnce(BodyStep) -> R,
        ) -> R {
            self.0.try_get(id).map_or_else(R::default, |body| f(BodyStep::for_listener(body)))
        }

        fn activate(&self, manager: &BodyManager, body: BodyStep) {
            manager.active_bodies().activate_each(manager.arrays(), std::iter::once(body));
        }

        fn activate_ids(&self, manager: &BodyManager, _function: &str, ids: &[BodyID]) {
            manager.active_bodies().activate(self.0, ids);
        }

        fn deactivate(&self, _manager: &BodyManager, body: BodyStep) {
            // C++ asserts: the step has the list of active bodies
            panic!("a step listener cannot deactivate {:?}", body.get_id());
        }

        fn check_broad_phase_layer(&self, body: BodyRef, layer: BroadPhaseLayer) {
            // C++ waits for ever for the lock of the broad phase that the step has
            assert!(
                body.get_broad_phase_layer() == layer,
                "a step listener cannot move {:?} to another broad phase layer",
                body.get_id()
            );
        }
    }
}
