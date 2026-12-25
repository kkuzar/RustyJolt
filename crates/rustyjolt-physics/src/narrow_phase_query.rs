// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::physics_lock::EPhysicsLockTypes::PerBody;
use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{RMat44, RVec3, Vec3};

/// Finds the exact collisions of a ray, a point or a shape with the bodies: first with the bounding boxes, then with the
/// shapes. See [`PhysicsSystem::get_narrow_phase_query`] and [`StepContext::narrow_phase_query`].
///
/// All functions can run in many threads, also during an update in another thread. Then a query of the physics system
/// waits at the first body that it tests, until the update ends. A body that is removed during a query is tested or not.
///
/// What the code of the user can do during a query:
///
/// - [`BodyFilter::should_collide_locked`] and [`CollisionCollector::on_body`] get a locked body. A function that locks
///   bodies panics there, and so does another query.
/// - In the other functions of collectors and filters nothing is locked. They can read, change and remove all bodies,
///   also the one that is tested now, and start another query. The query continues with the shape that the body had.
/// - Nowhere can they call [`PhysicsSystem::update`], [`PhysicsSystem::optimize_broad_phase`],
///   [`PhysicsSystem::save_state`] or [`PhysicsSystem::restore_state`]. These wait for an update, which waits for the end of
///   all queries: they panic.
///
/// A thread that has a body locked cannot start a query, and a callback of a step needs the query of its context.
/// Otherwise the query panics, also when it would find no body.
#[derive(Clone, Copy)]
pub struct NarrowPhaseQuery<'a> {
    bodies: Source<'a>,
    broad_phase: &'a dyn BroadPhaseQuery,
}

#[derive(Clone, Copy)]
enum Source<'a> {
    Locks(BodyLockInterface<'a>),
    /// C++: `BodyLockInterfaceNoLock`.
    Step(Bodies<'a>),
}

impl<'a> NarrowPhaseQuery<'a> {
    /// Locks the bodies that it tests. C++ calls it `Init`.
    pub fn new(manager: &'a BodyManager, broad_phase: &'a dyn BroadPhaseQuery) -> Self {
        Self { bodies: Source::Locks(manager.body_lock_interface()), broad_phase }
    }

    /// For a step, which has all bodies locked.
    pub(crate) fn for_step(bodies: Bodies<'a>, broad_phase: &'a dyn BroadPhaseQuery) -> Self {
        Self { bodies: Source::Step(bodies), broad_phase }
    }

    /// Finds the closest hit of a ray, if its fraction is less than `max_fraction`. The default of C++ is
    /// `1.0 + f32::EPSILON`; hits after the end of the ray are never returned. Convex shapes are solid: a ray that starts
    /// inside has a hit at 0. The back of triangles also gives hits.
    ///
    /// For the normal use [`BodyRef::get_world_space_surface_normal`] with the point of the hit.
    ///
    /// The body is locked during the test of its shape, so a [`CustomShape`] cannot use the physics system there. C++
    /// takes a reference to the shape instead, which is slow when many threads do it.
    pub fn cast_ray(
        &self,
        ray: &RRayCast,
        max_fraction: f32,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
    ) -> Option<RayCastResult> {
        profile!("NarrowPhaseQuery::CastRay");
        self.check("NarrowPhaseQuery::cast_ray");
        let hit = RayCastResult { fraction: max_fraction, ..Default::default() };
        let mut collector =
            RayCollector { query: self, body_filter, ray, early_out_fraction: max_fraction, hit, had_hit: false };
        // The broad phase has single precision
        self.broad_phase.cast_ray(&(*ray).into(), &mut collector, broad_phase_layer_filter, object_layer_filter);
        (collector.had_hit && collector.hit.fraction <= 1.0).then_some(collector.hit)
    }

    /// Finds all hits of a ray. It is slower than [`cast_ray`](Self::cast_ray). C++ calls it `CastRay`.
    pub fn cast_ray_all(
        &self,
        ray: &RRayCast,
        settings: &RayCastSettings,
        collector: &mut CastRayCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
        shape_filter: ShapeFilterArg,
    ) {
        profile!("NarrowPhaseQuery::CastRay");
        self.check("NarrowPhaseQuery::cast_ray_all");
        let mut collector = BodyCollector::new(self, body_filter, collector, |shape, collector| {
            shape.cast_ray_all(ray, settings, collector, shape_filter);
        });
        self.broad_phase.cast_ray(&(*ray).into(), &mut collector, broad_phase_layer_filter, object_layer_filter);
    }

    /// Finds the shapes that contain a point. All shapes are solid; for a mesh that needs a closed surface.
    pub fn collide_point(
        &self,
        point: RVec3,
        collector: &mut CollidePointCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
        shape_filter: ShapeFilterArg,
    ) {
        profile!("NarrowPhaseQuery::CollidePoint");
        self.check("NarrowPhaseQuery::collide_point");
        let mut collector = BodyCollector::new(self, body_filter, collector, |shape, collector| {
            shape.collide_point(point, collector, shape_filter);
        });
        self.broad_phase.collide_point(point.into(), &mut collector, broad_phase_layer_filter, object_layer_filter);
    }

    /// Finds the collisions of a shape. The results are relative to `base_offset`: far from the origin a value close to
    /// the shape gives the best precision, such as the translation of `center_of_mass_transform`.
    pub fn collide_shape(
        &self,
        shape: &Shape,
        shape_scale: Vec3,
        center_of_mass_transform: RMat44,
        settings: &CollideShapeSettings,
        base_offset: RVec3,
        collector: &mut CollideShapeCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
        shape_filter: ShapeFilterArg,
    ) {
        profile!("NarrowPhaseQuery::CollideShape");
        self.check("NarrowPhaseQuery::collide_shape");
        let mut bounds = shape.get_world_space_bounds_r(center_of_mass_transform, shape_scale);
        bounds.expand_by(Vec3::replicate(settings.max_separation_distance));
        let mut collector = BodyCollector::new(self, body_filter, collector, |shape2, collector| {
            shape2.collide_shape(
                shape,
                shape_scale,
                center_of_mass_transform,
                settings,
                base_offset,
                collector,
                shape_filter,
            );
        });
        self.broad_phase.collide_aabox(&bounds, &mut collector, broad_phase_layer_filter, object_layer_filter);
    }

    /// As [`collide_shape`](Self::collide_shape), without the hits with internal edges. See
    /// [`InternalEdgeRemovingCollector`], which also needs two of the settings: these are replaced.
    pub fn collide_shape_with_internal_edge_removal(
        &self,
        shape: &Shape,
        shape_scale: Vec3,
        center_of_mass_transform: RMat44,
        settings: &CollideShapeSettings,
        base_offset: RVec3,
        collector: &mut CollideShapeCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
        shape_filter: ShapeFilterArg,
    ) {
        let mut settings = *settings;
        settings.base.active_edge_mode = EActiveEdgeMode::CollideWithAll;
        settings.base.collect_faces_mode = ECollectFacesMode::CollectFaces;
        // `on_body_end` flushes it
        let mut wrapper =
            InternalEdgeRemovingCollector::new(collector, settings.internal_edge_removal_vertex_tolerance_sq);
        self.collide_shape(
            shape,
            shape_scale,
            center_of_mass_transform,
            &settings,
            base_offset,
            &mut wrapper,
            broad_phase_layer_filter,
            object_layer_filter,
            body_filter,
            shape_filter,
        );
    }

    /// Finds the hits of a shape that moves. For `base_offset` see [`collide_shape`](Self::collide_shape); a good value is
    /// the start of the cast.
    pub fn cast_shape(
        &self,
        shape_cast: &RShapeCast,
        settings: &ShapeCastSettings,
        base_offset: RVec3,
        collector: &mut CastShapeCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
        shape_filter: ShapeFilterArg,
    ) {
        profile!("NarrowPhaseQuery::CastShape");
        self.check("NarrowPhaseQuery::cast_shape");
        let mut bounds = shape_cast.shape_world_bounds;
        bounds.expand_by(Vec3::replicate(settings.extra_convex_radius));
        let mut collector = BodyCollector::new(self, body_filter, collector, |shape, collector| {
            shape.cast_shape(shape_cast, settings, base_offset, collector, shape_filter);
        });
        self.broad_phase.cast_aabox(
            &AABoxCast { box_: bounds, direction: shape_cast.direction },
            &mut collector,
            broad_phase_layer_filter,
            object_layer_filter,
        );
    }

    /// Finds the leaf shapes that touch a box in world space.
    pub fn collect_transformed_shapes(
        &self,
        box_: &AABox,
        collector: &mut TransformedShapeCollector,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
        shape_filter: ShapeFilterArg,
    ) {
        self.check("NarrowPhaseQuery::collect_transformed_shapes");
        let mut collector = BodyCollector::new(self, body_filter, collector, |shape, collector| {
            shape.collect_transformed_shapes(box_, collector, shape_filter);
        });
        self.broad_phase.collide_aabox(box_, &mut collector, broad_phase_layer_filter, object_layer_filter);
    }

    /// Panics when a lock of a body would be a deadlock, also if the query would find no body.
    #[track_caller]
    fn check(&self, function: &str) {
        if let Source::Locks(bodies) = self.bodies {
            bodies.context().check(function);
            drop(bodies.context().lock(PerBody)); // Only for its check
        }
    }

    /// Calls `f` with a body that the filter selects, while it is locked. The body can be gone since the broad phase found
    /// it.
    fn with_body<R>(&self, id: BodyID, filter: &dyn BodyFilter, f: impl FnOnce(BodyRef) -> R) -> Option<R> {
        if !filter.should_collide(id) {
            return None;
        }
        let f = |body: BodyRef| (body.is_in_broad_phase() && filter.should_collide_locked(body)).then(|| f(body));
        match self.bodies {
            Source::Locks(bodies) => f(bodies.read_for("NarrowPhaseQuery", id)?.body()),
            Source::Step(bodies) => f(bodies.try_get(id)?),
        }
    }
}

/// Tests the bodies of the broad phase for [`NarrowPhaseQuery::cast_ray`].
struct RayCollector<'a> {
    query: &'a NarrowPhaseQuery<'a>,
    body_filter: &'a dyn BodyFilter,
    ray: &'a RRayCast,
    early_out_fraction: f32,
    hit: RayCastResult,
    had_hit: bool,
}

impl CollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> for RayCollector<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, result: &BroadPhaseCastResult) {
        debug_assert!(result.fraction < self.hit.fraction, "the broad phase must skip this body");
        let (ray, hit) = (self.ray, &mut self.hit);
        // No code of the user runs here, so the lock can stay and the shape needs no clone
        let is_hit =
            self.query.with_body(result.body_id, self.body_filter, |body| {
                let (position, rotation) = (body.get_center_of_mass_position(), body.get_rotation());
                TransformedShape::new(position, rotation, None, body.get_id(), SubShapeIDCreator::default())
                    .cast_ray_at(body.get_shape(), ray, hit)
            });
        if is_hit == Some(true) {
            debug_assert!(self.hit.fraction >= 0.0 && self.hit.fraction < self.early_out_fraction);
            self.had_hit = true;
            self.update_early_out_fraction(self.hit.fraction);
        }
    }
}

/// What the broad phase finds.
trait BodyHit {
    fn body_id(&self) -> BodyID;
}

impl BodyHit for BodyID {
    fn body_id(&self) -> BodyID {
        *self
    }
}

impl BodyHit for BroadPhaseCastResult {
    fn body_id(&self) -> BodyID {
        self.body_id
    }
}

/// Tests the bodies of the broad phase with `test`, which passes the hits to the collector of the user.
struct BodyCollector<'a, 'b, R, T, F> {
    query: &'a NarrowPhaseQuery<'a>,
    body_filter: &'a dyn BodyFilter,
    collector: &'a mut (dyn CollisionCollector<R, T> + 'b),
    test: F,
    early_out_fraction: f32,
}

impl<'a, 'b, R, T, F> BodyCollector<'a, 'b, R, T, F>
where
    T: CollisionCollectorTraits,
    F: FnMut(&TransformedShape, &mut (dyn CollisionCollector<R, T> + 'b)),
{
    fn new(
        query: &'a NarrowPhaseQuery<'a>,
        body_filter: &'a dyn BodyFilter,
        collector: &'a mut (dyn CollisionCollector<R, T> + 'b),
        test: F,
    ) -> Self {
        let early_out_fraction = collector.get_early_out_fraction();
        Self { query, body_filter, collector, test, early_out_fraction }
    }
}

impl<'b, H, R, T, F> CollisionCollector<H, T> for BodyCollector<'_, 'b, R, T, F>
where
    H: BodyHit,
    T: CollisionCollectorTraits,
    F: FnMut(&TransformedShape, &mut (dyn CollisionCollector<R, T> + 'b)),
{
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, hit: &H) {
        // The clone of the shape is necessary: the user can remove the body in the callbacks
        let shape = self.query.with_body(hit.body_id(), self.body_filter, |body| {
            let shape = body.get_transformed_shape();
            self.collector.on_body(body);
            shape
        });
        if let Some(shape) = shape {
            (self.test)(&shape, self.collector);
            // Before the fraction is read, because it can change it
            self.collector.on_body_end();
            let fraction = self.collector.get_early_out_fraction();
            debug_assert!(fraction <= self.early_out_fraction);
            self.early_out_fraction = fraction;
        }
    }
}
