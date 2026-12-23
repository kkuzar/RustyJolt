// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `Hair::InitializeContext`
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::hair::{DEFAULT_ITERATIONS_PER_SECOND, Hair, HairError};
use crate::physics_lock::EPhysicsLockTypes::PerBody;
use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;

/// The most iterations of one update. C++ has no limit, but each iteration needs a buffer.
const MAX_ITERATIONS: f32 = 65_536.0;

/// A convex hull near the hair. The transform is in the space of the hair.
pub(super) struct LeafShape {
    pub transform: Mat44,
    pub scale: Vec3,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub shape: Shape,
}

impl LeafShape {
    pub fn hull(&self) -> &ConvexHullShape {
        self.shape.as_convex_hull().expect("only convex hulls are collected")
    }
}

/// The values for one update. The times are those of one iteration.
pub(super) struct UpdateContext {
    /// Transforms positions from the old space of the hair to the new one.
    pub delta_transform: Mat44,
    pub delta_transform_quat: Quat,
    pub num_iterations: u32,
    pub needs_collision: bool,
    pub needs_grid: bool,
    /// Nothing is simulated.
    pub global_pose_only: bool,
    pub has_transform_changed: bool,
    pub delta_time: f32,
    pub half_delta_time: f32,
    pub inv_delta_time_sq: f32,
    pub two_div_delta_time: f32,
    /// `delta_time` divided by the default one.
    pub time_ratio: f32,
    pub sub_step_gravity: Vec3,
    pub shapes: Vec<LeafShape>,
}

impl Hair {
    /// Calculates the values and finds the hulls. It changes nothing: `update` stores the new position later.
    pub(super) fn initialize_context(
        &self,
        delta_time: f32,
        system: &PhysicsSystem,
    ) -> Result<UpdateContext, HairError> {
        let settings = &self.get_groom().settings;

        let clamped_delta_time = std_min(delta_time, settings.max_delta_time);
        let num_iterations = (clamped_delta_time * settings.num_iterations_per_second as f32).round();
        // C++ converts any value to an unsigned number, which is undefined for negative and very large values. A negative
        // time step of less than half an iteration is no iteration.
        if !(0.0..=MAX_ITERATIONS).contains(&num_iterations) {
            return Err(HairError::Invalid("The time step must not be negative or too long".into()));
        }
        if !(0..3).all(|i| self.position[i].is_finite()) || self.rotation.is_nan() {
            return Err(HairError::Invalid("The position or the rotation is not finite".into()));
        }
        let num_iterations = num_iterations as u32;
        let delta_time = if num_iterations > 0 { clamped_delta_time / num_iterations as f32 } else { 0.0 };

        // Calculate delta transform from previous to current position and rotation
        let transform = self.get_world_transform();
        let inverse_transform = transform.inversed_rotation_translation();
        let previous_transform = RMat44::rotation_translation(self.previous_rotation, self.previous_position);
        let delta_transform = (inverse_transform * previous_transform).to_mat44();

        // Check if we need collision detection / grid
        let materials = self.get_materials();
        let shapes = if materials.iter().any(|material| material.enable_collision) {
            self.collect_shapes(system, transform, inverse_transform)
        } else {
            Vec::new()
        };

        let has_time = delta_time > 0.0;
        Ok(UpdateContext {
            delta_transform,
            delta_transform_quat: delta_transform.get_quaternion(),
            num_iterations,
            needs_collision: !shapes.is_empty(),
            needs_grid: materials.iter().any(|material| material.needs_grid()),
            global_pose_only: materials.iter().all(|material| material.global_pose_only()),
            has_transform_changed: self.position != self.previous_position || self.rotation != self.previous_rotation,
            delta_time,
            half_delta_time: 0.5 * delta_time,
            inv_delta_time_sq: if has_time { 1.0 / square(delta_time) } else { 1.0e12 },
            two_div_delta_time: if has_time { 2.0 / delta_time } else { 1.0e12 },
            time_ratio: delta_time * DEFAULT_ITERATIONS_PER_SECOND as f32,
            sub_step_gravity: (self.rotation.conjugated() * system.get_gravity()) * delta_time,
            shapes,
        })
    }

    /// The hulls of the rigid bodies that touch the simulation bounds, in the order of the broad phase.
    fn collect_shapes(&self, system: &PhysicsSystem, transform: RMat44, inverse_transform: RMat44) -> Vec<LeafShape> {
        let bodies = system.get_body_lock_interface();
        // As `NarrowPhaseQuery`: panic where a lock would be a deadlock, also when there is no body
        bodies.context().check("Hair::update");
        drop(bodies.context().lock(PerBody));

        let bounds = &self.get_groom().settings.simulation_bounds;
        let mut collector = BodyCollector {
            bodies,
            transform,
            inverse_transform,
            bounds,
            shapes: Vec::new(),
            early_out_fraction: f32::MAX,
        };
        system.get_broad_phase_query().collide_aabox(
            &bounds.transformed_r(transform),
            &mut collector,
            &system.get_default_broad_phase_layer_filter(self.layer),
            &system.get_default_layer_filter(self.layer),
        );
        collector.shapes
    }
}

/// The functions that both collectors have.
macro_rules! no_context {
    () => {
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
    };
}

struct BodyCollector<'a> {
    bodies: BodyLockInterface<'a>,
    transform: RMat44,
    inverse_transform: RMat44,
    bounds: &'a AABox,
    shapes: Vec<LeafShape>,
    early_out_fraction: f32,
}

impl CollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> for BodyCollector<'_> {
    no_context!();

    fn add_hit(&mut self, id: &BodyID) {
        // The lock stays until the shapes of this body are collected, as in C++
        let Some(lock) = self.bodies.read_for("Hair::update", *id) else { return };
        let body = lock.body();
        if !body.is_rigid_body() || body.is_sensor() {
            return;
        }
        // Calculate transform of this body relative to the hair instance
        let com = (self.inverse_transform * body.get_center_of_mass_transform()).to_mat44();
        let mut collector = LeafShapeCollector {
            transform: self.transform,
            body,
            shapes: &mut self.shapes,
            early_out_fraction: f32::MAX,
        };
        body.get_shape().collect_transformed_shapes(
            self.bounds,
            com.get_translation(),
            com.get_quaternion(),
            Vec3::replicate(1.0),
            SubShapeIDCreator::default(),
            &mut collector,
            ShapeFilterArg::default(),
        );
    }
}

struct LeafShapeCollector<'a> {
    transform: RMat44,
    body: BodyRef<'a>,
    shapes: &'a mut Vec<LeafShape>,
    early_out_fraction: f32,
}

impl CollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> for LeafShapeCollector<'_> {
    no_context!();

    fn add_hit(&mut self, hit: &TransformedShape) {
        // Only convex hulls are supported
        let Some(shape) = hit.shape.as_ref().filter(|shape| shape.as_convex_hull().is_some()) else { return };
        // The velocity of the shape at its center of mass
        let velocity = self.body.get_point_velocity(self.transform * hit.shape_position_com);
        self.shapes.push(LeafShape {
            transform: Mat44::rotation_translation(hit.shape_rotation, hit.shape_position_com.into()),
            scale: hit.get_shape_scale(),
            linear_velocity: self.transform.multiply_3x3_transposed(velocity),
            angular_velocity: self.transform.multiply_3x3_transposed(self.body.get_angular_velocity()),
            shape: shape.clone(),
        });
    }
}
