// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleCollisionTesterRay`, and what the three testers share.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_math::{RVec3, Vec3, clamp, cos, std_max};
use std::sync::Arc;

/// Which bodies a collision tester sees. C++ has these in the base class of the testers.
#[derive(Clone)]
pub struct VehicleCollisionTesterFilters {
    /// The layer of the wheel: the default filters of this layer apply where no filter is set.
    pub object_layer: ObjectLayer,
    /// Replaces the default broad phase layer filter.
    /// C++: `VehicleCollisionTester::SetBroadPhaseLayerFilter`.
    pub broad_phase_layer: Option<Arc<dyn BroadPhaseLayerFilter + Send + Sync>>,
    /// Replaces the default object layer filter.
    /// C++: `VehicleCollisionTester::SetObjectLayerFilter`.
    pub object_layers: Option<Arc<dyn ObjectLayerFilter + Send + Sync>>,
    /// Replaces the default, which ignores the vehicle body.
    /// C++: `VehicleCollisionTester::SetBodyFilter`.
    pub body: Option<Arc<dyn BodyFilter + Send + Sync>>,
}

impl VehicleCollisionTesterFilters {
    /// Only the default filters of the layer.
    pub(super) fn new(object_layer: ObjectLayer) -> Self {
        Self { object_layer, broad_phase_layer: None, object_layers: None, body: None }
    }

    /// Calls `query` with the filters that apply.
    pub(super) fn apply(
        &self,
        context: &StepListenerContext,
        vehicle: &Vehicle,
        query: impl FnOnce(&dyn BroadPhaseLayerFilter, &dyn ObjectLayerFilter, &dyn BodyFilter),
    ) {
        let default_broad_phase_layer = context.get_default_broad_phase_layer_filter(self.object_layer);
        let default_object_layers = context.get_default_layer_filter(self.object_layer);
        let default_body = IgnoreSingleBodyFilter(vehicle.get_vehicle_body());
        query(
            match &self.broad_phase_layer {
                Some(filter) => &**filter,
                None => &default_broad_phase_layer,
            },
            match &self.object_layers {
                Some(filter) => &**filter,
                None => &default_object_layers,
            },
            match &self.body {
                Some(filter) => &**filter,
                None => &default_body,
            },
        );
    }
}

/// Keeps the hit with the lowest early out fraction of those that `test` accepts. The first of equal hits stays.
pub(super) struct ClosestWheelHit<F> {
    /// The result.
    pub(super) hit: Option<WheelHit>,
    early_out_fraction: f32,
    context: Option<TransformedShape>,
    test: F,
}

impl<F> ClosestWheelHit<F> {
    pub(super) fn new<T: CollisionCollectorTraits>(test: F) -> Self {
        Self { hit: None, early_out_fraction: T::INITIAL_EARLY_OUT_FRACTION, context: None, test }
    }
}

impl<R, T, F> CollisionCollector<R, T> for ClosestWheelHit<F>
where
    R: CollisionResult,
    T: CollisionCollectorTraits,
    F: FnMut(&R) -> Option<WheelHit>,
{
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.map(|context| TransformedShape { shape: None, ..*context });
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn add_hit(&mut self, result: &R) {
        let early_out = result.get_early_out_fraction();
        if early_out < self.early_out_fraction
            && let Some(hit) = (self.test)(result)
        {
            self.early_out_fraction = early_out;
            self.hit = Some(hit);
        }
    }
}

/// The body of a hit, `None` for a sensor. All bodies are locked in a step.
pub(super) fn solid_body<'a>(context: &StepListenerContext<'a>, id: BodyID) -> Option<BodyRef<'a>> {
    context.step.body(id).filter(|body| !body.is_sensor())
}

/// Tests a wheel with a ray along the suspension.
#[derive(Clone)]
pub struct VehicleCollisionTesterRay {
    /// Which bodies it sees.
    pub filters: VehicleCollisionTesterFilters,
    up: Vec3,
    cos_max_slope_angle: f32,
}

impl VehicleCollisionTesterRay {
    /// `up` and `max_slope_angle` (rad) select the ground: steeper surfaces are walls. C++ has `Vec3::sAxisY()` and 80
    /// degrees by default.
    pub fn new(object_layer: ObjectLayer, up: Vec3, max_slope_angle: f32) -> Self {
        let filters = VehicleCollisionTesterFilters::new(object_layer);
        Self { filters, up, cos_max_slope_angle: cos(max_slope_angle) }
    }
}

impl VehicleCollisionTester for VehicleCollisionTesterRay {
    fn get_filters(&self) -> Option<&VehicleCollisionTesterFilters> {
        Some(&self.filters)
    }

    fn collide(
        &self,
        context: &StepListenerContext,
        vehicle: &Vehicle,
        wheel_index: u32,
        origin: RVec3,
        direction: Vec3,
    ) -> Option<WheelHit> {
        let settings = vehicle.get_wheels()[wheel_index as usize].get_settings().base();
        let wheel_radius = settings.radius;
        let ray_length = settings.suspension_max_length + wheel_radius;
        let ray = RRayCast { origin, direction: ray_length * direction };

        let mut collector = ClosestWheelHit::new::<CollisionCollectorTraitsCastRay>(|result: &RayCastResult| {
            let body = solid_body(context, result.body_id)?;

            // Test that we're not hitting a vertical wall
            let position = ray.get_point_on_ray(result.fraction);
            let normal = body.get_world_space_surface_normal(result.sub_shape_id2, position);
            (normal.dot(self.up) > self.cos_max_slope_angle).then(|| WheelHit {
                body: result.body_id,
                sub_shape: result.sub_shape_id2,
                position,
                normal,
                suspension_length: std_max(0.0, ray_length * result.fraction - wheel_radius),
            })
        });
        self.filters.apply(context, vehicle, |broad_phase_layer, object_layers, body| {
            context.step.narrow_phase_query().cast_ray_all(
                &ray,
                &RayCastSettings::default(),
                &mut collector,
                broad_phase_layer,
                object_layers,
                body,
                ShapeFilterArg::default(),
            );
        });
        collector.hit
    }

    fn predict_contact_properties(
        &self,
        _context: &StepListenerContext,
        vehicle: &Vehicle,
        wheel_index: u32,
        origin: RVec3,
        direction: Vec3,
        contact: &mut WheelHit,
    ) {
        // Recalculate the contact points assuming the contact point is on an infinite plane
        let settings = vehicle.get_wheels()[wheel_index as usize].get_settings().base();
        let d_dot_n = direction.dot(contact.normal);
        if d_dot_n < -1.0e-6 {
            // Reproject the contact position using the suspension ray and the plane of the contact
            contact.position = origin + Vec3::from(contact.position - origin).dot(contact.normal) / d_dot_n * direction;

            // The suspension length is the distance to the contact without the wheel radius
            let distance = Vec3::from(contact.position - origin).dot(direction) - settings.radius;
            contact.suspension_length = clamp(distance, 0.0, settings.suspension_max_length);
        } else {
            // If the normal is pointing away we assume there's no collision anymore
            contact.suspension_length = settings.suspension_max_length;
        }
    }
}
