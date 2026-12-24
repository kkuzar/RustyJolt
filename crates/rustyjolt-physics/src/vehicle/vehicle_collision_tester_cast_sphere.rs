// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleCollisionTesterCastSphere`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::vehicle_collision_tester_ray::{ClosestWheelHit, solid_body};
use crate::*;
use rustyjolt_math::{RMat44, RVec3, Vec3, clamp, cos, std_max};

/// Tests a wheel with a sphere that moves along the suspension.
#[derive(Clone)]
pub struct VehicleCollisionTesterCastSphere {
    /// Which bodies it sees.
    pub filters: VehicleCollisionTesterFilters,
    /// Made once, so that a test does not allocate.
    sphere: Shape,
    radius: f32,
    up: Vec3,
    cos_max_slope_angle: f32,
}

impl VehicleCollisionTesterCastSphere {
    /// A sphere of `radius`, which can be 0, as in C++, and must not be negative or NaN. For `up` and `max_slope_angle` see
    /// [`VehicleCollisionTesterRay::new`].
    pub fn new(object_layer: ObjectLayer, radius: f32, up: Vec3, max_slope_angle: f32) -> Result<Self, ShapeError> {
        let filters = VehicleCollisionTesterFilters::new(object_layer);
        // C++ only asserts that the radius is more than 0, and a cast of a point is defined
        let sphere = if radius.to_bits() == 0 { SphereShape::empty() } else { SphereShape::new(radius, None)? }.into();
        Ok(Self { filters, sphere, radius, up, cos_max_slope_angle: cos(max_slope_angle) })
    }
}

impl VehicleCollisionTester for VehicleCollisionTesterCastSphere {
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
        let cast_length = settings.suspension_max_length + wheel_radius - self.radius;
        let shape_cast =
            RShapeCast::new(&self.sphere, Vec3::one(), RMat44::translation(origin), direction * cast_length);

        let mut collector = ClosestWheelHit::new::<CollisionCollectorTraitsCastShape>(|result: &ShapeCastResult| {
            let body = solid_body(context, result.base.body_id2)?;

            // Test that we're not hitting a vertical wall
            let normal = -result.base.penetration_axis.normalized();
            (normal.dot(self.up) > self.cos_max_slope_angle).then(|| WheelHit {
                body: body.get_id(),
                sub_shape: result.base.sub_shape_id2,
                position: origin + result.base.contact_point_on2,
                normal,
                suspension_length: std_max(0.0, cast_length * result.fraction + self.radius - wheel_radius),
            })
        });
        let cast_settings = ShapeCastSettings {
            use_shrunken_shape_and_convex_radius: true,
            return_deepest_point: true,
            ..Default::default()
        };
        self.filters.apply(context, vehicle, |broad_phase_layer, object_layers, body| {
            context.step.narrow_phase_query().cast_shape(
                &shape_cast,
                &cast_settings,
                origin,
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
            // Reproject the contact position with the plane of the contact: solve x = origin + fraction * direction and
            // (x - position) . normal = radius of the sphere for the fraction
            let oc_dot_n = Vec3::from(contact.position - origin).dot(contact.normal);
            let fraction = (self.radius + oc_dot_n) / d_dot_n;
            contact.position = origin + fraction * direction - self.radius * contact.normal;

            // The new suspension length, in the same way as the test calculates it
            let distance = fraction + self.radius - settings.radius;
            contact.suspension_length = clamp(distance, 0.0, settings.suspension_max_length);
        } else {
            // If the normal is pointing away we assume there's no collision anymore
            contact.suspension_length = settings.suspension_max_length;
        }
    }
}
