// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleCollisionTesterCastCylinder`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::vehicle_collision_tester_ray::{ClosestWheelHit, solid_body};
use crate::*;
use rustyjolt_math::{RVec3, Vec3, clamp, sign, square, std_min};
use std::cell::Cell;
use std::sync::Arc;

thread_local! {
    /// The cylinder of the last test of this thread, which the next test overwrites, so that it does not allocate.
    static CYLINDER: Cell<Option<Arc<CylinderShape>>> = const { Cell::new(None) };
}

/// Puts `value` in the cylinder of this thread and takes it.
fn take_cylinder(value: CylinderShape) -> Arc<CylinderShape> {
    if let Some(mut shape) = CYLINDER.take()
        && let Some(slot) = Arc::get_mut(&mut shape)
    {
        *slot = value;
        return shape;
    }
    Arc::new(value)
}

/// Tests a wheel with a cylinder of its size that moves along the suspension.
#[derive(Clone)]
pub struct VehicleCollisionTesterCastCylinder {
    /// Which bodies it sees.
    pub filters: VehicleCollisionTesterFilters,
    convex_radius_fraction: f32,
}

impl VehicleCollisionTesterCastCylinder {
    /// The convex radius of the cylinder is `convex_radius_fraction`, from 0 to 1, of the smaller of the radius and half
    /// the width of the wheel. C++ has 0.1 by default.
    pub fn new(object_layer: ObjectLayer, convex_radius_fraction: f32) -> Result<Self, ShapeError> {
        if !(0.0..=1.0).contains(&convex_radius_fraction) {
            return Err(ShapeError("Invalid convex radius fraction".into()));
        }
        Ok(Self { filters: VehicleCollisionTesterFilters::new(object_layer), convex_radius_fraction })
    }
}

impl VehicleCollisionTester for VehicleCollisionTesterCastCylinder {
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
        let max_suspension_length = settings.suspension_max_length;

        // Get the wheel transform given that the cylinder rotates around the Y axis
        let vehicle_body = context.step.body(vehicle.get_vehicle_body())?;
        let mut start = vehicle.get_wheel_world_transform(wheel_index, Vec3::axis_y(), Vec3::axis_x(), vehicle_body);
        start.set_translation(origin);

        // Construct a cylinder with the dimensions of the wheel
        let half_width = 0.5 * settings.width;
        let convex_radius = std_min(half_width, settings.radius) * self.convex_radius_fraction;
        let cylinder = CylinderShape::new(half_width, settings.radius, convex_radius, None).ok()?;
        let shape = Shape::from(take_cylinder(cylinder));
        let shape_cast = RShapeCast::new(&shape, Vec3::one(), start, direction * max_suspension_length);

        let mut collector = ClosestWheelHit::new::<CollisionCollectorTraitsCastShape>(|result: &ShapeCastResult| {
            let body = solid_body(context, result.base.body_id2)?;
            Some(WheelHit {
                body: body.get_id(),
                sub_shape: result.base.sub_shape_id2,
                position: origin + result.base.contact_point_on2,
                normal: -result.base.penetration_axis.normalized(),
                suspension_length: max_suspension_length * result.fraction,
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
        let hit = collector.hit;
        if let Shape::Cylinder(shape) = shape {
            CYLINDER.set(Some(shape));
        }
        hit
    }

    fn predict_contact_properties(
        &self,
        context: &StepListenerContext,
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
            // Wheel size
            let half_width = 0.5 * settings.width;
            let radius = settings.radius;

            // Get the inverse local space contact normal for a cylinder pointing along Y
            let Some(vehicle_body) = context.step.body(vehicle.get_vehicle_body()) else { return };
            let wheel_transform =
                vehicle.get_wheel_world_transform(wheel_index, Vec3::axis_y(), Vec3::axis_x(), vehicle_body);
            let inverse_local_normal = -wheel_transform.multiply_3x3_transposed(contact.normal);

            // Get the support point of this normal in local space of the cylinder
            // See CylinderShape::Cylinder::GetSupport
            let (x, y, z) = (inverse_local_normal.get_x(), inverse_local_normal.get_y(), inverse_local_normal.get_z());
            let o = (square(x) + square(z)).sqrt();
            let support_point = if o > 0.0 {
                Vec3::new((radius * x) / o, sign(y) * half_width, (radius * z) / o)
            } else {
                Vec3::new(0.0, sign(y) * half_width, 0.0)
            };

            // Rotate back to world space
            let support_point = wheel_transform.multiply_3x3(support_point);

            // Now we can use origin + support_point as the start of a ray of our suspension to the contact plane
            // as know that it is the first point on the wheel that will hit the plane
            let origin = origin + support_point;

            // Calculate contact position and suspension length, the is the same as VehicleCollisionTesterRay
            // but we don't need to take the radius into account anymore
            let oc = Vec3::from(contact.position - origin);
            contact.position = origin + oc.dot(contact.normal) / d_dot_n * direction;
            contact.suspension_length = clamp(oc.dot(direction), 0.0, settings.suspension_max_length);
        } else {
            // If the normal is pointing away we assume there's no collision anymore
            contact.suspension_length = settings.suspension_max_length;
        }
    }
}
