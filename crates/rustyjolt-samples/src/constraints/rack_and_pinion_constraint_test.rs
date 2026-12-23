// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

pub(super) const TOOTH_HEIGHT: f32 = 0.02;

/// A tooth of a gear or rack.
pub(super) fn tooth(half_width: f32) -> Arc<dyn ShapeSettings> {
    const THICKNESS_BOTTOM: f32 = 0.01;
    const THICKNESS_TOP: f32 = 0.005;
    let points = vec![
        Vec3::new(0.0, half_width, THICKNESS_BOTTOM),
        Vec3::new(0.0, -half_width, THICKNESS_BOTTOM),
        Vec3::new(0.0, half_width, -THICKNESS_BOTTOM),
        Vec3::new(0.0, -half_width, -THICKNESS_BOTTOM),
        Vec3::new(TOOTH_HEIGHT, -half_width, THICKNESS_TOP),
        Vec3::new(TOOTH_HEIGHT, half_width, THICKNESS_TOP),
        Vec3::new(TOOTH_HEIGHT, -half_width, -THICKNESS_TOP),
        Vec3::new(TOOTH_HEIGHT, half_width, -THICKNESS_TOP),
    ];
    Arc::new(ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None))
}

/// A gear: a cylinder with teeth around it, `offset` teeth further than the x axis.
pub(super) fn gear_shape(
    half_width: f32,
    radius: f32,
    num_teeth: i32,
    offset: f32,
    tooth: &Arc<dyn ShapeSettings>,
) -> Arc<StaticCompoundShapeSettings> {
    let cylinder = CylinderShapeSettings::new(half_width, radius, DEFAULT_CONVEX_RADIUS, None);
    let mut gear = StaticCompoundShapeSettings::default();
    gear.base.add_shape(Vec3::zero(), Quat::identity(), cylinder, 0);
    for i in 0..num_teeth {
        let rotation = Quat::rotation(Vec3::axis_y(), 2.0 * JPH_PI * (i as f32 + offset) / num_teeth as f32);
        gear.base.add_shape(rotation * Vec3::new(radius, 0.0, 0.0), rotation, tooth.clone(), 0);
    }
    Arc::new(gear)
}

/// A gear that moves a rack.
#[derive(Default)]
pub struct RackAndPinionConstraintTest;

impl Sample for RackAndPinionConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const GEAR_RADIUS: f32 = 0.5;
        const GEAR_HALF_WIDTH: f32 = 0.05;
        const GEAR_NUM_TEETH: i32 = 100;
        const RACK_LENGTH: f32 = 10.0;
        const RACK_HALF_HEIGHT: f32 = 0.1;
        const RACK_HALF_WIDTH: f32 = 0.05;
        const RACK_NUM_TEETH: i32 = (RACK_LENGTH * GEAR_NUM_TEETH as f32 / (2.0 * JPH_PI * GEAR_RADIUS)) as i32;

        // Create a tooth
        let tooth = tooth(GEAR_HALF_WIDTH);

        // Create gear
        let gear_settings = gear_shape(GEAR_HALF_WIDTH, GEAR_RADIUS, GEAR_NUM_TEETH, 0.0, &tooth);

        let gear_initial_p = RVec3::new(0.0, 2.0, 0.0);
        let gear_initial_r = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut gear =
            BodyCreationSettings::with_shape_settings(gear_settings, gear_initial_p, gear_initial_r, motion, layer);

        // Create rack
        let rack_box =
            BoxShapeSettings::new(Vec3::new(RACK_HALF_HEIGHT, RACK_HALF_WIDTH, 0.5 * RACK_LENGTH), 0.0, None);
        let mut rack_settings = StaticCompoundShapeSettings::default();
        rack_settings.base.add_shape(Vec3::zero(), Quat::identity(), rack_box, 0);
        for i in 0..RACK_NUM_TEETH {
            let z = -0.5 * RACK_LENGTH + (i as f32 + 0.5) * RACK_LENGTH / RACK_NUM_TEETH as f32;
            let position = Vec3::new(RACK_HALF_HEIGHT, 0.0, z);
            rack_settings.base.add_shape(position, Quat::identity(), tooth.clone(), 0);
        }

        let slider_initial_p = gear_initial_p - Vec3::new(0.0, GEAR_RADIUS + RACK_HALF_HEIGHT + TOOTH_HEIGHT, 0.0);
        let slider_initial_r = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI) * gear_initial_r;

        let mut rack = BodyCreationSettings::with_shape_settings(
            Arc::new(rack_settings),
            slider_initial_p,
            slider_initial_r,
            motion,
            layer,
        );

        // Disable collision between rack and gear (we want the rack and pinion constraint to take care of the relative
        // movement)
        let mut filter = GroupFilterTable::new(2);
        filter.disable_collision(0, 1);
        let filter = Arc::new(filter);
        gear.collision_group = group(&filter, 0, 0);
        rack.collision_group = group(&filter, 0, 1);

        let gear = bodies.create_and_add_body(&gear, EActivation::Activate)?;
        let rack = bodies.create_and_add_body(&rack, EActivation::Activate)?;

        // Create a hinge for the gear
        let mut hinge = HingeConstraintSettings::default();
        (hinge.point1, hinge.point2) = (gear_initial_p, gear_initial_p);
        (hinge.hinge_axis1, hinge.hinge_axis2) = (Vec3::axis_z(), Vec3::axis_z());
        (hinge.normal_axis1, hinge.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
        let hinge_constraint = add_constraint(context, &hinge, BodyID::INVALID, gear);

        // Create a slider for the rack
        let mut slider = SliderConstraintSettings::default();
        (slider.point1, slider.point2) = (gear_initial_p, gear_initial_p);
        (slider.slider_axis1, slider.slider_axis2) = (Vec3::axis_x(), Vec3::axis_x());
        (slider.normal_axis1, slider.normal_axis2) = (Vec3::axis_z(), Vec3::axis_z());
        slider.limits_min = -0.5 * RACK_LENGTH;
        slider.limits_max = 0.5 * RACK_LENGTH;
        let slider_constraint = add_constraint(context, &slider, BodyID::INVALID, rack);

        // Create rack and pinion constraint to constrain the two bodies
        let mut randp = RackAndPinionConstraintSettings {
            hinge_axis: hinge.hinge_axis1,
            slider_axis: slider.slider_axis2,
            ..Default::default()
        };
        randp.set_ratio(RACK_NUM_TEETH, RACK_LENGTH, GEAR_NUM_TEETH);
        let randp_constraint = add_constraint(context, &randp, gear, rack);
        let hinge_reference =
            context.system.with_constraint_as(hinge_constraint, |c: &mut HingeConstraint| c.get_reference());
        let slider_reference =
            context.system.with_constraint_as(slider_constraint, |c: &mut SliderConstraint| c.get_reference());
        context.system.with_constraint_as(randp_constraint, |c: &mut RackAndPinionConstraint| {
            c.set_constraints(hinge_reference, slider_reference);
        });

        // Give the gear a spin
        bodies.set_angular_velocity(gear, Vec3::new(0.0, 0.0, 6.0));
        Ok(())
    }
}
