// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use super::rack_and_pinion_constraint_test::{TOOTH_HEIGHT, gear_shape, tooth};
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A small gear and a large one.
#[derive(Default)]
pub struct GearConstraintTest;

impl Sample for GearConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const GEAR_HALF_WIDTH: f32 = 0.05;
        const GEAR1_RADIUS: f32 = 0.5;
        const GEAR1_NUM_TEETH: i32 = 100;
        const GEAR2_RADIUS: f32 = 2.0;
        const GEAR2_NUM_TEETH: i32 = (GEAR1_NUM_TEETH as f32 * GEAR2_RADIUS / GEAR1_RADIUS) as i32;

        // Create a tooth
        let tooth = tooth(GEAR_HALF_WIDTH);

        // Create gear 1
        let gear1_settings = gear_shape(GEAR_HALF_WIDTH, GEAR1_RADIUS, GEAR1_NUM_TEETH, 0.0, &tooth);

        let gear1_initial_p = RVec3::new(0.0, 3.0, 0.0);
        let gear1_initial_r = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut gear1 =
            BodyCreationSettings::with_shape_settings(gear1_settings, gear1_initial_p, gear1_initial_r, motion, layer);

        // Create gear 2
        let gear2_settings = gear_shape(GEAR_HALF_WIDTH, GEAR2_RADIUS, GEAR2_NUM_TEETH, 0.5, &tooth);

        let gear2_initial_p = gear1_initial_p + Vec3::new(GEAR1_RADIUS + GEAR2_RADIUS + TOOTH_HEIGHT, 0.0, 0.0);
        let gear2_initial_r = gear1_initial_r;
        let mut gear2 =
            BodyCreationSettings::with_shape_settings(gear2_settings, gear2_initial_p, gear2_initial_r, motion, layer);

        // Disable collision between gears
        let mut filter = GroupFilterTable::new(2);
        filter.disable_collision(0, 1);
        let filter = Arc::new(filter);
        gear1.collision_group = group(&filter, 0, 0);
        gear2.collision_group = group(&filter, 0, 1);

        let gear1 = bodies.create_and_add_body(&gear1, EActivation::Activate)?;
        let gear2 = bodies.create_and_add_body(&gear2, EActivation::Activate)?;

        // Create a hinge for each gear
        let hinge = |position| {
            let mut hinge = HingeConstraintSettings::default();
            (hinge.point1, hinge.point2) = (position, position);
            (hinge.hinge_axis1, hinge.hinge_axis2) = (Vec3::axis_z(), Vec3::axis_z());
            (hinge.normal_axis1, hinge.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
            hinge
        };
        let (hinge1, hinge2) = (hinge(gear1_initial_p), hinge(gear2_initial_p));
        let hinge1_constraint = add_constraint(context, &hinge1, BodyID::INVALID, gear1);
        let hinge2_constraint = add_constraint(context, &hinge2, BodyID::INVALID, gear2);

        // Create gear constraint to constrain the two bodies
        let mut gear = GearConstraintSettings {
            hinge_axis1: hinge1.hinge_axis1,
            hinge_axis2: hinge2.hinge_axis1,
            ..Default::default()
        };
        gear.set_ratio(GEAR1_NUM_TEETH, GEAR2_NUM_TEETH);
        let gear_constraint = add_constraint(context, &gear, gear1, gear2);
        let reference = |id| context.system.with_constraint_as(id, |c: &mut HingeConstraint| c.get_reference());
        let (reference1, reference2) = (reference(hinge1_constraint), reference(hinge2_constraint));
        context.system.with_constraint_as(gear_constraint, |c: &mut GearConstraint| {
            c.set_constraints(reference1, reference2);
        });

        // Give the gear a spin
        bodies.set_angular_velocity(gear2, Vec3::new(0.0, 0.0, 3.0));
        Ok(())
    }
}
