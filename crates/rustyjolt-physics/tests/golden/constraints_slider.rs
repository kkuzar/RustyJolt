// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Slider constraints. `oracle/src/ConstraintCase.h` explains a case.

use crate::constraints_hinge::*;
use crate::put;
use crate::vec3;
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};

impl Case for SliderConstraint {
    type Settings = SliderConstraintSettings;

    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self {
        Self::new(body1, body2, settings)
    }

    fn fill(i: &mut In, offset: f32, s: &mut Self::Settings) {
        let (space, [frame1, frame2]) = frames(i, offset);
        s.space = space;
        (s.point1, s.slider_axis1, s.normal_axis1) = frame1;
        (s.point2, s.slider_axis2, s.normal_axis2) = frame2;
        s.auto_detect_point = i.u32() != 0;
        (s.limits_min, s.limits_max) = limits(i, f32::MAX);
        s.limits_spring_settings = spring(i);
        if s.limits_min == s.limits_max {
            s.limits_spring_settings.frequency = 5.0;
        }
        s.max_friction_force = number_or_0(i);
        s.motor_settings = motor_settings(i);
    }

    fn change(&mut self, i: &mut In) {
        match i.u32() {
            0 => {
                let (min, max) = limits(i, f32::MAX);
                self.set_limits(min, max);
            }
            1 => self.set_limits_spring_settings(spring(i)),
            2 => self.set_max_friction_force(i.f32()),
            _ => *self.get_motor_settings_mut() = motor_settings(i),
        }
    }

    fn motor(&mut self, i: &mut In) {
        self.set_motor_state(motor_state(i));
        self.set_target_velocity(i.f32());
        self.set_target_position(i.f32());
    }

    fn result(&self, body1: BodyRef, body2: BodyRef, o: &mut Out) {
        let position = self.get_current_position(body1, body2);
        o.f32s(&[position, self.get_target_position(), self.get_limits_min(), self.get_limits_max()]);
        o.bool(self.has_limits());
        o.f32s(&self.get_total_lambda_position().0);
        o.f32(self.get_total_lambda_position_limits());
        put(o, self.get_total_lambda_rotation());
        o.f32(self.get_total_lambda_motor());
    }
}

/// A start at the maximum.
fn at_maximum(i: &mut In, o: &mut Out) {
    let settings = SliderConstraintSettings { limits_min: -1.0, limits_max: 0.0, ..Default::default() };
    let body = plain_body(Vec3::zero(), Vec3::new(i.f32(), 0.0, 0.0), EAllowedDOFs::ALL);
    with_constraint(&settings, [None, Some(body)], |c: &mut SliderConstraint, all, [world, body]| {
        c.setup_velocity_constraint(all, 1.0 / 60.0);
        o.bool(c.solve_velocity_constraint(all, 1.0 / 60.0));
        put(o, body.get_linear_velocity());
        c.result(*world, *body, o);
    });
}

/// The detected point between two bodies that only rotate.
fn no_mass(i: &mut In, o: &mut Out) {
    let settings = SliderConstraintSettings { auto_detect_point: true, ..Default::default() };
    let bodies = [(); 2].map(|()| Some(plain_body(vec3(i), Vec3::zero(), EAllowedDOFs(0b111000))));
    with_constraint(&settings, bodies, |c: &mut SliderConstraint, _, _| {
        put_mat44(o, c.get_constraint_to_body1_matrix());
        put_mat44(o, c.get_constraint_to_body2_matrix());
    });
}

#[test]
fn constraints_slider() {
    let golden = Golden::load("phys.constraints_slider");
    golden.check("solve", cases::<SliderConstraint>);
    golden.check("at_maximum", at_maximum);
    golden.check("no_mass", no_mass);
    golden
        .check("changed_body", |i, o| changed_body(i, o, |b1, b2| SliderConstraint::new(b1, b2, &Default::default())));
}
