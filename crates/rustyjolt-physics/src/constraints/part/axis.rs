// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::independent_axis::{inertia_rotation, multiply_inverse_inertia_with};
use crate::*;
use rustyjolt_math::{Vec3, clamp};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// Limits the movement along one axis.
#[derive(Clone, Debug, Default)]
pub struct AxisConstraintPart {
    /// `(r1 + u) x axis` and `r2 x axis`, not changed for a static body. A six DOF constraint can use the motor of an axis
    /// without a new setup, after its spring is off and all axes are fixed. If the body was not dynamic in the last setup, it
    /// gets the old values, as in C++. Without an old value this has 0; C++ reads memory that is not initialized.
    r_x_axis: [Lanes; 2],
    /// The same multiplied with the inverse inertia, changed only for a dynamic body.
    inv_i_r_x_axis: [Lanes; 2],
    effective_mass: f32,
    spring_part: SpringPart,
    total_lambda: f32,
}

impl AxisConstraintPart {
    #[inline]
    fn calculate(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r: [Vec3; 2],
        axis: Vec3,
        bias: f32,
        c: f32,
        spring_settings: Option<&SpringSettings>,
    ) {
        let rotations = bodies.map(|body| if body.is_dynamic() { inertia_rotation(body) } else { Columns::default() });
        self.calculate_with(delta_time, bodies, &rotations, r, axis, bias, c, spring_settings);
    }

    /// The function behind all those below. `rotations` has the [`inertia_rotation`] of the dynamic bodies: the wheels of a
    /// vehicle share that of the chassis.
    #[inline]
    pub(crate) fn calculate_with(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        rotations: &[Columns; 2],
        r: [Vec3; 2],
        axis: Vec3,
        bias: f32,
        c: f32,
        spring_settings: Option<&SpringSettings>,
    ) {
        debug_assert!(axis.is_normalized(1.0e-5));
        // K = J M^-1 J^T
        let mut inv_effective_mass = 0.0;
        for (i, body) in bodies.iter().enumerate() {
            if !body.is_static() {
                self.r_x_axis[i] = Lanes::from(r[i].cross(axis));
            }
            if body.is_dynamic() {
                let r_x_axis = self.r_x_axis[i];
                let inv_i_r_x_axis = multiply_inverse_inertia_with(*body, &rotations[i], r_x_axis);
                self.inv_i_r_x_axis[i] = inv_i_r_x_axis;
                inv_effective_mass += body.get_inverse_mass() + inv_i_r_x_axis.dot(r_x_axis);
            }
        }
        match self.spring_part.calculate_effective_mass(delta_time, inv_effective_mass, bias, c, spring_settings) {
            Some(effective_mass) => self.effective_mass = effective_mass,
            None => self.deactivate(),
        }
    }

    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, axis: Vec3, lambda: f32) -> bool {
        if lambda == 0.0 {
            return false;
        }
        let impulse = lambda * Lanes::from(axis);
        velocities.sub_linear(0, velocities.bodies.inverse_mass[0] * impulse);
        velocities.sub_angular(0, lambda * self.inv_i_r_x_axis[0]);
        velocities.add_linear(1, velocities.bodies.inverse_mass[1] * impulse);
        velocities.add_angular(1, lambda * self.inv_i_r_x_axis[1]);
        true
    }

    /// Calculates what does not change in the velocity phase. `bias` is 0 or, for a motor, the negative target velocity.
    #[inline]
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
    ) {
        self.calculate(0.0, bodies, [r1_plus_u, r2], axis, bias, 0.0, None);
    }

    /// As [`calculate_constraint_properties`](Self::calculate_constraint_properties), with a spring. `c` is the value of the
    /// constraint equation.
    pub fn calculate_constraint_properties_with_frequency_and_damping(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        frequency: f32,
        damping: f32,
    ) {
        let spring_settings = SpringSettings::new(ESpringMode::FrequencyAndDamping, frequency, damping);
        self.calculate(
            delta_time,
            bodies,
            [r1_plus_u, r2],
            axis,
            bias,
            c,
            Some(&spring_settings).filter(|s| s.has_stiffness()),
        );
    }

    /// As the function above, with another definition of the spring.
    pub fn calculate_constraint_properties_with_stiffness_and_damping(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        stiffness: f32,
        damping: f32,
    ) {
        let spring_settings = SpringSettings::new(ESpringMode::StiffnessAndDamping, stiffness, damping);
        self.calculate(
            delta_time,
            bodies,
            [r1_plus_u, r2],
            axis,
            bias,
            c,
            Some(&spring_settings).filter(|s| s.has_stiffness_or_damping()),
        );
    }

    /// As the function above, for a limit: it is hard without stiffness.
    pub fn calculate_constraint_properties_with_settings_for_limit(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        spring_settings: &SpringSettings,
    ) {
        self.calculate(
            delta_time,
            bodies,
            [r1_plus_u, r2],
            axis,
            bias,
            c,
            Some(spring_settings).filter(|s| s.has_stiffness()),
        );
    }

    /// As the function above, for a motor: the spring must have stiffness or damping.
    pub fn calculate_constraint_properties_with_settings_for_motor(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        spring_settings: &SpringSettings,
    ) {
        debug_assert!(spring_settings.has_stiffness_or_damping());
        self.calculate(delta_time, bodies, [r1_plus_u, r2], axis, bias, c, Some(spring_settings));
    }

    /// Forgets the impulse and does nothing until the properties are calculated again.
    #[inline]
    pub fn deactivate(&mut self) {
        self.effective_mass = 0.0;
        self.total_lambda = 0.0;
    }

    /// If the constraint part does something.
    #[inline]
    pub fn is_active(&self) -> bool {
        self.effective_mass != 0.0
    }

    /// Applies the impulse of the last step.
    #[inline(always)]
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, axis: Vec3, warm_start_impulse_ratio: f32) {
        self.total_lambda *= warm_start_impulse_ratio;
        self.apply_velocity_step(velocities, axis, self.total_lambda);
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    #[inline(always)]
    pub fn solve_velocity_constraint(
        &mut self,
        velocities: &mut VelocityPair,
        axis: Vec3,
        min_lambda: f32,
        max_lambda: f32,
    ) -> bool {
        // The velocity of a static body is 0. C++ has a formula without it, with the same bits.
        let ([v1, v2], [w1, w2]) = (velocities.linear, velocities.angular);
        let jv = (Lanes::from(axis) * (v1 - v2) - self.r_x_axis[1] * w2 + self.r_x_axis[0] * w1).sum();
        let lambda = self.effective_mass * (jv - self.spring_part.get_bias(self.total_lambda));
        let new_lambda = clamp(self.total_lambda + lambda, min_lambda, max_lambda);
        let lambda = new_lambda - self.total_lambda;
        self.total_lambda = new_lambda;
        self.apply_velocity_step(velocities, axis, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(&self, bodies: &[BodyStep; 2], axis: Vec3, c: f32, baumgarte: f32) -> bool {
        // The bias corrects a soft constraint
        if c == 0.0 || self.spring_part.is_active() {
            return false;
        }
        let lambda = -self.effective_mass * baumgarte * c;
        let impulse = lambda * axis;
        if bodies[0].is_dynamic() {
            bodies[0].sub_position_step(bodies[0].get_inverse_mass() * impulse);
            bodies[0].sub_rotation_step((lambda * self.inv_i_r_x_axis[0]).into());
        }
        if bodies[1].is_dynamic() {
            bodies[1].add_position_step(bodies[1].get_inverse_mass() * impulse);
            bodies[1].add_rotation_step((lambda * self.inv_i_r_x_axis[1]).into());
        }
        true
    }

    /// The impulse of the last step, for the direction of the constraint.
    #[inline]
    pub fn get_total_lambda(&self) -> f32 {
        self.total_lambda
    }

    /// Saves the impulse.
    pub fn save_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.total_lambda.save_binary_state(stream)
    }

    /// Restores what [`save_state`](Self::save_state) saved.
    pub fn restore_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.total_lambda.restore_binary_state(stream)
    }
}
