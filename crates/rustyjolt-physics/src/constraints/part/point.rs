// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// Removes the 3 degrees of freedom of the translation.
#[derive(Clone, Debug, Default)]
pub struct PointConstraintPart {
    /// From the centers of mass to the point, in world space.
    r: [Lanes; 2],
    /// The inverse inertia multiplied with the matrix of `r x`, only for a dynamic body.
    inv_i_r_x: [Columns; 2],
    effective_mass: Columns,
    /// In C++ the last element of the effective mass.
    is_active: bool,
    total_lambda: Lanes,
}

impl PointConstraintPart {
    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, lambda: Lanes) -> bool {
        if lambda.is_zero() {
            return false;
        }
        velocities.sub_linear(0, velocities.bodies.inverse_mass[0] * lambda);
        velocities.sub_angular(0, self.inv_i_r_x[0].transform(lambda));
        velocities.add_linear(1, velocities.bodies.inverse_mass[1] * lambda);
        velocities.add_angular(1, self.inv_i_r_x[1].transform(lambda));
        true
    }

    /// `r_x I^-1 r_x^T` for one body.
    #[inline(always)]
    fn add_body(&mut self, i: usize, inv_i: &Columns) -> Columns {
        let r_x = Columns::cross_product(self.r[i]);
        self.inv_i_r_x[i] = inv_i.multiply(&r_x);
        r_x.multiply(inv_i).multiply_right_transposed(&r_x)
    }

    /// Calculates what does not change in the velocity phase. `r1` and `r2` go from the centers of mass to the point, in the
    /// local space of the bodies.
    #[inline]
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        rotation1: Mat44,
        r1: Vec3,
        rotation2: Mat44,
        r2: Vec3,
    ) {
        self.calculate(&BodyFrame::pair(bodies, rotation1, rotation2), [r1, r2]);
    }

    #[inline(always)]
    pub(crate) fn calculate(&mut self, bodies: &[BodyFrame; 2], [r1, r2]: [Vec3; 2]) {
        self.r = [bodies[0].rotation.multiply_3x3(Lanes::from(r1)), bodies[1].rotation.multiply_3x3(Lanes::from(r2))];
        // K = J M^-1 J^T
        let mut summed_inv_mass = 0.0;
        let mut inv_effective_mass = Columns::default();
        if bodies[0].is_dynamic {
            summed_inv_mass = bodies[0].inverse_mass;
            inv_effective_mass = self.add_body(0, &bodies[0].inverse_inertia);
        }
        if bodies[1].is_dynamic {
            summed_inv_mass += bodies[1].inverse_mass;
            inv_effective_mass = inv_effective_mass.plus(&self.add_body(1, &bodies[1].inverse_inertia));
        }
        match inv_effective_mass.plus(&Mat44::scale_uniform(summed_inv_mass).into()).try_inversed() {
            Some(effective_mass) => (self.effective_mass, self.is_active) = (effective_mass, true),
            None => self.deactivate(),
        }
    }

    /// Forgets the impulse and does nothing until the properties are calculated again.
    #[inline]
    pub fn deactivate(&mut self) {
        self.effective_mass = Columns::default();
        self.is_active = false;
        self.total_lambda = Lanes::zero();
    }

    /// If the constraint part does something.
    #[inline]
    pub fn is_active(&self) -> bool {
        self.is_active
    }

    /// Applies the impulse of the last step.
    #[inline(always)]
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, warm_start_impulse_ratio: f32) {
        self.total_lambda *= warm_start_impulse_ratio;
        self.apply_velocity_step(velocities, self.total_lambda);
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    #[inline(always)]
    pub fn solve_velocity_constraint(&mut self, velocities: &mut VelocityPair) -> bool {
        let ([v1, v2], [w1, w2]) = (velocities.linear, velocities.angular);
        let lambda =
            self.effective_mass.transform(v1 - self.r[0].cross_without_w(w1) - v2 + self.r[1].cross_without_w(w2));
        self.total_lambda += lambda;
        self.apply_velocity_step(velocities, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(&self, bodies: &[BodyStep; 2], baumgarte: f32) -> bool {
        let [body1, body2] = bodies;
        let separation = Vec3::from(body2.get_center_of_mass_position() - body1.get_center_of_mass_position())
            + self.r[1].into()
            - self.r[0].into();
        if separation == Vec3::zero() {
            return false;
        }
        // The matrix first: C++ multiplies it with -baumgarte. Its translation is then -0, which changes nothing.
        let lambda = self.effective_mass.scaled(-baumgarte).multiply_3x3(Lanes::from(separation));
        if body1.is_dynamic() {
            body1.sub_position_step((body1.get_inverse_mass() * lambda).into());
            body1.sub_rotation_step(self.inv_i_r_x[0].transform(lambda).into());
        }
        if body2.is_dynamic() {
            body2.add_position_step((body2.get_inverse_mass() * lambda).into());
            body2.add_rotation_step(self.inv_i_r_x[1].transform(lambda).into());
        }
        true
    }

    /// The impulse of the last step, for the direction of the constraint.
    #[inline]
    pub fn get_total_lambda(&self) -> Vec3 {
        self.total_lambda.into()
    }

    /// Saves the impulse.
    pub fn save_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.get_total_lambda().save_binary_state(stream)
    }

    /// Restores what [`save_state`](Self::save_state) saved.
    pub fn restore_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut lambda = self.get_total_lambda();
        lambda.restore_binary_state(stream)?;
        self.total_lambda = Lanes::from(lambda);
        Ok(())
    }
}
