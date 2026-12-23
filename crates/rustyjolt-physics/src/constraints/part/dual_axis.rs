// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Mat44, Matrix, Vec3, Vector};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// Removes 2 degrees of freedom of the translation, so that only a movement perpendicular to `n1` and `n2` is possible.
#[derive(Clone, Debug, Default)]
pub struct DualAxisConstraintPart {
    /// `(r1 + u) x n1` and `(r1 + u) x n2`, then the same with `r2`.
    r_x_n: [[Lanes; 2]; 2],
    /// The same multiplied with the inverse inertia, only for a dynamic body.
    inv_i_r_x_n: [[Lanes; 2]; 2],
    effective_mass: Matrix<2, 2>,
    total_lambda: Vector<2>,
}

impl DualAxisConstraintPart {
    /// The linear impulse, and the changes of the angular velocities.
    #[inline(always)]
    fn impulses(&self, n1: Vec3, n2: Vec3, Vector([l1, l2]): Vector<2>) -> (Lanes, [Lanes; 2]) {
        (Lanes::from(n1) * l1 + Lanes::from(n2) * l2, self.inv_i_r_x_n.map(|[a, b]| a * l1 + b * l2))
    }

    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, n1: Vec3, n2: Vec3, lambda: Vector<2>) -> bool {
        if lambda.is_zero() {
            return false;
        }
        let (impulse, [angular1, angular2]) = self.impulses(n1, n2, lambda);
        velocities.sub_linear(0, velocities.bodies.inverse_mass[0] * impulse);
        velocities.sub_angular(0, angular1);
        velocities.add_linear(1, velocities.bodies.inverse_mass[1] * impulse);
        velocities.add_angular(1, angular2);
        true
    }

    /// Calculates what does not change in the velocity phase.
    #[inline]
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        rotation1: Mat44,
        r1_plus_u: Vec3,
        rotation2: Mat44,
        r2: Vec3,
        n1: Vec3,
        n2: Vec3,
    ) {
        self.calculate(&BodyFrame::pair(bodies, rotation1, rotation2), [r1_plus_u, r2], n1, n2);
    }

    #[inline(always)]
    pub(crate) fn calculate(&mut self, bodies: &[BodyFrame; 2], r: [Vec3; 2], n1: Vec3, n2: Vec3) {
        debug_assert!(n1.is_normalized(1.0e-5) && n2.is_normalized(1.0e-5));
        self.r_x_n = r.map(|r| [Lanes::from(r.cross(n1)), Lanes::from(r.cross(n2))]);
        // K = J M^-1 J^T
        let mut inv_effective_mass = Matrix::<2, 2>::zero();
        for (i, body) in bodies.iter().enumerate() {
            if !body.is_dynamic {
                continue;
            }
            let inv_mass = body.inverse_mass;
            let r_x_n = self.r_x_n[i];
            let inv_i_r_x_n = r_x_n.map(|v| body.inverse_inertia.multiply_3x3(v));
            self.inv_i_r_x_n[i] = inv_i_r_x_n;
            inv_effective_mass[(0, 0)] += inv_mass + r_x_n[0].dot(inv_i_r_x_n[0]);
            inv_effective_mass[(0, 1)] += r_x_n[0].dot(inv_i_r_x_n[1]);
            inv_effective_mass[(1, 0)] += r_x_n[1].dot(inv_i_r_x_n[0]);
            inv_effective_mass[(1, 1)] += inv_mass + r_x_n[1].dot(inv_i_r_x_n[1]);
        }
        if !self.effective_mass.set_inversed(&inv_effective_mass) {
            self.deactivate();
        }
    }

    /// Forgets the impulse and does nothing until the properties are calculated again.
    #[inline]
    pub fn deactivate(&mut self) {
        self.effective_mass.set_zero();
        self.total_lambda.set_zero();
    }

    /// If the constraint part does something.
    #[inline]
    pub fn is_active(&self) -> bool {
        !self.effective_mass.is_zero()
    }

    /// Applies the impulse of the last step.
    #[inline(always)]
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, n1: Vec3, n2: Vec3, warm_start_impulse_ratio: f32) {
        self.total_lambda *= warm_start_impulse_ratio;
        self.apply_velocity_step(velocities, n1, n2, self.total_lambda);
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    #[inline(always)]
    pub fn solve_velocity_constraint(&mut self, velocities: &mut VelocityPair, n1: Vec3, n2: Vec3) -> bool {
        let delta_lin = velocities.linear[0] - velocities.linear[1];
        let [w1, w2] = velocities.angular;
        let jv =
            |i: usize, n: Vec3| Lanes::from(n).dot(delta_lin) + self.r_x_n[0][i].dot(w1) - self.r_x_n[1][i].dot(w2);
        let lambda = self.effective_mass * Vector([jv(0, n1), jv(1, n2)]);
        self.total_lambda += lambda;
        self.apply_velocity_step(velocities, n1, n2, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(
        &self,
        bodies: &[BodyStep; 2],
        u: Vec3,
        n1: Vec3,
        n2: Vec3,
        baumgarte: f32,
    ) -> bool {
        let c = Vector([u.dot(n1), u.dot(n2)]);
        if c.is_zero() {
            return false;
        }
        let lambda = -baumgarte * (self.effective_mass * c);
        let (impulse, [angular1, angular2]) = self.impulses(n1, n2, lambda);
        if bodies[0].is_dynamic() {
            bodies[0].sub_position_step(bodies[0].get_inverse_mass() * Vec3::from(impulse));
            bodies[0].sub_rotation_step(angular1.into());
        }
        if bodies[1].is_dynamic() {
            bodies[1].add_position_step(bodies[1].get_inverse_mass() * Vec3::from(impulse));
            bodies[1].add_rotation_step(angular2.into());
        }
        true
    }

    /// Changes the impulse for the next warm start.
    pub fn set_total_lambda(&mut self, lambda: Vector<2>) {
        self.total_lambda = lambda;
    }

    /// The impulses of the last step along `n1` and `n2`.
    #[inline]
    pub fn get_total_lambda(&self) -> Vector<2> {
        self.total_lambda
    }

    /// Saves the impulse.
    pub fn save_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.total_lambda.0.save_binary_state(stream)
    }

    /// Restores what [`save_state`](Self::save_state) saved.
    pub fn restore_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.total_lambda.0.restore_binary_state(stream)
    }
}
