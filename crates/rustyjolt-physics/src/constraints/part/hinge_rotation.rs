// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Mat44, Matrix, Vec3, Vector};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// Removes 2 degrees of freedom of the rotation, so that only a rotation around the hinge axis is possible.
#[derive(Clone, Debug, Default)]
pub struct HingeRotationConstraintPart {
    a1: Vec3,
    b2: Vec3,
    c2: Vec3,
    /// The inverse inertia in world space, 0 for a body that is not dynamic.
    inv_i: [Columns; 2],
    b2_x_a1: Vec3,
    c2_x_a1: Vec3,
    effective_mass: Matrix<2, 2>,
    total_lambda: Vector<2>,
}

impl HingeRotationConstraintPart {
    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, lambda: Vector<2>) -> bool {
        if lambda.is_zero() {
            return false;
        }
        let impulse = self.b2_x_a1 * lambda[0] + self.c2_x_a1 * lambda[1];
        velocities.sub_angular(0, self.inv_i[0].multiply_3x3(impulse));
        velocities.add_angular(1, self.inv_i[1].multiply_3x3(impulse));
        true
    }

    /// Calculates what does not change in the velocity phase. The axes are in world space.
    #[inline]
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        rotation1: Mat44,
        hinge_axis1: Vec3,
        rotation2: Mat44,
        hinge_axis2: Vec3,
    ) {
        debug_assert!(hinge_axis1.is_normalized(1.0e-5) && hinge_axis2.is_normalized(1.0e-5));
        let (a1, mut a2) = (hinge_axis1, hinge_axis2);
        let dot = a1.dot(a2);
        if dot <= 1.0e-3 {
            // More than 90 degrees apart: use an axis in the plane of both that is a little less than 90 degrees from a1
            let mut perp = a2 - dot * a1;
            if perp.length_sq() < 1.0e-6 {
                perp = a1.get_normalized_perpendicular();
            }
            a2 = (0.99 * perp.normalized() + 0.01 * a1).normalized();
        }
        self.a1 = a1;
        self.b2 = a2.get_normalized_perpendicular();
        self.c2 = a2.cross(self.b2);
        self.b2_x_a1 = self.b2.cross(a1);
        self.c2_x_a1 = self.c2.cross(a1);
        let inv_i = [inverse_inertia_or_zero(bodies[0], rotation1), inverse_inertia_or_zero(bodies[1], rotation2)];
        self.inv_i = inv_i.map(Columns::from);
        // K = J M^-1 J^T
        let summed_inv_inertia = inv_i[0] + inv_i[1];
        let b = summed_inv_inertia.multiply_3x3(self.b2_x_a1);
        let c = summed_inv_inertia.multiply_3x3(self.c2_x_a1);
        let column = |v: Vec3| Vector([self.b2_x_a1.dot(v), self.c2_x_a1.dot(v)]);
        let inv_effective_mass = Matrix([column(b), column(c)]);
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

    /// Applies the impulse of the last step.
    #[inline(always)]
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, warm_start_impulse_ratio: f32) {
        self.total_lambda *= warm_start_impulse_ratio;
        self.apply_velocity_step(velocities, self.total_lambda);
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    #[inline(always)]
    pub fn solve_velocity_constraint(&mut self, velocities: &mut VelocityPair) -> bool {
        let delta_ang = velocities.angular[0] - velocities.angular[1];
        let lambda = self.effective_mass * Vector([self.b2_x_a1.dot(delta_ang), self.c2_x_a1.dot(delta_ang)]);
        self.total_lambda += lambda;
        self.apply_velocity_step(velocities, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(&self, bodies: &[BodyStep; 2], baumgarte: f32) -> bool {
        // The axis of body 1 must be perpendicular to b2 and c2, which are perpendicular to the axis of body 2
        let c = Vector([self.a1.dot(self.b2), self.a1.dot(self.c2)]);
        if c.is_zero() {
            return false;
        }
        let Vector([l1, l2]) = -baumgarte * (self.effective_mass * c);
        let impulse = self.b2_x_a1 * l1 + self.c2_x_a1 * l2;
        if bodies[0].is_dynamic() {
            bodies[0].sub_rotation_step(self.inv_i[0].multiply_3x3(impulse));
        }
        if bodies[1].is_dynamic() {
            bodies[1].add_rotation_step(self.inv_i[1].multiply_3x3(impulse));
        }
        true
    }

    /// The two impulses of the last step.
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
