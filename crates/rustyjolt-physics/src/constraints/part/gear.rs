// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::independent_axis::multiply_inverse_inertia;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// Links the rotations of two bodies: `w1 = -ratio * w2`. Both bodies must be dynamic.
///
/// A body that is not dynamic is an error. Release builds then do not change it, but C++ does or reads a null pointer.
#[derive(Clone, Debug, Default)]
pub struct GearConstraintPart {
    /// The inverse inertia of body 1 multiplied with its axis.
    inv_i1_a: Lanes,
    /// The same for body 2, multiplied with the ratio.
    ratio_inv_i2_b: Lanes,
    effective_mass: f32,
    total_lambda: f32,
}

impl GearConstraintPart {
    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, lambda: f32) -> bool {
        if lambda == 0.0 {
            return false;
        }
        velocities.add_angular(0, lambda * self.inv_i1_a);
        velocities.add_angular(1, lambda * self.ratio_inv_i2_b);
        true
    }

    /// Calculates what does not change in the velocity phase. The axes are in world space.
    #[inline]
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        hinge_axis1: Vec3,
        hinge_axis2: Vec3,
        ratio: f32,
    ) {
        debug_assert!(hinge_axis1.is_normalized(1.0e-4) && hinge_axis2.is_normalized(1.0e-4));
        debug_assert!(bodies.iter().all(|body| body.is_dynamic()));
        let (hinge_axis1, hinge_axis2) = (Lanes::from(hinge_axis1), Lanes::from(hinge_axis2));
        let inv_i_axis = |body: BodyStep, axis| {
            if body.is_dynamic() { multiply_inverse_inertia(body, axis) } else { Lanes::zero() }
        };
        self.inv_i1_a = inv_i_axis(bodies[0], hinge_axis1);
        self.ratio_inv_i2_b = ratio * inv_i_axis(bodies[1], hinge_axis2);
        // K = J M^-1 J^T
        let inv_effective_mass =
            Lanes::from(hinge_axis1).dot(self.inv_i1_a) + Lanes::from(hinge_axis2).dot(self.ratio_inv_i2_b) * ratio;
        if inv_effective_mass < f32::MIN_POSITIVE {
            self.deactivate();
        } else {
            self.effective_mass = 1.0 / inv_effective_mass;
        }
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
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, warm_start_impulse_ratio: f32) {
        self.total_lambda *= warm_start_impulse_ratio;
        self.apply_velocity_step(velocities, self.total_lambda);
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    #[inline(always)]
    pub fn solve_velocity_constraint(
        &mut self,
        velocities: &mut VelocityPair,
        hinge_axis1: Vec3,
        hinge_axis2: Vec3,
        ratio: f32,
    ) -> bool {
        let [w1, w2] = velocities.angular;
        let jv = Lanes::from(hinge_axis1).dot(w1) + ratio * Lanes::from(hinge_axis2).dot(w2);
        let lambda = -self.effective_mass * jv;
        self.total_lambda += lambda;
        self.apply_velocity_step(velocities, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(&self, bodies: &[BodyStep; 2], c: f32, baumgarte: f32) -> bool {
        if c == 0.0 {
            return false;
        }
        let lambda = -self.effective_mass * baumgarte * c;
        if bodies[0].is_dynamic() {
            bodies[0].add_rotation_step((lambda * self.inv_i1_a).into());
        }
        if bodies[1].is_dynamic() {
            bodies[1].add_rotation_step((lambda * self.ratio_inv_i2_b).into());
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
