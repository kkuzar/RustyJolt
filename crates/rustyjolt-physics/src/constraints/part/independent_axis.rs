// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Vec3, clamp, square};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// [`BodyRef::multiply_world_space_inverse_inertia_by_vector`] with the present rotation
#[inline(always)]
pub(super) fn multiply_inverse_inertia(body: BodyStep, v: Lanes) -> Lanes {
    multiply_inverse_inertia_with(body, &inertia_rotation(body), v)
}

/// The rotation from the space of the diagonal of the inertia to the world.
#[inline(always)]
pub(crate) fn inertia_rotation(body: BodyStep) -> Columns {
    let rotation = body.get_inertia().get_rotation().get_xyzw();
    Columns::rotation(body.get_rotation_lanes().multiply_quat(rotation.into()))
}

/// As [`multiply_inverse_inertia`], with the present [`inertia_rotation`].
#[inline(always)]
pub(super) fn multiply_inverse_inertia_with(body: BodyStep, rotation: &Columns, v: Lanes) -> Lanes {
    debug_assert!(body.is_dynamic());
    if body.get_allowed_dofs_unchecked().0 & 56 != 56 {
        return body.multiply_world_space_inverse_inertia_by_vector(body.get_rotation(), v.into()).into();
    }
    let [x, y, z] = rotation.0.map(Lanes::to_array);
    let transposed = Columns([0, 1, 2].map(|i| Lanes::new(x[i], y[i], z[i], 0.0)));
    rotation.multiply_3x3(Lanes::from(body.get_inertia().get_inverse_diagonal()) * transposed.multiply_3x3(v))
}

/// Links the movement of body 1 along `n1` to that of body 2 along `n2`. As in C++, a kinematic body counts with its mass.
#[derive(Clone, Debug, Default)]
pub struct IndependentAxisConstraintPart {
    /// `r1 x n1` and `ratio * r2 x n2`. As in C++, a static body keeps the old value.
    /// It is 0 at the start. C++ does not write it for a static body, but reads it when it solves the velocities.
    r_x_n: [Lanes; 2],
    /// The same multiplied with the inverse inertia.
    inv_i_r_x_n: [Lanes; 2],
    effective_mass: f32,
    total_lambda: f32,
}

impl IndependentAxisConstraintPart {
    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, n1: Vec3, n2: Vec3, ratio: f32, lambda: f32) -> bool {
        if lambda == 0.0 {
            return false;
        }
        velocities.add_linear(0, (velocities.bodies.inverse_mass[0] * lambda) * Lanes::from(n1));
        velocities.add_angular(0, self.inv_i_r_x_n[0] * lambda);
        velocities.add_linear(1, (ratio * velocities.bodies.inverse_mass[1] * lambda) * Lanes::from(n2));
        velocities.add_angular(1, self.inv_i_r_x_n[1] * lambda);
        true
    }

    /// Calculates what does not change in the velocity phase. A position is relative to the center of mass, and a normal is
    /// the direction of the force. As in C++, a kinematic body is an error, and release builds then use its mass.
    #[inline]
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        r1: Vec3,
        n1: Vec3,
        r2: Vec3,
        n2: Vec3,
        ratio: f32,
    ) {
        debug_assert!(n1.is_normalized(1.0e-4) && n2.is_normalized(1.0e-4));
        let r_x_n = [r1.cross(n1).into(), (ratio * r2.cross(n2)).into()];
        // K = J M^-1 J^T
        let mut inv_effective_mass = 0.0;
        for (i, body) in bodies.iter().enumerate() {
            if body.is_static() {
                continue;
            }
            self.r_x_n[i] = r_x_n[i];
            self.inv_i_r_x_n[i] = multiply_inverse_inertia(*body, r_x_n[i]);
            let inv_mass = body.get_inverse_mass_unchecked();
            let inv_mass = if i == 0 { inv_mass } else { square(ratio) * inv_mass };
            inv_effective_mass += inv_mass + self.inv_i_r_x_n[i].dot(r_x_n[i]);
        }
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
    pub fn warm_start(
        &mut self,
        velocities: &mut VelocityPair,
        n1: Vec3,
        n2: Vec3,
        ratio: f32,
        warm_start_impulse_ratio: f32,
    ) {
        self.total_lambda *= warm_start_impulse_ratio;
        self.apply_velocity_step(velocities, n1, n2, ratio, self.total_lambda);
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    #[inline(always)]
    pub fn solve_velocity_constraint(
        &mut self,
        velocities: &mut VelocityPair,
        n1: Vec3,
        n2: Vec3,
        ratio: f32,
        min_lambda: f32,
        max_lambda: f32,
    ) -> bool {
        // The velocity of a static body is 0
        let ([v1, v2], [w1, w2]) = (velocities.linear, velocities.angular);
        let jv =
            Lanes::from(n1).dot(v1) + self.r_x_n[0].dot(w1) + ratio * Lanes::from(n2).dot(v2) + self.r_x_n[1].dot(w2);
        let new_lambda = clamp(self.total_lambda + -self.effective_mass * jv, min_lambda, max_lambda);
        let lambda = new_lambda - self.total_lambda;
        self.total_lambda = new_lambda;
        self.apply_velocity_step(velocities, n1, n2, ratio, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(
        &self,
        bodies: &[BodyStep; 2],
        n1: Vec3,
        n2: Vec3,
        ratio: f32,
        c: f32,
        baumgarte: f32,
    ) -> bool {
        if c == 0.0 {
            return false;
        }
        let lambda = -self.effective_mass * baumgarte * c;
        for (i, (body, scaled_n)) in bodies.iter().zip([(lambda, n1), (lambda * ratio, n2)]).enumerate() {
            if body.is_dynamic() {
                body.add_position_step((scaled_n.0 * body.get_inverse_mass()) * scaled_n.1);
                body.add_rotation_step((lambda * self.inv_i_r_x_n[i]).into());
            }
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
