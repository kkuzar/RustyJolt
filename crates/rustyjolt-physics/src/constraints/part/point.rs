// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// The 3x3 part of a matrix for the solver. LLVM keeps `Vec3` in one register, but it splits the product of a `Mat44`,
/// where W is not Z.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Columns([Vec3; 3]);

impl From<Mat44> for Columns {
    #[inline(always)]
    fn from(m: Mat44) -> Self {
        Self([m.get_column3(0), m.get_column3(1), m.get_column3(2)])
    }
}

impl Columns {
    /// `Mat44 * f32`
    #[inline(always)]
    pub(crate) fn scaled(&self, v: f32) -> Self {
        Self(self.0.map(|c| c * v))
    }

    /// [`Mat44::multiply_3x3`]
    #[inline(always)]
    pub(crate) fn multiply_3x3(&self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.0;
        x * v.get_x() + y * v.get_y() + z * v.get_z()
    }

    /// `Mat44 * Vec3` without a translation, which changes -0 to 0.
    #[inline(always)]
    pub(crate) fn transform(&self, v: Vec3) -> Vec3 {
        self.multiply_3x3(v) + Vec3::zero()
    }
}

/// The inverse inertia in world space, 0 for a body that is not dynamic.
#[inline(always)]
pub(crate) fn inverse_inertia_or_zero(body: BodyStep, rotation: Mat44) -> Mat44 {
    if body.is_dynamic() { body.get_inverse_inertia_for_rotation(rotation) } else { Mat44::zero() }
}

/// Removes the 3 degrees of freedom of the translation.
#[derive(Clone, Debug, Default)]
pub struct PointConstraintPart {
    /// From the centers of mass to the point, in world space.
    r: [Vec3; 2],
    /// The inverse inertia multiplied with the matrix of `r x`, only for a dynamic body.
    inv_i_r_x: [Columns; 2],
    effective_mass: Columns,
    /// In C++ the last element of the effective mass.
    is_active: bool,
    total_lambda: Vec3,
}

impl PointConstraintPart {
    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, lambda: Vec3) -> bool {
        if lambda == Vec3::zero() {
            return false;
        }
        velocities.sub_linear(0, velocities.inverse_mass[0] * lambda);
        velocities.sub_angular(0, self.inv_i_r_x[0].transform(lambda));
        velocities.add_linear(1, velocities.inverse_mass[1] * lambda);
        velocities.add_angular(1, self.inv_i_r_x[1].transform(lambda));
        true
    }

    /// `r_x I^-1 r_x^T` for one body.
    #[inline(always)]
    fn add_body(&mut self, i: usize, inv_i: Mat44) -> Mat44 {
        let r_x = Mat44::cross_product(self.r[i]);
        self.inv_i_r_x[i] = inv_i.multiply_3x3_mat(r_x).into();
        r_x.multiply_3x3_mat(inv_i).multiply_3x3_right_transposed(r_x)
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
        self.r = [rotation1.multiply_3x3(r1), rotation2.multiply_3x3(r2)];
        // K = J M^-1 J^T
        let mut summed_inv_mass = 0.0;
        let mut inv_effective_mass = Mat44::zero();
        if bodies[0].is_dynamic() {
            summed_inv_mass = bodies[0].get_inverse_mass();
            inv_effective_mass = self.add_body(0, bodies[0].get_inverse_inertia_for_rotation(rotation1));
        }
        if bodies[1].is_dynamic() {
            summed_inv_mass += bodies[1].get_inverse_mass();
            inv_effective_mass += self.add_body(1, bodies[1].get_inverse_inertia_for_rotation(rotation2));
        }
        inv_effective_mass += Mat44::scale_uniform(summed_inv_mass);
        match inv_effective_mass.try_inversed_3x3() {
            Some(effective_mass) => (self.effective_mass, self.is_active) = (effective_mass.into(), true),
            None => self.deactivate(),
        }
    }

    /// Forgets the impulse and does nothing until the properties are calculated again.
    #[inline]
    pub fn deactivate(&mut self) {
        self.effective_mass = Columns::default();
        self.is_active = false;
        self.total_lambda = Vec3::zero();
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
        let lambda = self.effective_mass.transform(v1 - self.r[0].cross(w1) - v2 + self.r[1].cross(w2));
        self.total_lambda += lambda;
        self.apply_velocity_step(velocities, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(&self, bodies: &[BodyStep; 2], baumgarte: f32) -> bool {
        let [body1, body2] = bodies;
        let separation = Vec3::from(body2.get_center_of_mass_position() - body1.get_center_of_mass_position())
            + self.r[1]
            - self.r[0];
        if separation == Vec3::zero() {
            return false;
        }
        // The matrix first: C++ multiplies it with -baumgarte. Its translation is then -0, which changes nothing.
        let lambda = self.effective_mass.scaled(-baumgarte).multiply_3x3(separation);
        if body1.is_dynamic() {
            body1.sub_position_step(body1.get_inverse_mass() * lambda);
            body1.sub_rotation_step(self.inv_i_r_x[0].transform(lambda));
        }
        if body2.is_dynamic() {
            body2.add_position_step(body2.get_inverse_mass() * lambda);
            body2.add_rotation_step(self.inv_i_r_x[1].transform(lambda));
        }
        true
    }

    /// The impulse of the last step, for the direction of the constraint.
    #[inline]
    pub fn get_total_lambda(&self) -> Vec3 {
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
