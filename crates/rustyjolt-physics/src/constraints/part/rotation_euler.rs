// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Mat44, Quat, Vec3, Vec4};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// Removes the 3 degrees of freedom of the rotation, with Euler angles.
#[derive(Clone, Debug, Default)]
pub struct RotationEulerConstraintPart {
    /// The inverse inertia in world space, 0 for a body that is not dynamic.
    inv_i: [Columns; 2],
    effective_mass: Columns,
    /// In C++ the last element of the effective mass.
    is_active: bool,
    total_lambda: Lanes,
}

impl RotationEulerConstraintPart {
    #[inline(always)]
    fn apply_velocity_step(&self, velocities: &mut VelocityPair, lambda: Lanes) -> bool {
        if lambda.is_zero() {
            return false;
        }
        velocities.sub_angular(0, self.inv_i[0].multiply_3x3(lambda));
        velocities.add_angular(1, self.inv_i[1].multiply_3x3(lambda));
        true
    }

    /// The inverse of the present rotation from body 1 to body 2.
    pub fn get_inv_initial_orientation(body1: BodyRef, body2: BodyRef) -> Quat {
        body2.get_rotation().conjugated() * body1.get_rotation()
    }

    /// The inverse of the rotation from body 1 to body 2 where the axes X and Y of both are equal.
    pub fn get_inv_initial_orientation_xy(axis_x1: Vec3, axis_y1: Vec3, axis_x2: Vec3, axis_y2: Vec3) -> Quat {
        if axis_x1 == axis_x2 && axis_y1 == axis_y2 {
            return Quat::identity();
        }
        // c is the rotation from the space of the constraint to that of a body: q2 c2 = q1 c1 <=> (q1^-1 q2)^-1 = c2 c1^-1
        let c = |x: Vec3, y: Vec3| {
            let columns = [x, y, x.cross(y)].map(|v| Vec4::from_vec3(v, 0.0));
            Mat44::new(columns[0], columns[1], columns[2], Vec4::new(0.0, 0.0, 0.0, 1.0)).get_quaternion()
        };
        c(axis_x2, axis_y2) * c(axis_x1, axis_y1).conjugated()
    }

    /// The same for the axes X and Z.
    pub fn get_inv_initial_orientation_xz(axis_x1: Vec3, axis_z1: Vec3, axis_x2: Vec3, axis_z2: Vec3) -> Quat {
        if axis_x1 == axis_x2 && axis_z1 == axis_z2 {
            return Quat::identity();
        }
        // c is the rotation from the space of the constraint to that of a body: q2 c2 = q1 c1 <=> (q1^-1 q2)^-1 = c2 c1^-1
        let c = |x: Vec3, z: Vec3| {
            let columns = [x, z.cross(x), z].map(|v| Vec4::from_vec3(v, 0.0));
            Mat44::new(columns[0], columns[1], columns[2], Vec4::new(0.0, 0.0, 0.0, 1.0)).get_quaternion()
        };
        c(axis_x2, axis_z2) * c(axis_x1, axis_z1).conjugated()
    }

    /// Calculates what does not change in the velocity phase.
    #[inline]
    pub fn calculate_constraint_properties(&mut self, bodies: &[BodyStep; 2], rotation1: Mat44, rotation2: Mat44) {
        self.calculate(&BodyFrame::pair(bodies, rotation1, rotation2));
    }

    #[inline(always)]
    pub(crate) fn calculate(&mut self, [body1, body2]: &[BodyFrame; 2]) {
        self.inv_i = [body1.inverse_inertia, body2.inverse_inertia];
        // K = J M^-1 J^T
        let mut inertia_sum = self.inv_i[0].plus(&self.inv_i[1]);
        let effective_mass = inertia_sum.try_inversed().or_else(|| {
            // The column of a locked axis is 0. Any other value is good, because the inverse inertia makes the impulse 0.
            for i in 0..3 {
                if inertia_sum.0[i].is_zero() {
                    inertia_sum.0[i] = Mat44::identity().get_column4(i).into();
                }
            }
            inertia_sum.try_inversed()
        });
        match effective_mass {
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
        let lambda = self.effective_mass.multiply_3x3(velocities.angular[0] - velocities.angular[1]);
        self.total_lambda += lambda;
        self.apply_velocity_step(velocities, lambda)
    }

    /// One iteration for the positions. Returns true when a body was moved.
    #[inline]
    pub fn solve_position_constraint(
        &self,
        bodies: &[BodyStep; 2],
        inv_initial_orientation: Quat,
        baumgarte: f32,
    ) -> bool {
        let [body1, body2] = bodies;
        // q2 = diff q1 r0. For a small angle, sin(x) = x.
        let diff = body2.get_rotation() * inv_initial_orientation * body1.get_rotation().conjugated();
        let error = 2.0 * diff.ensure_w_positive().get_xyz();
        if error == Vec3::zero() {
            return false;
        }
        let lambda = self.effective_mass.scaled(-baumgarte).multiply_3x3(Lanes::from(error));
        if body1.is_dynamic() {
            body1.sub_rotation_step(self.inv_i[0].multiply_3x3(lambda).into());
        }
        if body2.is_dynamic() {
            body2.add_rotation_step(self.inv_i[1].multiply_3x3(lambda).into());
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
