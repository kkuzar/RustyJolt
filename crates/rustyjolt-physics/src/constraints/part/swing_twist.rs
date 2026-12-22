// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_geometry::Ellipse;
use rustyjolt_math::{Float2, Mat44, Quat, Vec3, Vec4, degrees_to_radians, square, std_max};
use rustyjolt_stream::StreamIn;
use std::f32::consts::PI;
use std::io::{Result, Write};

/// What the limits of one axis allow.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum AxisState {
    #[default]
    Limited,
    Locked,
    Free,
}

/// The limits of the rotation around one axis: the sine and cosine of the half angles, minimum and maximum.
#[derive(Clone, Copy, Debug, Default)]
struct AxisLimits {
    state: AxisState,
    sin: [f32; 2],
    cos: [f32; 2],
}

impl AxisLimits {
    /// `sin` and `cos` are those of the half angles.
    fn new(min_angle: f32, max_angle: f32, sin: [f32; 2], cos: [f32; 2]) -> Self {
        const LOCKED_ANGLE: f32 = degrees_to_radians(0.5);
        const FREE_ANGLE: f32 = degrees_to_radians(179.5);
        debug_assert!(min_angle <= max_angle);
        if min_angle > -LOCKED_ANGLE && max_angle < LOCKED_ANGLE {
            Self { state: AxisState::Locked, sin: [0.0; 2], cos: [1.0; 2] }
        } else if min_angle < -FREE_ANGLE && max_angle > FREE_ANGLE {
            Self { state: AxisState::Free, sin: [-1.0, 1.0], cos: [0.0; 2] }
        } else {
            Self { state: AxisState::Limited, sin, cos }
        }
    }

    /// The nearest limit, 0 for the minimum and 1 for the maximum, when `sin`, the sine of a half angle, is outside.
    #[inline(always)]
    fn find_clamped(&self, sin: f32) -> Option<usize> {
        let (delta_min, delta_max) = (self.sin[0] - sin, sin - self.sin[1]);
        if !(delta_min > 0.0 || delta_max > 0.0) {
            return None;
        }
        // -1 and 1 are the same angle, so a difference above 1 is shorter the other way around. The sine of the half angle is
        // only near the angle when the difference is small: with limits of 0 and 180 degrees, -60 goes to 180.
        let distance = |delta: f32| if delta.abs() > 1.0 { 2.0 - delta.abs() } else { delta.abs() };
        Some(if distance(delta_min) < distance(delta_max) { 0 } else { 1 })
    }

    /// The largest impulse. The constraint works in both directions when the minimum is the maximum.
    #[inline(always)]
    fn max_lambda(&self) -> f32 {
        if self.sin[0] == self.sin[1] { f32::MAX } else { 0.0 }
    }
}

/// Splits the rotation in the space of the constraint in swing and twist, `q = q_swing * q_twist`, where `q_swing.x = 0` and
/// `q_twist.y = q_twist.z = 0`, and limits both.
///
/// - The twist, around X, stays between its minimum and maximum.
/// - The swing around Y and Z stays in an ellipse in the space of quaternions,
///   `(q_swing.y / sin(y_max / 2))^2 + (q_swing.z / sin(z_max / 2))^2 <= 1`, about an elliptic cone, or in a pyramid.
///   When one of both is locked, the other stays between its minimum and maximum.
#[derive(Clone, Debug, Default)]
pub struct SwingTwistConstraintPart {
    swing_type: ESwingType,
    twist: AxisLimits,
    swing_y: AxisLimits,
    swing_z: AxisLimits,
    /// For the pyramid: minimum and maximum of Y, then of Z.
    half_swing: Vec4,
    /// The axes of the three parts in world space.
    swing_y_axis: Vec3,
    swing_z_axis: Vec3,
    twist_axis: Vec3,
    swing_y_part: AngleConstraintPart,
    swing_z_part: AngleConstraintPart,
    twist_part: AngleConstraintPart,
}

impl SwingTwistConstraintPart {
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_TWIST_MIN: u32 = 1 << 0;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_TWIST_MAX: u32 = 1 << 1;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Y_MIN: u32 = 1 << 2;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Y_MAX: u32 = 1 << 3;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Z_MIN: u32 = 1 << 4;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Z_MAX: u32 = 1 << 5;
    /// The cone and the pyramid do not tell which limit it was.
    const CLAMPED_SWING: u32 = 0b111100;

    /// Sets the shape of the limits of the swing.
    pub fn set_swing_type(&mut self, swing_type: ESwingType) {
        self.swing_type = swing_type;
    }

    /// The shape of the limits of the swing.
    pub fn get_swing_type(&self) -> ESwingType {
        self.swing_type
    }

    /// Sets the limits (unit: rad).
    pub fn set_limits(
        &mut self,
        twist_min_angle: f32,
        twist_max_angle: f32,
        swing_y_min_angle: f32,
        swing_y_max_angle: f32,
        swing_z_min_angle: f32,
        swing_z_max_angle: f32,
    ) {
        debug_assert!(swing_y_min_angle >= -PI && swing_y_max_angle <= PI);
        debug_assert!(swing_z_min_angle >= -PI && swing_z_max_angle <= PI);
        let (sin, cos) = (0.5 * Vec4::new(twist_min_angle, twist_max_angle, 0.0, 0.0)).sin_cos();
        self.twist = AxisLimits::new(twist_min_angle, twist_max_angle, [sin[0], sin[1]], [cos[0], cos[1]]);
        self.half_swing = 0.5 * Vec4::new(swing_y_min_angle, swing_y_max_angle, swing_z_min_angle, swing_z_max_angle);
        let (sin, cos) = self.half_swing.sin_cos();
        self.swing_y = AxisLimits::new(swing_y_min_angle, swing_y_max_angle, [sin[0], sin[1]], [cos[0], cos[1]]);
        self.swing_z = AxisLimits::new(swing_z_min_angle, swing_z_max_angle, [sin[2], sin[3]], [cos[2], cos[3]]);
        debug_assert!(self.swing_y.sin[0] <= self.swing_y.sin[1] && self.swing_z.sin[0] <= self.swing_z.sin[1]);
    }

    /// Moves the rotation into the limits. Returns the `CLAMPED` bits of the limits that it was outside of.
    pub fn clamp_swing_twist(&self, swing: &mut Quat, twist: &mut Quat) -> u32 {
        use AxisState::*;
        const TWIST: [u32; 2] =
            [SwingTwistConstraintPart::CLAMPED_TWIST_MIN, SwingTwistConstraintPart::CLAMPED_TWIST_MAX];
        const SWING_Y: [u32; 2] =
            [SwingTwistConstraintPart::CLAMPED_SWING_Y_MIN, SwingTwistConstraintPart::CLAMPED_SWING_Y_MAX];
        const SWING_Z: [u32; 2] =
            [SwingTwistConstraintPart::CLAMPED_SWING_Z_MIN, SwingTwistConstraintPart::CLAMPED_SWING_Z_MAX];
        let locked = |sin: f32, bits: [u32; 2]| if sin != 0.0 { bits[0] | bits[1] } else { 0 };

        debug_assert!(swing.get_x() == 0.0 && twist.get_y() == 0.0 && twist.get_z() == 0.0);
        let mut clamped = 0;

        // Ensure that W is positive
        let (negate_swing, negate_twist) = (swing.get_w() < 0.0, twist.get_w() < 0.0);
        if negate_swing {
            *swing = -*swing;
        }
        if negate_twist {
            *twist = -*twist;
        }

        match self.twist.state {
            Locked => {
                clamped |= locked(twist.get_x(), TWIST);
                *twist = Quat::identity();
            }
            Limited => {
                if let Some(i) = self.twist.find_clamped(twist.get_x()) {
                    *twist = Quat::new(self.twist.sin[i], 0.0, 0.0, self.twist.cos[i]);
                    clamped |= TWIST[i];
                }
            }
            Free => {}
        }

        let (y, z) = (swing.get_y(), swing.get_z());
        match (self.swing_y.state, self.swing_z.state) {
            (Locked, Locked) => {
                clamped |= locked(y, SWING_Y) | locked(z, SWING_Z);
                *swing = Quat::identity();
            }
            (Locked, _) => {
                clamped |= locked(y, SWING_Y);
                if let Some(i) = self.swing_z.find_clamped(z) {
                    *swing = Quat::new(0.0, 0.0, self.swing_z.sin[i], self.swing_z.cos[i]);
                    clamped |= SWING_Z[i];
                } else if y != 0.0 {
                    *swing = Quat::new(0.0, 0.0, z, (1.0 - square(z)).sqrt());
                }
            }
            (_, Locked) => {
                clamped |= locked(z, SWING_Z);
                if let Some(i) = self.swing_y.find_clamped(y) {
                    *swing = Quat::new(0.0, self.swing_y.sin[i], 0.0, self.swing_y.cos[i]);
                    clamped |= SWING_Y[i];
                } else if z != 0.0 {
                    *swing = Quat::new(0.0, y, 0.0, (1.0 - square(y)).sqrt());
                }
            }
            _ if self.swing_type == ESwingType::Cone => {
                let ellipse = Ellipse::new(self.swing_y.sin[1], self.swing_z.sin[1]);
                let point = Float2::new(y, z);
                if !ellipse.is_inside(point) {
                    let Float2 { x: y, y: z } = ellipse.get_closest_point(point);
                    *swing = Quat::new(0.0, y, z, std_max(0.0, 1.0 - square(y) - square(z)).sqrt());
                    clamped |= Self::CLAMPED_SWING;
                }
            }
            _ => {
                // The rotation by y around Y and then by z around Z is
                // [-sin(y / 2) * sin(z / 2), sin(y / 2) * cos(z / 2), cos(y / 2) * sin(z / 2), cos(y / 2) * cos(z / 2)]
                // so y / 2 = atan2(q.y, q.w) and z / 2 = atan2(q.z, q.w)
                let q = swing.get_xyzw();
                let half_angle = Vec4::atan2(q.swizzle::<1, 1, 2, 2>(), q.splat_w());
                let (min, max) = (self.half_swing.swizzle::<0, 0, 2, 2>(), self.half_swing.swizzle::<1, 1, 3, 3>());
                let clamped_half_angle = Vec4::min(Vec4::max(half_angle, min), max);
                if !Vec4::equals(half_angle, clamped_half_angle).test_all_true() {
                    // Without X, which would be a twist
                    let (s, c) = clamped_half_angle.sin_cos();
                    *swing = Quat::new(0.0, s[1] * c[2], c[1] * s[2], c[1] * c[2]).normalized();
                    clamped |= Self::CLAMPED_SWING;
                }
            }
        }

        if negate_swing {
            *swing = -*swing;
        }
        if negate_twist {
            *twist = -*twist;
        }
        debug_assert!(swing.is_normalized(1.0e-5) && twist.is_normalized(1.0e-5));
        clamped
    }

    /// Calculates what does not change in the velocity phase. `constraint_rotation` is the rotation of the constraint in
    /// the space of the constraint.
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        constraint_rotation: Quat,
        constraint_to_world: Quat,
    ) {
        use AxisState::*;
        let (q_swing, q_twist) = constraint_rotation.get_swing_twist();
        let (mut q_clamped_swing, mut q_clamped_twist) = (q_swing, q_twist);
        let clamped = self.clamp_swing_twist(&mut q_clamped_swing, &mut q_clamped_twist);
        let (y, z) = (self.swing_y.state, self.swing_z.state);
        if clamped == 0 && ![y, z, self.twist.state].contains(&Locked) {
            return self.deactivate();
        }
        let swing_to_world = constraint_to_world * q_swing;

        // An axis with limits is turned at the minimum, because the impulse is between -f32::MAX and 0
        let setup = |part: &mut AngleConstraintPart, axis: &mut Vec3, state, min, max| {
            if state == Locked || clamped & (min | max) != 0 {
                if state != Locked && clamped & min != 0 {
                    *axis = -*axis;
                }
                part.calculate_constraint_properties(bodies, *axis, 0.0);
            } else {
                part.deactivate();
            }
        };

        if y == Locked || z == Locked {
            self.swing_y_axis = swing_to_world.rotate_axis_y();
            self.swing_z_axis = swing_to_world.rotate_axis_z();
            let (min, max) = (Self::CLAMPED_SWING_Y_MIN, Self::CLAMPED_SWING_Y_MAX);
            setup(&mut self.swing_y_part, &mut self.swing_y_axis, y, min, max);
            let (min, max) = (Self::CLAMPED_SWING_Z_MIN, Self::CLAMPED_SWING_Z_MAX);
            setup(&mut self.swing_z_part, &mut self.swing_z_axis, z, min, max);
        } else {
            self.swing_z_part.deactivate();
            let mut len = 0.0;
            if (y, z) != (Free, Free) && clamped & Self::CLAMPED_SWING != 0 {
                // The axis of the rotation from the clamped swing to the swing
                let current = swing_to_world.rotate_axis_x();
                let desired = (constraint_to_world * q_clamped_swing).rotate_axis_x();
                self.swing_y_axis = desired.cross(current);
                len = self.swing_y_axis.length();
            }
            if len != 0.0 {
                self.swing_y_axis /= len;
                self.swing_y_part.calculate_constraint_properties(bodies, self.swing_y_axis, 0.0);
            } else {
                self.swing_y_part.deactivate();
            }
        }

        self.twist_axis = swing_to_world.rotate_axis_x();
        let (min, max) = (Self::CLAMPED_TWIST_MIN, Self::CLAMPED_TWIST_MAX);
        setup(&mut self.twist_part, &mut self.twist_axis, self.twist.state, min, max);
    }

    /// Forgets the impulse and does nothing until the properties are calculated again.
    pub fn deactivate(&mut self) {
        self.swing_y_part.deactivate();
        self.swing_z_part.deactivate();
        self.twist_part.deactivate();
    }

    /// If the constraint part does something.
    pub fn is_active(&self) -> bool {
        self.swing_y_part.is_active() || self.swing_z_part.is_active() || self.twist_part.is_active()
    }

    /// Applies the impulse of the last step.
    #[inline(always)]
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, warm_start_impulse_ratio: f32) {
        self.swing_y_part.warm_start(velocities, warm_start_impulse_ratio);
        self.swing_z_part.warm_start(velocities, warm_start_impulse_ratio);
        self.twist_part.warm_start(velocities, warm_start_impulse_ratio);
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    #[inline(always)]
    pub fn solve_velocity_constraint(&mut self, velocities: &mut VelocityPair) -> bool {
        let mut impulse = false;
        for (part, axis, limits) in [
            (&mut self.swing_y_part, self.swing_y_axis, &self.swing_y),
            (&mut self.swing_z_part, self.swing_z_axis, &self.swing_z),
            (&mut self.twist_part, self.twist_axis, &self.twist),
        ] {
            if part.is_active() {
                impulse |= part.solve_velocity_constraint(velocities, axis, -f32::MAX, limits.max_lambda());
            }
        }
        impulse
    }

    /// One iteration for the positions. Returns true when a body was moved.
    pub fn solve_position_constraint(
        &self,
        bodies: &[BodyStep; 2],
        constraint_rotation: Quat,
        constraint_to_body1: Quat,
        constraint_to_body2: Quat,
        baumgarte: f32,
    ) -> bool {
        let (mut q_swing, mut q_twist) = constraint_rotation.get_swing_twist();
        if self.clamp_swing_twist(&mut q_swing, &mut q_twist) == 0 {
            return false;
        }
        let inv_initial_orientation = constraint_to_body2 * (constraint_to_body1 * q_swing * q_twist).conjugated();
        let mut part = RotationEulerConstraintPart::default();
        let [rotation1, rotation2] = bodies.map(|body| Mat44::rotation(body.get_rotation()));
        part.calculate_constraint_properties(bodies, rotation1, rotation2);
        part.solve_position_constraint(bodies, inv_initial_orientation, baumgarte)
    }

    /// The impulse of the last step for the swing around Y.
    pub fn get_total_swing_y_lambda(&self) -> f32 {
        self.swing_y_part.get_total_lambda()
    }

    /// The impulse of the last step for the swing around Z.
    pub fn get_total_swing_z_lambda(&self) -> f32 {
        self.swing_z_part.get_total_lambda()
    }

    /// The impulse of the last step for the twist.
    pub fn get_total_twist_lambda(&self) -> f32 {
        self.twist_part.get_total_lambda()
    }

    /// Saves the impulse.
    pub fn save_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.swing_y_part.save_state(stream)?;
        self.swing_z_part.save_state(stream)?;
        self.twist_part.save_state(stream)
    }

    /// Restores what [`save_state`](Self::save_state) saved.
    pub fn restore_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.swing_y_part.restore_state(stream)?;
        self.swing_z_part.restore_state(stream)?;
        self.twist_part.restore_state(stream)
    }
}
