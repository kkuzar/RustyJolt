// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::anchors::{Anchors, rotations};
use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Vec3, Vec4, acos, cos};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// Holds two bodies together at one point and limits the angle between their twist axes.
///
/// At least one of the bodies must be able to translate. If not, the result can be NaN, as in C++.
#[derive(Clone)]
pub struct ConeConstraint {
    base: ConstraintBase,
    anchors: Anchors,
    local_space_twist_axis1: Vec3,
    local_space_twist_axis2: Vec3,
    cos_half_cone_angle: f32,
    /// Perpendicular to both twist axes. When they are parallel, it is that of the last step.
    world_space_rotation_axis: Vec3,
    /// The cosine of the angle between the twist axes.
    cos_theta: f32,
    point_constraint_part: PointConstraintPart,
    angle_constraint_part: AngleConstraintPart,
}

/// The frame with the twist axis as X axis, relative to a body. The rotation around the twist axis is any.
fn constraint_to_body_matrix(twist_axis: Vec3, point: Vec3) -> Mat44 {
    let perpendicular = twist_axis.get_normalized_perpendicular();
    let [x, y, z] = [twist_axis, perpendicular, twist_axis.cross(perpendicular)].map(|v| Vec4::from_vec3(v, 0.0));
    Mat44::new(x, y, z, Vec4::from_vec3(point, 1.0))
}

impl ConeConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &ConeConstraintSettings) -> Self {
        let (mut twist_axis1, mut twist_axis2) = (settings.twist_axis1, settings.twist_axis2);
        let mut rotation_axis = twist_axis1.get_normalized_perpendicular();
        match settings.space {
            EConstraintSpace::WorldSpace => {
                twist_axis1 = body1.get_inverse_center_of_mass_transform().multiply_3x3(twist_axis1);
                twist_axis2 = body2.get_inverse_center_of_mass_transform().multiply_3x3(twist_axis2);
            }
            EConstraintSpace::LocalToBodyCOM => rotation_axis = body1.get_rotation() * rotation_axis,
        }
        let mut constraint = Self {
            base: ConstraintBase::new(&settings.base.base),
            anchors: Anchors::new(body1, body2, settings.space, [settings.point1, settings.point2]),
            local_space_twist_axis1: twist_axis1,
            local_space_twist_axis2: twist_axis2,
            cos_half_cone_angle: 0.0,
            world_space_rotation_axis: rotation_axis,
            cos_theta: 0.0,
            point_constraint_part: PointConstraintPart::default(),
            angle_constraint_part: AngleConstraintPart::default(),
        };
        constraint.set_half_cone_angle(settings.half_cone_angle);
        constraint
    }

    /// Sets half of the maximum angle, from 0 to π.
    pub fn set_half_cone_angle(&mut self, half_cone_angle: f32) {
        debug_assert!((0.0..=std::f32::consts::PI).contains(&half_cone_angle));
        self.cos_half_cone_angle = cos(half_cone_angle);
    }

    /// The cosine of half of the maximum angle.
    pub fn get_cos_half_cone_angle(&self) -> f32 {
        self.cos_half_cone_angle
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        self.point_constraint_part.get_total_lambda()
    }

    /// The angular impulse of the last step.
    pub fn get_total_lambda_rotation(&self) -> f32 {
        self.angle_constraint_part.get_total_lambda()
    }

    #[inline]
    fn calculate_point_properties(&mut self, bodies: &[BodyStep; 2], [rotation1, rotation2]: [Mat44; 2]) {
        let Anchors { point1, point2, .. } = self.anchors;
        self.point_constraint_part.calculate_constraint_properties(bodies, rotation1, point1, rotation2, point2);
    }

    #[inline]
    fn calculate_rotation_properties(&mut self, bodies: &[BodyStep; 2], [rotation1, rotation2]: [Mat44; 2]) {
        let twist1 = rotation1.multiply_3x3(self.local_space_twist_axis1);
        let twist2 = rotation2.multiply_3x3(self.local_space_twist_axis2);
        self.cos_theta = twist1.dot(twist2);
        if self.cos_theta < self.cos_half_cone_angle {
            let rotation_axis = twist2.cross(twist1);
            let length = rotation_axis.length();
            if length > 0.0 {
                self.world_space_rotation_axis = rotation_axis / length;
            }
            self.angle_constraint_part.calculate_constraint_properties(bodies, self.world_space_rotation_axis, 0.0);
        } else {
            self.angle_constraint_part.deactivate();
        }
    }
}

impl Constraint for ConeConstraint {
    two_body_constraint!(Cone);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        self.anchors.notify_shape_changed(id, delta_com);
    }

    fn reset_warm_start(&mut self) {
        self.point_constraint_part.deactivate();
        self.angle_constraint_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, _delta_time: f32) {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let rotations = rotations(bodies);
        self.calculate_point_properties(bodies, rotations);
        self.calculate_rotation_properties(bodies, rotations);
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let mut velocities = VelocityPair::load(bodies);
        self.point_constraint_part.warm_start(&mut velocities, warm_start_impulse_ratio);
        self.angle_constraint_part.warm_start(&mut velocities, warm_start_impulse_ratio);
        velocities.store(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _delta_time: f32) -> bool {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let mut velocities = VelocityPair::load(bodies);
        let mut applied = self.point_constraint_part.solve_velocity_constraint(&mut velocities);
        if self.angle_constraint_part.is_active() {
            let axis = self.world_space_rotation_axis;
            applied |= self.angle_constraint_part.solve_velocity_constraint(&mut velocities, axis, 0.0, f32::MAX);
        }
        velocities.store(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _delta_time: f32, baumgarte: f32) -> bool {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        self.calculate_point_properties(bodies, rotations(bodies));
        let mut applied = self.point_constraint_part.solve_position_constraint(bodies, baumgarte);
        // The bodies have rotated
        self.calculate_rotation_properties(bodies, rotations(bodies));
        if self.angle_constraint_part.is_active() {
            let c = self.cos_theta - self.cos_half_cone_angle;
            applied |= self.angle_constraint_part.solve_position_constraint(bodies, c, baumgarte);
        }
        applied
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.point_constraint_part.save_state(stream)?;
        self.angle_constraint_part.save_state(stream)?;
        self.world_space_rotation_axis.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.point_constraint_part.restore_state(stream)?;
        self.angle_constraint_part.restore_state(stream)?;
        self.world_space_rotation_axis.restore_binary_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(ConeConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            point1: self.anchors.point1.into(),
            twist_axis1: self.local_space_twist_axis1,
            point2: self.anchors.point2.into(),
            twist_axis2: self.local_space_twist_axis2,
            half_cone_angle: acos(self.cos_half_cone_angle),
        }))
    }
}

impl TwoBodyConstraint for ConeConstraint {
    fn get_body1(&self) -> BodyID {
        self.anchors.body1
    }

    fn get_body2(&self) -> BodyID {
        self.anchors.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        constraint_to_body_matrix(self.local_space_twist_axis1, self.anchors.point1)
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        constraint_to_body_matrix(self.local_space_twist_axis2, self.anchors.point2)
    }
}
