// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::point_constraint::{Anchors, rotations};
use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Quat, RVec3, Real, Vec3};
use rustyjolt_stream::StreamIn;
use std::io::Result;
use std::sync::Arc;

/// Holds two bodies together without any degree of freedom.
#[derive(Clone)]
pub struct FixedConstraint {
    base: ConstraintBase,
    anchors: Anchors,
    /// The inverse of the initial rotation from body 1 to body 2.
    inv_initial_orientation: Quat,
    rotation_constraint_part: RotationEulerConstraintPart,
    point_constraint_part: PointConstraintPart,
}

/// The body that can move, or the point between both that is closer to the lightest.
fn detect_point(body1: BodyRef, body2: BodyRef) -> RVec3 {
    let (position1, position2) = (body1.get_center_of_mass_position(), body2.get_center_of_mass_position());
    if !body1.can_be_kinematic_or_dynamic() {
        return position2;
    }
    if !body2.can_be_kinematic_or_dynamic() {
        return position1;
    }
    let [inv_m1, inv_m2] = [body1, body2].map(|body| Real::from(body.get_inverse_mass_unchecked()));
    let total_inv_mass = inv_m1 + inv_m2;
    if total_inv_mass != 0.0 { (inv_m1 * position1 + inv_m2 * position2) / total_inv_mass } else { position1 }
}

impl FixedConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &FixedConstraintSettings) -> Self {
        let mut inv_initial_orientation = RotationEulerConstraintPart::get_inv_initial_orientation_xy(
            settings.axis_x1,
            settings.axis_y1,
            settings.axis_x2,
            settings.axis_y2,
        );
        let mut points = [settings.point1, settings.point2];
        if settings.space == EConstraintSpace::WorldSpace {
            if settings.auto_detect_point {
                points = [detect_point(body1, body2); 2];
            }
            // The orientation was that of the axes in world space
            inv_initial_orientation =
                body2.get_rotation().conjugated() * inv_initial_orientation * body1.get_rotation();
        }
        Self {
            base: ConstraintBase::new(&settings.base.base),
            anchors: Anchors::new(body1, body2, settings.space, points),
            inv_initial_orientation,
            rotation_constraint_part: RotationEulerConstraintPart::default(),
            point_constraint_part: PointConstraintPart::default(),
        }
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        self.point_constraint_part.get_total_lambda()
    }

    /// The angular impulse of the last step.
    pub fn get_total_lambda_rotation(&self) -> Vec3 {
        self.rotation_constraint_part.get_total_lambda()
    }
}

impl Constraint for FixedConstraint {
    two_body_constraint!(Fixed);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        self.anchors.notify_shape_changed(id, delta_com);
    }

    fn reset_warm_start(&mut self) {
        self.rotation_constraint_part.deactivate();
        self.point_constraint_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, _delta_time: f32) {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let [rotation1, rotation2] = rotations(bodies);
        let Anchors { point1, point2, .. } = self.anchors;
        self.rotation_constraint_part.calculate_constraint_properties(bodies, rotation1, rotation2);
        self.point_constraint_part.calculate_constraint_properties(bodies, rotation1, point1, rotation2, point2);
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let mut velocities = VelocityPair::load(bodies);
        self.rotation_constraint_part.warm_start(&mut velocities, warm_start_impulse_ratio);
        self.point_constraint_part.warm_start(&mut velocities, warm_start_impulse_ratio);
        velocities.store(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _delta_time: f32) -> bool {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let mut velocities = VelocityPair::load(bodies);
        let rotated = self.rotation_constraint_part.solve_velocity_constraint(&mut velocities);
        let moved = self.point_constraint_part.solve_velocity_constraint(&mut velocities);
        velocities.store(bodies);
        rotated || moved
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _delta_time: f32, baumgarte: f32) -> bool {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let [rotation1, rotation2] = rotations(bodies);
        self.rotation_constraint_part.calculate_constraint_properties(bodies, rotation1, rotation2);
        let inv_initial_orientation = self.inv_initial_orientation;
        let rotated =
            self.rotation_constraint_part.solve_position_constraint(bodies, inv_initial_orientation, baumgarte);

        // The bodies have rotated
        let [rotation1, rotation2] = rotations(bodies);
        let Anchors { point1, point2, .. } = self.anchors;
        self.point_constraint_part.calculate_constraint_properties(bodies, rotation1, point1, rotation2, point2);
        let moved = self.point_constraint_part.solve_position_constraint(bodies, baumgarte);
        rotated || moved
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.rotation_constraint_part.save_state(stream)?;
        self.point_constraint_part.save_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.rotation_constraint_part.restore_state(stream)?;
        self.point_constraint_part.restore_state(stream)
    }

    /// The axes of body 1 are X and Y, not those of the settings.
    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(FixedConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            auto_detect_point: false,
            point1: self.anchors.point1.into(),
            axis_x1: Vec3::axis_x(),
            axis_y1: Vec3::axis_y(),
            point2: self.anchors.point2.into(),
            axis_x2: self.inv_initial_orientation.rotate_axis_x(),
            axis_y2: self.inv_initial_orientation.rotate_axis_y(),
        }))
    }
}

impl TwoBodyConstraint for FixedConstraint {
    fn get_body1(&self) -> BodyID {
        self.anchors.body1
    }

    fn get_body2(&self) -> BodyID {
        self.anchors.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        Mat44::translation(self.anchors.point1)
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        Mat44::rotation_translation(self.inv_initial_orientation, self.anchors.point2)
    }
}
