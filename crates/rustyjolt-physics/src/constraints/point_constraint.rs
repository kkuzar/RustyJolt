// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, RVec3, Vec3};
use rustyjolt_stream::StreamIn;
use std::io::Result;
use std::sync::Arc;

/// The two bodies and the position on each relative to its center of mass. For the point, fixed, distance
/// and cone constraint.
#[derive(Clone)]
pub(super) struct Anchors {
    pub(super) body1: BodyID,
    pub(super) body2: BodyID,
    pub(super) point1: Vec3,
    pub(super) point2: Vec3,
}

fn local_point(space: EConstraintSpace, point: RVec3, body: BodyRef) -> Vec3 {
    match space {
        EConstraintSpace::WorldSpace => body.get_inverse_center_of_mass_transform() * point,
        EConstraintSpace::LocalToBodyCOM => point,
    }
    .into()
}

impl Anchors {
    pub(super) fn new(body1: BodyRef, body2: BodyRef, space: EConstraintSpace, points: [RVec3; 2]) -> Self {
        Self {
            body1: body1.get_id(),
            body2: body2.get_id(),
            point1: local_point(space, points[0], body1),
            point2: local_point(space, points[1], body2),
        }
    }

    /// For [`Constraint::notify_shape_changed`]. The world has an invalid ID, and its shape never changes.
    pub(super) fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if id.is_invalid() {
            return;
        }
        if id == self.body1 {
            self.point1 -= delta_com;
        } else if id == self.body2 {
            self.point2 -= delta_com;
        }
    }
}

pub(super) fn rotations(bodies: &[BodyStep; 2]) -> [Mat44; 2] {
    bodies.map(|body| Mat44::rotation(body.get_rotation()))
}

/// Holds two bodies together at one point. It removes 3 degrees of freedom.
#[derive(Clone)]
pub struct PointConstraint {
    base: ConstraintBase,
    anchors: Anchors,
    point_constraint_part: PointConstraintPart,
}

impl PointConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &PointConstraintSettings) -> Self {
        Self {
            base: ConstraintBase::new(&settings.base.base),
            anchors: Anchors::new(body1, body2, settings.space, [settings.point1, settings.point2]),
            point_constraint_part: PointConstraintPart::default(),
        }
    }

    /// Moves the position on body 1. See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn set_point1(&mut self, space: EConstraintSpace, point1: RVec3, body1: BodyRef) {
        debug_assert!(body1.get_id() == self.anchors.body1);
        self.anchors.point1 = local_point(space, point1, body1);
    }

    /// Moves the position on body 2.
    pub fn set_point2(&mut self, space: EConstraintSpace, point2: RVec3, body2: BodyRef) {
        debug_assert!(body2.get_id() == self.anchors.body2);
        self.anchors.point2 = local_point(space, point2, body2);
    }

    /// The position on body 1 relative to its center of mass.
    pub fn get_local_space_point1(&self) -> Vec3 {
        self.anchors.point1
    }

    /// The position on body 2 relative to its center of mass.
    pub fn get_local_space_point2(&self) -> Vec3 {
        self.anchors.point2
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        self.point_constraint_part.get_total_lambda()
    }

    #[inline]
    fn calculate_constraint_properties(&mut self, bodies: &[BodyStep; 2]) {
        let [rotation1, rotation2] = rotations(bodies);
        let Anchors { point1, point2, .. } = self.anchors;
        self.point_constraint_part.calculate_constraint_properties(bodies, rotation1, point1, rotation2, point2);
    }
}

impl Constraint for PointConstraint {
    two_body_constraint!(Point);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        self.anchors.notify_shape_changed(id, delta_com);
    }

    fn reset_warm_start(&mut self) {
        self.point_constraint_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, _delta_time: f32) {
        self.calculate_constraint_properties(&(self as &dyn TwoBodyConstraint).bodies(bodies));
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let mut velocities = VelocityPair::load(bodies);
        self.point_constraint_part.warm_start(&mut velocities, warm_start_impulse_ratio);
        velocities.store(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _delta_time: f32) -> bool {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let mut velocities = VelocityPair::load(bodies);
        let applied = self.point_constraint_part.solve_velocity_constraint(&mut velocities);
        velocities.store(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _delta_time: f32, baumgarte: f32) -> bool {
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        // The bodies may have moved
        self.calculate_constraint_properties(bodies);
        self.point_constraint_part.solve_position_constraint(bodies, baumgarte)
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.point_constraint_part.save_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        self.point_constraint_part.restore_state(&mut StreamIn::without_factory(stream))
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(PointConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            point1: self.anchors.point1.into(),
            point2: self.anchors.point2.into(),
        }))
    }
}

impl TwoBodyConstraint for PointConstraint {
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
        // The rotation is not right, but this constraint does not limit it
        Mat44::translation(self.anchors.point2)
    }
}
