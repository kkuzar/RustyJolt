// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Vec3};
use std::io::Result;
use std::sync::Arc;

/// Links the rotation of body 1 (the pinion) to the translation of body 2 (the rack). They also need a [`HingeConstraint`] and
/// a [`SliderConstraint`].
///
/// [`Constraint::notify_shape_changed`] must also be called for this constraint, because it has a copy of the positions of the
/// slider. Do not call [`set_constraints`](Self::set_constraints) again for that. In C++ it does nothing.
#[derive(Clone)]
pub struct RackAndPinionConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl RackAndPinionConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &RackAndPinionConstraintSettings) -> Self {
        todo!()
    }

    /// Sets the hinge of the pinion and the slider of the rack. This is optional: with them the constraint corrects the
    /// numerical drift.
    pub fn set_constraints(&mut self, pinion: HingeReference, rack: SliderReference) {
        todo!()
    }

    /// The impulse of the last step.
    pub fn get_total_lambda(&self) -> f32 {
        todo!()
    }
}

impl Constraint for RackAndPinionConstraint {
    two_body_constraint!(RackAndPinion);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        todo!()
    }

    fn reset_warm_start(&mut self) {
        todo!()
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        todo!()
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        todo!()
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        todo!()
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool {
        todo!()
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        todo!()
    }
}

impl TwoBodyConstraint for RackAndPinionConstraint {
    fn get_body1(&self) -> BodyID {
        self.body1
    }

    fn get_body2(&self) -> BodyID {
        self.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        todo!()
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        todo!()
    }
}
