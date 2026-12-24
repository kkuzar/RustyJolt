// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

#[cfg(feature = "debug-renderer")]
#[path = "draw/pulley.rs"]
mod draw;

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, RVec3, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// Links the distances of two bodies from two fixed points, see [`PulleyConstraintSettings`].
#[derive(Clone)]
pub struct PulleyConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
    local_space_position1: Vec3,
    local_space_position2: Vec3,
    fixed_position1: RVec3,
    fixed_position2: RVec3,
    ratio: f32,
    min_length: f32,
    max_length: f32,
    world_space_position1: RVec3,
    world_space_position2: RVec3,
    /// From the fixed point to the body. When both are at one place it keeps its last value, so it is a part of the state.
    world_space_normal1: Vec3,
    world_space_normal2: Vec3,
    min_lambda: f32,
    max_lambda: f32,
    part: IndependentAxisConstraintPart,
    /// Set at the start of each step.
    bodies: SolverBodies,
}

impl PulleyConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &PulleyConstraintSettings) -> Self {
        let (point1, point2) = (settings.body_point1, settings.body_point2);
        let (local1, local2, world1, world2) = if settings.space == EConstraintSpace::WorldSpace {
            let local1 = body1.get_inverse_center_of_mass_transform() * point1;
            (local1, body2.get_inverse_center_of_mass_transform() * point2, point1, point2)
        } else {
            let world1 = body1.get_center_of_mass_transform() * point1;
            (point1, point2, world1, body2.get_center_of_mass_transform() * point2)
        };
        let mut constraint = Self {
            base: ConstraintBase::new(&settings.base.base),
            body1: body1.get_id(),
            body2: body2.get_id(),
            local_space_position1: local1.into(),
            local_space_position2: local2.into(),
            fixed_position1: settings.fixed_point1,
            fixed_position2: settings.fixed_point2,
            ratio: settings.ratio,
            min_length: settings.min_length,
            max_length: settings.max_length,
            world_space_position1: world1,
            world_space_position2: world2,
            // Most likely the fixed points are above the bodies
            world_space_normal1: -Vec3::axis_y(),
            world_space_normal2: -Vec3::axis_y(),
            min_lambda: 0.0,
            max_lambda: 0.0,
            part: IndependentAxisConstraintPart::default(),
            bodies: SolverBodies::default(),
        };
        let current_length = constraint.get_current_length();
        for length in [&mut constraint.min_length, &mut constraint.max_length] {
            if *length < 0.0 {
                *length = current_length;
            }
        }
        constraint
    }

    /// Sets the minimum and the maximum length. They must not be negative.
    pub fn set_length(&mut self, min_length: f32, max_length: f32) {
        debug_assert!(min_length >= 0.0 && min_length <= max_length);
        (self.min_length, self.max_length) = (min_length, max_length);
    }

    /// The minimum length.
    pub fn get_min_length(&self) -> f32 {
        self.min_length
    }

    /// The maximum length.
    pub fn get_max_length(&self) -> f32 {
        self.max_length
    }

    /// The length `length1 + ratio * length2` in the last iteration of the solver.
    pub fn get_current_length(&self) -> f32 {
        Vec3::from(self.world_space_position1 - self.fixed_position1).length()
            + self.ratio * Vec3::from(self.world_space_position2 - self.fixed_position2).length()
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> f32 {
        self.part.get_total_lambda()
    }

    /// Also returns the current length.
    #[inline]
    fn calculate_positions_normals_and_length(&mut self, bodies: &[BodyStep; 2]) -> f32 {
        self.world_space_position1 = bodies[0].get_center_of_mass_transform() * self.local_space_position1;
        self.world_space_position2 = bodies[1].get_center_of_mass_transform() * self.local_space_position2;
        let delta1 = Vec3::from(self.world_space_position1 - self.fixed_position1);
        let length1 = delta1.length();
        if length1 > 0.0 {
            self.world_space_normal1 = delta1 / length1;
        }
        let delta2 = Vec3::from(self.world_space_position2 - self.fixed_position2);
        let length2 = delta2.length();
        if length2 > 0.0 {
            self.world_space_normal2 = delta2 / length2;
        }
        length1 + self.ratio * length2
    }

    #[inline]
    fn calculate_properties(&mut self, bodies: &[BodyStep; 2]) {
        self.part.calculate_constraint_properties(
            bodies,
            (self.world_space_position1 - bodies[0].get_center_of_mass_position()).into(),
            self.world_space_normal1,
            (self.world_space_position2 - bodies[1].get_center_of_mass_position()).into(),
            self.world_space_normal2,
            self.ratio,
        );
    }
}

impl Constraint for PulleyConstraint {
    two_body_constraint!(Pulley);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if id == self.body1 && !id.is_invalid() {
            self.local_space_position1 -= delta_com;
        } else if id == self.body2 && !id.is_invalid() {
            self.local_space_position2 -= delta_com;
        }
    }

    fn reset_warm_start(&mut self) {
        self.part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, _: f32) {
        let bodies = &two_bodies([self.body1, self.body2], bodies);
        self.bodies = SolverBodies::new(bodies);
        let current_length = self.calculate_positions_normals_and_length(bodies);
        let (too_short, too_long) = (current_length <= self.min_length, current_length >= self.max_length);
        if too_short || too_long {
            self.min_lambda = if too_long { -f32::MAX } else { 0.0 };
            self.max_lambda = if too_short { f32::MAX } else { 0.0 };
            self.calculate_properties(bodies);
        } else {
            self.part.deactivate();
        }
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let velocities = &mut self.bodies.load(bodies);
        let (n1, n2) = (self.world_space_normal1, self.world_space_normal2);
        self.part.warm_start(velocities, n1, n2, self.ratio, warm_start_impulse_ratio);
        velocities.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _: f32) -> bool {
        if !self.part.is_active() {
            return false;
        }
        let velocities = &mut self.bodies.load(bodies);
        let (n1, n2) = (self.world_space_normal1, self.world_space_normal2);
        let (min_lambda, max_lambda) = (self.min_lambda, self.max_lambda);
        let applied = self.part.solve_velocity_constraint(velocities, n1, n2, self.ratio, min_lambda, max_lambda);
        velocities.store_all(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _: f32, baumgarte: f32) -> bool {
        let bodies = &two_bodies([self.body1, self.body2], bodies);
        let current_length = self.calculate_positions_normals_and_length(bodies);
        let error = if current_length < self.min_length {
            current_length - self.min_length
        } else if current_length > self.max_length {
            current_length - self.max_length
        } else {
            return false;
        };
        self.calculate_properties(bodies);
        let (n1, n2) = (self.world_space_normal1, self.world_space_normal2);
        self.part.solve_position_constraint(bodies, n1, n2, self.ratio, error, baumgarte)
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.part.save_state(stream)?;
        self.world_space_normal1.save_binary_state(stream)?;
        self.world_space_normal2.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.part.restore_state(stream)?;
        self.world_space_normal1.restore_binary_state(stream)?;
        self.world_space_normal2.restore_binary_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(PulleyConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            body_point1: self.local_space_position1.into(),
            fixed_point1: self.fixed_position1,
            body_point2: self.local_space_position2.into(),
            fixed_point2: self.fixed_position2,
            ratio: self.ratio,
            min_length: self.min_length,
            max_length: self.max_length,
        }))
    }
}

impl TwoBodyConstraint for PulleyConstraint {
    fn get_body1(&self) -> BodyID {
        self.body1
    }

    fn get_body2(&self) -> BodyID {
        self.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        Mat44::translation(self.local_space_position1)
    }

    /// The rotation is wrong, because the rotation between the bodies is not known. The constraint does not limit it.
    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        Mat44::translation(self.local_space_position2)
    }
}
