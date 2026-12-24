// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

#[cfg(feature = "debug-renderer")]
#[path = "draw/distance.rs"]
mod draw;

use super::anchors::Anchors;
use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, RVec3, Vec3, std_max, std_min};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// Keeps the distance of two points between a minimum and a maximum.
///
/// Bodies with locked degrees of freedom can, rarely, give NaN, as in C++.
#[derive(Clone)]
pub struct DistanceConstraint {
    base: ConstraintBase,
    anchors: Anchors,
    min_distance: f32,
    max_distance: f32,
    limits_spring_settings: SpringSettings,
    /// The two points when the properties were calculated.
    world_space_position1: RVec3,
    world_space_position2: RVec3,
    /// From point 1 to point 2. When the distance is 0, it is that of the last step.
    world_space_normal: Vec3,
    /// The limits of the impulse: the constraint does not pull when the distance is too small.
    min_lambda: f32,
    max_lambda: f32,
    axis_constraint: AxisConstraintPart,
}

impl DistanceConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &DistanceConstraintSettings) -> Self {
        let (mut position1, mut position2) = (settings.point1, settings.point2);
        if settings.space == EConstraintSpace::LocalToBodyCOM {
            position1 = body1.get_center_of_mass_transform() * position1;
            position2 = body2.get_center_of_mass_transform() * position2;
        }
        let distance = Vec3::from(position2 - position1).length();
        let (min, max) = (settings.min_distance, settings.max_distance);
        let (min_distance, max_distance) = if min < 0.0 && max < 0.0 {
            (distance, distance)
        } else {
            (if min < 0.0 { std_min(distance, max) } else { min }, if max < 0.0 { std_max(distance, min) } else { max })
        };
        let mut constraint = Self {
            base: ConstraintBase::new(&settings.base.base),
            anchors: Anchors::new(body1, body2, settings.space, [settings.point1, settings.point2]),
            min_distance: 0.0,
            max_distance: 0.0,
            limits_spring_settings: settings.limits_spring_settings,
            world_space_position1: position1,
            world_space_position2: position2,
            // Gravity will probably pull the bodies apart
            world_space_normal: Vec3::axis_y(),
            min_lambda: 0.0,
            max_lambda: 0.0,
            axis_constraint: AxisConstraintPart::default(),
        };
        constraint.set_distance(min_distance, max_distance);
        constraint
    }

    /// Sets the minimum and the maximum distance.
    pub fn set_distance(&mut self, min_distance: f32, max_distance: f32) {
        debug_assert!(min_distance <= max_distance);
        (self.min_distance, self.max_distance) = (min_distance, max_distance);
    }

    /// The minimum distance.
    pub fn get_min_distance(&self) -> f32 {
        self.min_distance
    }

    /// The maximum distance.
    pub fn get_max_distance(&self) -> f32 {
        self.max_distance
    }

    /// The spring of the limits.
    pub fn get_limits_spring_settings(&self) -> &SpringSettings {
        &self.limits_spring_settings
    }

    /// The spring of the limits, to change it.
    pub fn get_limits_spring_settings_mut(&mut self) -> &mut SpringSettings {
        &mut self.limits_spring_settings
    }

    /// Sets the spring of the limits.
    pub fn set_limits_spring_settings(&mut self, limits_spring_settings: SpringSettings) {
        self.limits_spring_settings = limits_spring_settings;
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> f32 {
        self.axis_constraint.get_total_lambda()
    }

    fn calculate_constraint_properties(&mut self, bodies: &[BodyStep; 2], delta_time: f32) {
        self.world_space_position1 = bodies[0].get_center_of_mass_transform() * self.anchors.point1;
        self.world_space_position2 = bodies[1].get_center_of_mass_transform() * self.anchors.point2;
        let delta = Vec3::from(self.world_space_position2 - self.world_space_position1);
        let distance = delta.length();
        if distance > 0.0 {
            self.world_space_normal = delta / distance;
        }

        let limit;
        (limit, self.min_lambda, self.max_lambda) = if self.min_distance == self.max_distance {
            (self.min_distance, -f32::MAX, f32::MAX)
        } else if distance <= self.min_distance {
            (self.min_distance, 0.0, f32::MAX)
        } else if distance >= self.max_distance {
            (self.max_distance, -f32::MAX, 0.0)
        } else {
            self.axis_constraint.deactivate();
            return;
        };
        self.axis_constraint.calculate_constraint_properties_with_settings_for_limit(
            delta_time,
            bodies,
            // r1 + u = (p1 - x1) + (p2 - p1) = p2 - x1
            (self.world_space_position2 - bodies[0].get_center_of_mass_position()).into(),
            (self.world_space_position2 - bodies[1].get_center_of_mass_position()).into(),
            self.world_space_normal,
            0.0,
            distance - limit,
            &self.limits_spring_settings,
        );
    }
}

impl Constraint for DistanceConstraint {
    two_body_constraint!(Distance);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        self.anchors.notify_shape_changed(id, delta_com);
    }

    fn reset_warm_start(&mut self) {
        self.axis_constraint.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        let bodies = &self.anchors.setup(bodies);
        self.calculate_constraint_properties(bodies, delta_time);
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let velocities = &mut self.anchors.solver_bodies.load(bodies);
        self.axis_constraint.warm_start(velocities, self.world_space_normal, warm_start_impulse_ratio);
        velocities.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _delta_time: f32) -> bool {
        if !self.axis_constraint.is_active() {
            return false;
        }
        let velocities = &mut self.anchors.solver_bodies.load(bodies);
        let (normal, min_lambda, max_lambda) = (self.world_space_normal, self.min_lambda, self.max_lambda);
        let applied = self.axis_constraint.solve_velocity_constraint(velocities, normal, min_lambda, max_lambda);
        velocities.store_all(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool {
        // An active spring corrects the position with the velocity
        let is_hard = self.limits_spring_settings.frequency <= 0.0;
        if !is_hard {
            return false;
        }
        // As in C++, the error is that of the last calculation
        let delta = Vec3::from(self.world_space_position2 - self.world_space_position1);
        let distance = delta.dot(self.world_space_normal);
        let position_error = if distance < self.min_distance {
            distance - self.min_distance
        } else if distance > self.max_distance {
            distance - self.max_distance
        } else {
            return false;
        };
        let bodies = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        self.calculate_constraint_properties(bodies, delta_time);
        let normal = self.world_space_normal;
        self.axis_constraint.solve_position_constraint(bodies, normal, position_error, baumgarte)
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.axis_constraint.save_state(stream)?;
        self.world_space_normal.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.axis_constraint.restore_state(stream)?;
        self.world_space_normal.restore_binary_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(DistanceConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            point1: self.anchors.point1.into(),
            point2: self.anchors.point2.into(),
            min_distance: self.min_distance,
            max_distance: self.max_distance,
            limits_spring_settings: self.limits_spring_settings,
        }))
    }
}

impl TwoBodyConstraint for DistanceConstraint {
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
