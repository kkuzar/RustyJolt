// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[cfg(feature = "debug-renderer")]
#[path = "draw/gear.rs"]
mod draw;

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{JPH_PI, Mat44, Vec3, Vec4, center_angle_around_zero};
use rustyjolt_stream::StreamIn;
use std::io::Result;
use std::sync::Arc;

/// Links the rotations of two bodies as two gears. Each body also needs a [`HingeConstraint`].
///
/// Both bodies must be dynamic: debug builds assert it, and release builds do not change a body that is not dynamic.
#[derive(Clone)]
pub struct GearConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
    local_space_hinge_axis1: Vec3,
    local_space_hinge_axis2: Vec3,
    ratio: f32,
    /// The hinges of body 1 and 2.
    gears: Option<[HingeReference; 2]>,
    world_space_hinge_axis1: Vec3,
    world_space_hinge_axis2: Vec3,
    part: GearConstraintPart,
    /// Set at the start of each step.
    bodies: SolverBodies,
}

/// From the space of the constraint, which has `axis` as X axis, to that of the center of mass of the body.
pub(super) fn axis_to_body(axis: Vec3) -> Mat44 {
    let normal = axis.get_normalized_perpendicular();
    let [x, y, z] = [axis, normal, axis.cross(normal)].map(|v| Vec4::from_vec3(v, 0.0));
    Mat44::with_translation(x, y, z, Vec3::zero())
}

impl GearConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &GearConstraintSettings) -> Self {
        let (mut hinge_axis1, mut hinge_axis2) = (settings.hinge_axis1, settings.hinge_axis2);
        if settings.space == EConstraintSpace::WorldSpace {
            hinge_axis1 = body1.get_inverse_center_of_mass_transform().multiply_3x3(hinge_axis1).normalized();
            hinge_axis2 = body2.get_inverse_center_of_mass_transform().multiply_3x3(hinge_axis2).normalized();
        }
        Self {
            base: ConstraintBase::new(&settings.base.base),
            body1: body1.get_id(),
            body2: body2.get_id(),
            local_space_hinge_axis1: hinge_axis1,
            local_space_hinge_axis2: hinge_axis2,
            ratio: settings.ratio,
            gears: None,
            world_space_hinge_axis1: Vec3::zero(),
            world_space_hinge_axis2: Vec3::zero(),
            part: GearConstraintPart::default(),
            bodies: SolverBodies::default(),
        }
    }

    /// Sets the hinges of body 1 and 2. This is optional: with them the constraint corrects the numerical drift. `None`
    /// removes them.
    ///
    /// The constraint keeps a copy, so a hinge can be removed. Its bodies must exist as long as this constraint is active.
    ///
    /// In a large island, the bodies of the hinges other than body 1 and 2 of this constraint should not be dynamic. Another
    /// thread can move them in the same step, and the result can then change with the number of threads and between runs, as
    /// in C++.
    pub fn set_constraints(
        &mut self,
        gear1: impl Into<Option<HingeReference>>,
        gear2: impl Into<Option<HingeReference>>,
    ) {
        self.gears = gear1.into().zip(gear2.into()).map(|(gear1, gear2)| [gear1, gear2]);
    }

    /// The angular impulse of the last step.
    pub fn get_total_lambda(&self) -> f32 {
        self.part.get_total_lambda()
    }

    #[inline]
    fn calculate_properties(&mut self, bodies: &[BodyStep; 2]) {
        self.world_space_hinge_axis1 =
            Columns::rotation(bodies[0].get_rotation_lanes()).transform(self.local_space_hinge_axis1.into()).into();
        self.world_space_hinge_axis2 =
            Columns::rotation(bodies[1].get_rotation_lanes()).transform(self.local_space_hinge_axis2.into()).into();
        self.part.calculate_constraint_properties(
            bodies,
            self.world_space_hinge_axis1,
            self.world_space_hinge_axis2,
            self.ratio,
        );
    }
}

impl Constraint for GearConstraint {
    two_body_constraint!(Gear);

    fn notify_shape_changed(&mut self, _: BodyID, _: Vec3) {}

    fn setup_velocity_constraint(&mut self, bodies: Bodies, _: f32) {
        let bodies = &two_bodies([self.body1, self.body2], bodies);
        self.bodies = SolverBodies::new(bodies);
        self.calculate_properties(bodies);
    }

    fn reset_warm_start(&mut self) {
        self.part.deactivate();
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let velocities = &mut self.bodies.load(bodies);
        self.part.warm_start(velocities, warm_start_impulse_ratio);
        velocities.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _: f32) -> bool {
        let velocities = &mut self.bodies.load(bodies);
        let applied = self.part.solve_velocity_constraint(
            velocities,
            self.world_space_hinge_axis1,
            self.world_space_hinge_axis2,
            self.ratio,
        );
        velocities.store_all(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _: f32, baumgarte: f32) -> bool {
        let Some(gears) = &self.gears else { return false };
        let [rotation1, rotation2] = gears.map(|gear| {
            let [body1, body2] = [gear.body1, gear.body2].map(|id| *bodies.get_or_fixed_to_world(id));
            gear.get_current_angle(body1, body2)
        });
        let error = center_angle_around_zero((rotation1 + self.ratio * rotation2) % (2.0 * JPH_PI));
        if error == 0.0 {
            return false;
        }
        let bodies = &two_bodies([self.body1, self.body2], bodies);
        self.calculate_properties(bodies);
        self.part.solve_position_constraint(bodies, error, baumgarte)
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.part.save_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        self.part.restore_state(&mut StreamIn::without_factory(stream))
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(GearConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            hinge_axis1: self.local_space_hinge_axis1,
            hinge_axis2: self.local_space_hinge_axis2,
            ratio: self.ratio,
        }))
    }
}

impl TwoBodyConstraint for GearConstraint {
    fn get_body1(&self) -> BodyID {
        self.body1
    }

    fn get_body2(&self) -> BodyID {
        self.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        axis_to_body(self.local_space_hinge_axis1)
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        axis_to_body(self.local_space_hinge_axis2)
    }
}
