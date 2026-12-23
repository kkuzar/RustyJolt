// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[cfg(feature = "debug-renderer")]
#[path = "draw/rack_and_pinion.rs"]
mod draw;

use super::gear_constraint::axis_to_body;
use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{JPH_PI, Mat44, Vec3, center_angle_around_zero};
use rustyjolt_stream::StreamIn;
use std::io::Result;
use std::sync::Arc;

/// Links the rotation of body 1 (the pinion) to the translation of body 2 (the rack). They also need a [`HingeConstraint`] and
/// a [`SliderConstraint`].
///
/// Both bodies must be dynamic: debug builds assert it, and release builds do not change a body that is not dynamic.
///
/// [`Constraint::notify_shape_changed`] must also be called for this constraint, because it has a copy of the positions of the
/// slider. Do not call [`set_constraints`](Self::set_constraints) again for that. In C++ it does nothing.
#[derive(Clone)]
pub struct RackAndPinionConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
    local_space_hinge_axis: Vec3,
    local_space_slider_axis: Vec3,
    ratio: f32,
    /// The hinge of body 1 and the slider of body 2.
    references: Option<(HingeReference, SliderReference)>,
    world_space_hinge_axis: Vec3,
    world_space_slider_axis: Vec3,
    part: RackAndPinionConstraintPart,
    /// Set at the start of each step.
    bodies: SolverBodies,
}

impl RackAndPinionConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &RackAndPinionConstraintSettings) -> Self {
        let (mut hinge_axis, mut slider_axis) = (settings.hinge_axis, settings.slider_axis);
        if settings.space == EConstraintSpace::WorldSpace {
            hinge_axis = body1.get_inverse_center_of_mass_transform().multiply_3x3(hinge_axis).normalized();
            slider_axis = body2.get_inverse_center_of_mass_transform().multiply_3x3(slider_axis).normalized();
        }
        Self {
            base: ConstraintBase::new(&settings.base.base),
            body1: body1.get_id(),
            body2: body2.get_id(),
            local_space_hinge_axis: hinge_axis,
            local_space_slider_axis: slider_axis,
            ratio: settings.ratio,
            references: None,
            world_space_hinge_axis: Vec3::zero(),
            world_space_slider_axis: Vec3::zero(),
            part: RackAndPinionConstraintPart::default(),
            bodies: SolverBodies::default(),
        }
    }

    /// Sets the hinge of the pinion and the slider of the rack. This is optional: with them the constraint corrects the
    /// numerical drift. `None` removes them.
    ///
    /// The constraint keeps a copy, so they can be removed. Their bodies must exist as long as this constraint is active.
    ///
    /// In a large island, the bodies of the hinge and slider other than body 1 and 2 of this constraint should not be dynamic. Another
    /// thread can move them in the same step, and the result can then change with the number of threads and between runs, as
    /// in C++.
    pub fn set_constraints(
        &mut self,
        pinion: impl Into<Option<HingeReference>>,
        rack: impl Into<Option<SliderReference>>,
    ) {
        self.references = pinion.into().zip(rack.into());
    }

    /// The impulse of the last step.
    pub fn get_total_lambda(&self) -> f32 {
        self.part.get_total_lambda()
    }

    #[inline]
    fn calculate_properties(&mut self, bodies: &[BodyStep; 2]) {
        self.world_space_hinge_axis =
            Columns::rotation(bodies[0].get_rotation_lanes()).transform(self.local_space_hinge_axis.into()).into();
        self.world_space_slider_axis =
            Columns::rotation(bodies[1].get_rotation_lanes()).transform(self.local_space_slider_axis.into()).into();
        self.part.calculate_constraint_properties(
            bodies,
            self.world_space_hinge_axis,
            self.world_space_slider_axis,
            self.ratio,
        );
    }
}

impl Constraint for RackAndPinionConstraint {
    two_body_constraint!(RackAndPinion);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if let Some((_, rack)) = &mut self.references {
            rack.notify_shape_changed(id, delta_com);
        }
    }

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
            self.world_space_hinge_axis,
            self.world_space_slider_axis,
            self.ratio,
        );
        velocities.store_all(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _: f32, baumgarte: f32) -> bool {
        let Some((pinion, rack)) = &self.references else { return false };
        let body = |id| *bodies.get_or_fixed_to_world(id);
        let rotation = pinion.get_current_angle(body(pinion.body1), body(pinion.body2));
        let translation = rack.get_current_position(body(rack.body1), body(rack.body2));
        let error = center_angle_around_zero((rotation - self.ratio * translation) % (2.0 * JPH_PI));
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
        Some(Arc::new(RackAndPinionConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            hinge_axis: self.local_space_hinge_axis,
            slider_axis: self.local_space_slider_axis,
            ratio: self.ratio,
        }))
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
        axis_to_body(self.local_space_hinge_axis)
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        axis_to_body(self.local_space_slider_axis)
    }
}
