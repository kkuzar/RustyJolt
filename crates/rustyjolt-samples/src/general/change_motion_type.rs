// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3, cos, sin};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};

/// A body that becomes static, kinematic and dynamic.
#[derive(Default)]
pub struct ChangeMotionTypeTest {
    body: BodyID,
    time: f32,
}

impl ChangeMotionTypeTest {
    fn update_motion_type(&self, context: &SampleContext) {
        use EMotionType::{Dynamic, Kinematic, Static};
        let cycle = [
            (Dynamic, "Dynamic"),
            (Kinematic, "Kinematic"),
            (Static, "Static"),
            (Kinematic, "Kinematic"),
            (Dynamic, "Dynamic"),
            (Static, "Static"),
        ];

        // Calculate desired motion type
        let (motion_type, label) = cycle[self.time as usize % cycle.len()];

        // Update motion type and reactivate the body
        if motion_type != context.body_interface().get_motion_type(self.body) {
            context.body_interface().set_motion_type(self.body, motion_type, EActivation::Activate);
            context.set_body_label(self.body, label);
        }
    }
}

impl Sample for ChangeMotionTypeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Create body as static, but allow to become dynamic
        let mut settings = BodyCreationSettings::new(
            BoxShape::new(Vec3::new(0.5, 1.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?,
            RVec3::new(0.0, 10.0, 0.0),
            Quat::identity(),
            EMotionType::Static,
            layers::MOVING, // Put in moving layer, this will result in some overhead when the body is static
        );
        settings.allow_dynamic_or_kinematic = true;
        self.body = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;

        self.update_motion_type(context);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Increment time
        self.time += params.delta_time;

        self.update_motion_type(context);

        // Provide kinematic body a target
        let mut lock = context.system.get_body_lock_interface().write(self.body).unwrap();
        if lock.body().as_ref().is_kinematic() {
            lock.body().as_step().move_kinematic(
                RVec3::new(Real::from(sin(self.time)), 10.0, 0.0),
                Quat::rotation(Vec3::axis_x(), cos(self.time)),
                params.delta_time,
            );
        }
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        self.update_motion_type(context);
        Ok(())
    }
}
