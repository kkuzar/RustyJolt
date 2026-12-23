// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

/// A fast sphere in a box, with a motion quality that changes.
#[derive(Default)]
pub struct ChangeMotionQualityTest {
    body: BodyID,
    time: f32,
}

impl ChangeMotionQualityTest {
    /// The motion quality at the current time, with its name.
    fn motion_quality(&self) -> (EMotionQuality, &'static str) {
        let qualities = [(EMotionQuality::LinearCast, "LinearCast"), (EMotionQuality::Discrete, "Discrete")];
        qualities[self.time as usize & 1]
    }

    fn update_motion_quality(&self, context: &mut SampleContext) {
        let (quality, label) = self.motion_quality();
        context.body_interface().set_motion_quality(self.body, quality);
        context.set_body_label(self.body, label);
    }
}

impl Sample for ChangeMotionQualityTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Single shape that has 4 walls to surround fast moving sphere
        let box_shape: Arc<dyn ShapeSettings> =
            Arc::new(BoxShapeSettings::new(Vec3::new(5.0, 1.0, 0.1), DEFAULT_CONVEX_RADIUS, None));
        let turned = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI);
        let mut enclosing_shape = StaticCompoundShapeSettings::default();
        for (x, z, rotation) in
            [(0.0, 5.0, Quat::identity()), (0.0, -5.0, Quat::identity()), (5.0, 0.0, turned), (-5.0, 0.0, turned)]
        {
            enclosing_shape.base.add_shape(Vec3::new(x, 0.0, z), rotation, box_shape.clone(), 0);
        }
        let (motion, layer) = (EMotionType::Kinematic, layers::MOVING);
        let enclosing_settings = BodyCreationSettings::with_shape_settings(
            Arc::new(enclosing_shape),
            RVec3::new(0.0, 1.0, 0.0),
            Quat::identity(),
            motion,
            layer,
        );
        context.body_interface().create_and_add_body(&enclosing_settings, EActivation::Activate)?;

        // Create high speed sphere inside
        let mut settings = BodyCreationSettings::new(
            SphereShape::new(1.0, None)?,
            RVec3::new(0.0, 0.5, 0.0),
            Quat::identity(),
            EMotionType::Dynamic,
            layers::MOVING,
        );
        settings.linear_velocity = Vec3::new(-240.0, 0.0, -120.0);
        settings.friction = 0.0;
        settings.restitution = 1.0;
        self.body = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;

        self.update_motion_quality(context);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Increment time
        self.time += params.delta_time;

        self.update_motion_quality(context);
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        context.body_interface().set_motion_quality(self.body, self.motion_quality().0);
        Ok(())
    }
}
