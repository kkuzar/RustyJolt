// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};

/// A body that changes its shape.
pub struct ChangeShapeTest {
    activate_after_switch: bool,
    body: BodyID,
    shapes: Vec<Shape>,
    time: f32,
    shape_idx: i32,
}

impl Default for ChangeShapeTest {
    fn default() -> Self {
        Self { activate_after_switch: true, body: BodyID::default(), shapes: Vec::new(), time: 0.0, shape_idx: 0 }
    }
}

impl ChangeShapeTest {
    fn set_shape(&self, context: &SampleContext, activation: EActivation) {
        let shape = self.shapes[self.shape_idx as usize].clone();
        _ = context.body_interface().set_shape(self.body, shape, true, activation);
    }
}

impl Sample for ChangeShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Shapes
        self.shapes.push(BoxShape::new(Vec3::new(0.5, 1.5, 0.5), DEFAULT_CONVEX_RADIUS, None)?.into());
        self.shapes.push(SphereShape::new(0.5, None)?.into());
        self.shapes.push(CapsuleShape::new(1.0, 0.5, None)?.into());
        self.shapes.push(TaperedCapsuleShapeSettings::new(1.0, 0.5, 0.3, None).create()?);

        // Compound with center of mass shifted (this requires a correction of the position in the body)
        let mut compound_settings = StaticCompoundShapeSettings::default();
        let capsule = Shape::from(CapsuleShape::new(1.5, 0.5, None)?);
        compound_settings.base.add_shape(Vec3::new(0.0, 1.5, 0.0), Quat::identity(), capsule, 0);
        let sphere = Shape::from(SphereShape::new(1.0, None)?);
        compound_settings.base.add_shape(Vec3::new(0.0, 3.0, 0.0), Quat::identity(), sphere, 0);
        self.shapes.push(compound_settings.create()?);

        // Create dynamic body that changes shape
        let settings = BodyCreationSettings::new(
            self.shapes[self.shape_idx as usize].clone(),
            RVec3::new(0.0, 10.0, 0.0),
            Quat::identity(),
            EMotionType::Dynamic,
            layers::MOVING,
        );
        self.body = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        const SWITCH_TIME: f32 = 3.0;

        // Increment time
        self.time += params.delta_time;

        // Get new shape
        let shape_idx = (self.time / SWITCH_TIME) as i32 % self.shapes.len() as i32;

        // Change shape
        if self.shape_idx != shape_idx {
            self.shape_idx = shape_idx;
            let activate = self.activate_after_switch;
            self.set_shape(context, if activate { EActivation::Activate } else { EActivation::DontActivate });
        }
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)?;
        self.shape_idx.save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        let mut input = StreamIn::without_factory(stream);
        self.time.restore_binary_state(&mut input)?;
        self.shape_idx.restore_binary_state(&mut input)?;

        // Reset the shape to what was stored
        self.set_shape(context, EActivation::DontActivate);
        Ok(())
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let value = Value::Bool(&mut self.activate_after_switch);
        vec![Setting { name: "Activate Body After Switch".into(), value, restart: false }]
    }
}
