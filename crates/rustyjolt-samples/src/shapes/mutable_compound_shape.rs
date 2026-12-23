// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::{Random, uniform_int};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Error as IoError, Result as IoResult};

/// Compounds that change their sub shapes while they fall.
#[derive(Default)]
pub struct MutableCompoundShapeTest {
    body_ids: Vec<BodyID>,
    sub_compound: Option<Shape>,
    frame_number: i32,
}

impl Sample for MutableCompoundShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor (extra thick because we can randomly add sub shapes that then may stick out underneath the floor and cause
        // objects to be pushed through)
        let floor = BoxShape::new(Vec3::new(100.0, 10.0, 100.0), 0.0, None)?;
        let position = RVec3::new(0.0, -10.0, 0.0);
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let settings = BodyCreationSettings::new(floor, position, rotation, motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // Compound with sub compound and rotation
        let mut sub_compound_settings = StaticCompoundShapeSettings::default();
        let rotation_z = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        let box_shape = BoxShape::new(Vec3::new(1.5, 0.25, 0.2), DEFAULT_CONVEX_RADIUS, None)?;
        sub_compound_settings.base.add_shape(Vec3::new(0.0, 1.5, 0.0), rotation_z, Shape::from(box_shape), 0);
        let cylinder = CylinderShape::new(1.5, 0.2, DEFAULT_CONVEX_RADIUS, None)?;
        sub_compound_settings.base.add_shape(Vec3::new(1.5, 0.0, 0.0), rotation_z, Shape::from(cylinder), 0);
        let rotation_x = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        let capsule = TaperedCapsuleShapeSettings::new(1.5, 0.25, 0.2, None);
        sub_compound_settings.base.add_shape(Vec3::new(0.0, 0.0, 1.5), rotation_x, capsule, 0);
        let sub_compound = sub_compound_settings.create()?;
        self.sub_compound = Some(sub_compound.clone());

        let turn = |x, z| Quat::rotation(Vec3::axis_x(), x) * Quat::rotation(Vec3::axis_z(), z);
        for i in 0..10 {
            // Create a mutable compound per body and fill it up with 2 shapes initially
            let mut compound_shape = MutableCompoundShapeSettings::default();
            for rotation in [turn(-0.25 * JPH_PI, 0.25 * JPH_PI), turn(0.25 * JPH_PI, -0.75 * JPH_PI)] {
                compound_shape.base.add_shape(Vec3::zero(), rotation, sub_compound.clone(), 0);
            }

            // Create a body
            let position = RVec3::new(0.0, Real::from(10.0 + 5.0 * i as f32), 0.0);
            let (shape, motion) = (compound_shape.create()?, EMotionType::Dynamic);
            let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::MOVING);
            let body_id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
            self.body_ids.push(body_id);
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let Some(sub_compound) = &self.sub_compound else { return };
        let bodies = context.body_interface();

        // C++ locks each body while it changes its shape. Here the shape protects itself, and no other thread runs now.
        for &id in &self.body_ids {
            // Get the shape
            let Some(Shape::MutableCompound(shape)) = bodies.get_shape(id) else { continue };

            // Remember center of mass from before changes
            let old_com = shape.get_center_of_mass();

            // Consistently seeded random engine so that bodies move in a predictable way
            let mut consistent_random = Random::default();

            // Animate sub shapes
            let pos_rot: Vec<_> = shape
                .get_sub_shapes()
                .iter()
                .map(|sub_shape| {
                    let axis = Vec3::random(|| consistent_random.bits());
                    let rotation = Quat::rotation(axis, degrees_to_radians(10.0) * params.delta_time);
                    (Vec3::zero(), (rotation * sub_shape.get_rotation()).normalized())
                })
                .collect();
            let count = pos_rot.len();

            // Set the new rotations/orientations on the sub shapes
            shape.modify_shapes(0, &pos_rot, None).unwrap();

            // Initialize frame dependent random number generator
            // Note: Explicitly using the Mersenne Twister random generator as on some platforms you get the seed back as
            // the first random number
            let mut frame_random = Random::new(self.frame_number as u32);
            self.frame_number += 1;

            // Roll the dice
            let roll = frame_random.range(0.0, 1.0);
            if roll < 0.001 && count > 1 {
                // Remove a random shape
                let index = uniform_int(&mut frame_random, 0, count as i32 - 1);
                shape.remove_shape(index as usize).unwrap();
            } else if roll < 0.002 && count < 10 {
                // Add a shape in a random rotation
                let rotation = Quat::random(|| frame_random.bits());
                shape.add_shape(Vec3::zero(), rotation, sub_compound.clone(), 0, usize::MAX).unwrap();
            }

            // Ensure that the center of mass is updated
            shape.adjust_center_of_mass().unwrap();

            // We always update the mass properties of the shape because we're reorienting them every frame
            bodies.notify_shape_changed(id, old_com, true, EActivation::Activate).unwrap();
        }
    }

    fn save_state(&self, context: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.frame_number.save_binary_state(stream)?;

        for &id in &self.body_ids {
            if let Some(shape) = context.body_interface().get_shape(id) {
                // Write the shape as a binary string
                let mut data = Vec::new();
                shape.save_binary_state(&mut data)?;
                data.save_binary_state(stream)?;
            }
        }
        Ok(())
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.frame_number.restore_binary_state(&mut StreamIn::without_factory(stream))?;

        let bodies = context.body_interface();
        for &id in &self.body_ids {
            let Some(shape) = bodies.get_shape(id) else { continue };

            // Read the shape as a binary string, over the current one for the validation of the recorder
            let mut data = Vec::new();
            shape.save_binary_state(&mut data)?;
            data.restore_binary_state(&mut StreamIn::without_factory(stream))?;

            // Deserialize the shape
            let mut shape = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut data.as_slice()))?;

            // Restore the pointers to the sub compound
            let count = shape.as_mutable_compound().ok_or_else(|| IoError::other("Not a mutable compound"))?;
            let sub_shapes = vec![self.sub_compound.clone(); count.get_sub_shapes().len()];
            shape.restore_sub_shape_state(&sub_shapes)?;

            // Update the shape
            bodies
                .set_shape(id, shape, false, EActivation::DontActivate)
                .map_err(|e| IoError::other(format!("{e:?}")))?;
        }
        Ok(())
    }
}
