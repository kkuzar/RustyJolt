// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, chain_filter, group};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

const BOX_SIZE: f32 = 2.0;

/// A chain whose bodies change their center of mass.
pub struct ConstraintVsCOMChangeTest {
    box_shape: Option<Shape>,
    bodies: Vec<BodyID>,
    constraints: Vec<ConstraintId>,
    time: f32,
    num_shapes: i32,
}

impl Default for ConstraintVsCOMChangeTest {
    fn default() -> Self {
        Self { box_shape: None, bodies: Vec::new(), constraints: Vec::new(), time: 0.0, num_shapes: -1 }
    }
}

impl ConstraintVsCOMChangeTest {
    fn update_shapes(&mut self, context: &SampleContext) {
        // Check if we need to change the configuration
        let num_shapes = if (self.time as i32) & 1 != 0 { 2 } else { 1 };
        let Some(box_shape) = &self.box_shape else { return };
        if self.num_shapes != num_shapes {
            self.num_shapes = num_shapes;

            // Change the COM of the bodies
            for &id in self.bodies.iter().skip(1).step_by(2) {
                let shape = context.body_interface().get_shape(id).expect("lives as long as the world");
                let compound = shape.as_mutable_compound().expect("made in initialize");

                // Remember the center of mass before the change
                let prev_com = shape.get_center_of_mass();

                // First remove all existing shapes
                for j in (0..compound.get_sub_shapes().len()).rev() {
                    compound.remove_shape(j).expect("exists");
                }

                // Then create the desired number of shapes
                for j in 0..num_shapes {
                    let position = Vec3::new(0.0, 0.0, (1.0 + BOX_SIZE) * j as f32);
                    compound.add_shape(position, Quat::identity(), box_shape.clone(), 0, usize::MAX).expect("fits");
                }

                // Update the center of mass to account for the new box configuration
                compound.adjust_center_of_mass().expect("a box is at most 3 from another");

                // Notify the physics system that the shape has changed
                let activate = EActivation::Activate;
                context.body_interface().notify_shape_changed(id, prev_com, true, activate).expect("boxes have mass");

                // Notify the constraints that the shape has changed (this could be done more efficient as we know which
                // constraints are affected)
                let delta_com = shape.get_center_of_mass() - prev_com;
                for &c in &self.constraints {
                    context.system.with_constraint(c, |c| c.notify_shape_changed(id, delta_com));
                }
            }
        }
    }
}

impl Sample for ConstraintVsCOMChangeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const CHAIN_LENGTH: u32 = 15;
        const MIN_ANGLE: f32 = degrees_to_radians(-10.0);
        const MAX_ANGLE: f32 = degrees_to_radians(20.0);

        // Floor
        context.create_floor(200.0)?;

        // Create box shape
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5 * BOX_SIZE), DEFAULT_CONVEX_RADIUS, None)?);
        self.box_shape = Some(box_shape.clone());

        // Build a collision group filter that disables collision between adjacent bodies
        let filter = chain_filter(CHAIN_LENGTH);

        // Create chain of bodies
        let mut position = RVec3::new(0.0, 25.0, 0.0);
        for i in 0..CHAIN_LENGTH {
            position += Vec3::new(BOX_SIZE, 0.0, 0.0);

            let rotation = Quat::identity();

            // Create compound shape specific for this body
            let mut compound_shape = MutableCompoundShapeSettings::default();
            compound_shape.base.add_shape(Vec3::zero(), Quat::identity(), box_shape.clone(), 0);

            // Create body
            let (motion, layer) =
                if i == 0 { (EMotionType::Static, layers::NON_MOVING) } else { (EMotionType::Dynamic, layers::MOVING) };
            let shape = Arc::new(compound_shape);
            let mut segment = BodyCreationSettings::with_shape_settings(shape, position, rotation, motion, layer);
            segment.collision_group = group(&filter, 0, i);
            let segment = context.body_interface().create_and_add_body(&segment, EActivation::Activate)?;

            if let Some(&back) = self.bodies.last() {
                // Create hinge
                let mut settings = HingeConstraintSettings::default();
                settings.point1 = position + Vec3::new(-0.5 * BOX_SIZE, -0.5 * BOX_SIZE, 0.0);
                settings.point2 = settings.point1;
                (settings.hinge_axis1, settings.hinge_axis2) = (Vec3::axis_z(), Vec3::axis_z());
                (settings.normal_axis1, settings.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
                settings.limits_min = MIN_ANGLE;
                settings.limits_max = MAX_ANGLE;
                self.constraints.push(add_constraint(context, &settings, back, segment));
            }

            self.bodies.push(segment);
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Increment time
        self.time += params.delta_time;

        self.update_shapes(context);
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))?;

        self.update_shapes(context);
        Ok(())
    }
}
