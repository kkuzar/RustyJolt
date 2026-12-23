// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Kinematic spheres against a wall of boxes.
#[derive(Default)]
pub struct KinematicTest {
    kinematic: Vec<BodyID>,
}

impl Sample for KinematicTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Wall
        let box_shape = Shape::from(BoxShape::new(Vec3::new(1.0, 1.0, 1.0), DEFAULT_CONVEX_RADIUS, None)?);
        for i in 0..3_i32 {
            for j in i / 2..10 - (i + 1) / 2 {
                let x = -10.0 + j as f32 * 2.0 + if (i & 1) != 0 { 1.0 } else { 0.0 };
                let position = RVec3::new(Real::from(x), Real::from(1.0 + i as f32 * 2.0), 0.0);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(box_shape.clone(), position, Quat::identity(), motion, layer);
                context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;
            }
        }

        // Kinematic object
        for z in [5.0, -5.0] {
            let sphere = SphereShape::new(1.0, None)?;
            let position = RVec3::new(-10.0, 2.0, z);
            let (motion, layer) = (EMotionType::Kinematic, layers::MOVING);
            let settings = BodyCreationSettings::new(sphere, position, Quat::identity(), motion, layer);
            self.kinematic.push(context.body_interface().create_and_add_body(&settings, EActivation::Activate)?);
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        for &id in &self.kinematic {
            let mut lock = context.system.get_body_lock_interface().write(id).unwrap();
            let com = lock.body().as_ref().get_center_of_mass_position();
            if com.get_z() >= 5.0 {
                lock.body().as_step().set_linear_velocity(Vec3::new(2.0, 0.0, -10.0));
            } else if com.get_z() <= -5.0 {
                lock.body().as_step().set_linear_velocity(Vec3::new(2.0, 0.0, 10.0));
            }
        }
    }
}
