// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, radians_to_degrees};
use rustyjolt_physics::*;

/// Bodies with increasing friction.
#[derive(Default)]
pub struct FrictionTest {
    scene: usize,
    bodies: Vec<BodyID>,
}

impl Sample for FrictionTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let floor = Shape::from(BoxShape::new(Vec3::new(100.0, 1.0, 100.0), 0.0, None)?);
        let add_floor = |context: &SampleContext, rotation| {
            let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
            let mut settings = BodyCreationSettings::new(floor.clone(), RVec3::zero(), rotation, motion, layer);
            settings.friction = 1.0;
            context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)
        };
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let x = |i: i32| Real::from(-50.0 + i as f32 * 10.0);

        if self.scene == 0 {
            // Test a ramp with different friction values

            // Floor
            let tilt = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
            add_floor(context, tilt)?;

            let box_shape = Shape::from(BoxShape::new(Vec3::new(2.0, 2.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?);
            let sphere = Shape::from(SphereShape::new(2.0, None)?);

            // Bodies with increasing friction
            for (shape, y, z) in [(box_shape, 55.0, -50.0), (sphere, 47.0, -40.0)] {
                for i in 0..=10 {
                    let position = RVec3::new(x(i), y, z);
                    let mut settings = BodyCreationSettings::new(shape.clone(), position, tilt, motion, layer);
                    settings.friction = 0.1 * i as f32;
                    let id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
                    context.set_body_label(id, format!("Friction: {:.1}", settings.friction));
                }
            }
        } else {
            // Test that continous impulses in a direction tied to the body will not cause the body to rotate

            // Floor
            add_floor(context, Quat::identity())?;

            let box_shape = Shape::from(BoxShape::new(Vec3::new(3.0, 2.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?);

            // Bodies with increasing friction
            for i in 0..=10 {
                let position = RVec3::new(x(i), Real::from(2.999_f32), -50.0);
                let rotation = Quat::rotation(Vec3::axis_y(), 0.25 * JPH_PI);
                let mut settings = BodyCreationSettings::new(box_shape.clone(), position, rotation, motion, layer);
                settings.friction = 0.1 * i as f32;
                self.bodies.push(context.body_interface().create_and_add_body(&settings, EActivation::Activate)?);
            }
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        if self.scene != 1 {
            return;
        }
        for &id in &self.bodies {
            let read = |context: &SampleContext| {
                let lock = context.system.get_body_lock_interface().read(id).unwrap();
                let body = lock.body();
                (body.get_rotation(), body.get_inverse_mass(), body.get_friction(), body.get_position())
            };
            let (rotation, inverse_mass, ..) = read(context);
            context.body_interface().add_impulse(id, rotation * Vec3::new(0.0, 0.0, 0.15) / inverse_mass);
            let (rotation, _, friction, position) = read(context);
            let label = format!(
                "Friction: {friction:.1}, x {:.1}, orientation {:.6}",
                position.get_x(),
                radians_to_degrees(rotation.get_rotation_angle(Vec3::axis_y()))
            );
            context.set_body_label(id, label);
        }
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let names = &["Ramp", "Continuous Impulses"];
        vec![Setting {
            name: "Select Scene".into(),
            value: Value::Choice { value: &mut self.scene, names },
            restart: true,
        }]
    }
}
