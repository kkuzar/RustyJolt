// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Spheres with another center of mass.
#[derive(Default)]
pub struct OffsetCenterOfMassShapeTest;

impl Sample for OffsetCenterOfMassShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        let floor = context.create_floor(200.0)?;
        let bodies = context.body_interface();
        bodies.set_friction(floor, 1.0);

        let sphere = SphereShapeSettings::new(1.0, None).create()?;
        let left = OffsetCenterOfMassShapeSettings::new(Vec3::new(-1.0, 0.0, 0.0), sphere.clone()).create()?;
        let right = OffsetCenterOfMassShapeSettings::new(Vec3::new(1.0, 0.0, 0.0), sphere.clone()).create()?;

        // Sphere with center of mass moved to the left side, centered and moved to the right side
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
        for (shape, x) in [(left, -5.0), (sphere, 0.0), (right, 5.0)] {
            let settings = BodyCreationSettings::new(shape, RVec3::new(x, 5.0, 0.0), rotation, motion, layer);
            let body = bodies.create_body(&settings)?;
            bodies.set_friction(body, 1.0);
            bodies.add_body(body, EActivation::Activate)?;
        }

        // Create body and apply a large angular impulse so see that it spins around the COM
        let inner = SphereShapeSettings::new(1.0, None);
        let shape = OffsetCenterOfMassShapeSettings::new(Vec3::new(-3.0, 0.0, 0.0), inner).create()?;
        let mut settings = BodyCreationSettings::new(shape, RVec3::new(-5.0, 5.0, 10.0), rotation, motion, layer);
        settings.gravity_factor = 0.0;
        settings.linear_damping = 0.0;
        settings.angular_damping = 0.0;
        let body_rotating1 = bodies.create_body(&settings)?;
        bodies.add_body(body_rotating1, EActivation::Activate)?;
        if let Some(mut lock) = context.system.get_body_lock_interface().write(body_rotating1) {
            lock.body().as_step().add_angular_impulse(Vec3::new(0.0, 1.0e6, 0.0));
        }

        // Create the same body but this time apply a torque
        settings.position = RVec3::new(5.0, 5.0, 10.0);
        let body_rotating2 = bodies.create_body(&settings)?;
        bodies.add_body(body_rotating2, EActivation::Activate)?;
        if let Some(mut lock) = context.system.get_body_lock_interface().write(body_rotating2) {
            // Assuming physics sim is at 60Hz here, otherwise the bodies won't rotate with the same speed
            lock.body().as_step().add_torque(Vec3::new(0.0, 1.0e6 * 60.0, 0.0));
        }
        Ok(())
    }
}
