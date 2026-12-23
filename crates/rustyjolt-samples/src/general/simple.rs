// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Prints which bodies wake up and go to sleep. C++: `BodyActivationListenerImpl`.
struct ActivationPrinter;

impl BodyActivationListener for ActivationPrinter {
    fn on_body_activated(&self, id: BodyID, _user_data: u64) {
        println!("Body {} activated", id.get_index());
    }

    fn on_body_deactivated(&self, id: BodyID, _user_data: u64) {
        println!("Body {} deactivated", id.get_index());
    }
}

/// Drops a few objects on the floor.
#[derive(Default)]
pub struct SimpleTest;

impl Sample for SimpleTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.system.set_body_activation_listener(Some(Arc::new(ActivationPrinter)));

        // Floor
        context.create_floor(200.0)?;

        let box_shape = Shape::from(BoxShape::new(Vec3::new(0.5, 1.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?);
        let sphere_shape = Shape::from(SphereShape::new(2.0, None)?);
        let rotation = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
        for (shape, x, rotation) in
            [(box_shape.clone(), 0.0, Quat::identity()), (box_shape, 5.0, rotation), (sphere_shape, 10.0, rotation)]
        {
            let position = RVec3::new(x, 10.0, 0.0);
            let settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
        Ok(())
    }
}
