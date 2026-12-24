// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_contact_listener_test::draw_sensors;
use super::soft_body_creator::create_cloth_with_fixated_corners;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

struct Listener(Arc<dyn DebugRenderer>);

impl SoftBodyContactListener for Listener {
    fn on_soft_body_contact_added(
        &self,
        context: Option<StepContext>,
        soft_body: BodyRef,
        manifold: &SoftBodyManifold,
    ) {
        // Draw the vertices that are in contact
        let com = soft_body.get_center_of_mass_transform();
        for v in manifold.get_vertices() {
            if manifold.has_contact(v) {
                self.0.draw_marker(com * v.position, Color::GREEN, 0.1);
            }
        }

        // Draw the sensors that are in contact with the soft body
        draw_sensors(&*self.0, context, manifold);
    }
}

/// A cloth that falls through sensors.
#[derive(Default)]
pub struct SoftBodySensorTest;

impl Sample for SoftBodySensorTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Install contact listener for soft bodies
        context.system.set_soft_body_contact_listener(Some(Arc::new(Listener(context.renderer.clone()))));

        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Create cloth that's fixated at the corners
        let cloth = SoftBodyCreationSettings::new(
            Arc::new(create_cloth_with_fixated_corners(30, 30, 0.75)?),
            RVec3::new(0.0, 10.0, 0.0),
            Quat::identity(),
            layers::MOVING,
        );
        bodies.create_and_add_soft_body(&cloth, EActivation::Activate)?;

        // Some sensors to detect the cloth
        let shape = TaperedCylinderShapeSettings::new(4.0, 1.0, 2.0, DEFAULT_CONVEX_RADIUS, None).create()?;
        let mut cylinder_sensor = BodyCreationSettings::new(
            shape,
            RVec3::new(0.0, 6.0, 0.0),
            Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI),
            EMotionType::Static,
            layers::SENSOR,
        );
        cylinder_sensor.is_sensor = true;
        bodies.create_and_add_body(&cylinder_sensor, EActivation::DontActivate)?;

        let shape = SphereShape::new(4.0, None)?;
        let (position, identity) = (RVec3::new(4.0, 5.0, 0.0), Quat::identity());
        let mut sphere_sensor =
            BodyCreationSettings::new(shape, position, identity, EMotionType::Static, layers::SENSOR);
        sphere_sensor.is_sensor = true;
        bodies.create_and_add_body(&sphere_sensor, EActivation::DontActivate)?;

        // Sphere that falls on the cloth to check that we don't ignore this collision
        let shape = SphereShape::new(1.0, None)?;
        let position = RVec3::new(0.0, 15.0, 0.0);
        let motion = EMotionType::Dynamic;
        let mut bcs = BodyCreationSettings::new(shape, position, identity, motion, layers::MOVING);
        bcs.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        bcs.mass_properties_override.mass = 500.0;
        bodies.create_and_add_body(&bcs, EActivation::Activate)?;
        Ok(())
    }
}
