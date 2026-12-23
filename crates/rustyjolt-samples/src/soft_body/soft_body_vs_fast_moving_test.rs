// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::create_cloth_with_fixated_corners;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// Draws the contacts of soft bodies.
pub(super) struct DrawContacts(pub Arc<dyn DebugRenderer>);

impl DrawContacts {
    pub(super) fn draw(&self, soft_body: BodyRef, manifold: &SoftBodyManifold) {
        // Draw contacts
        let com = soft_body.get_center_of_mass_transform();
        for vertex in manifold.get_vertices() {
            if manifold.has_contact(vertex) {
                let position = com * manifold.get_local_contact_point(vertex);
                let normal = manifold.get_contact_normal(vertex);
                self.0.draw_marker(position, Color::RED, 0.1);
                self.0.draw_arrow(position, position + normal, Color::GREEN, 0.1);
            }
        }
    }
}

impl SoftBodyContactListener for DrawContacts {
    fn on_soft_body_contact_added(&self, _: Option<StepContext>, soft_body: BodyRef, manifold: &SoftBodyManifold) {
        self.draw(soft_body, manifold);
    }
}

/// A fast sphere and a cloth.
#[derive(Default)]
pub struct SoftBodyVsFastMovingTest;

impl Sample for SoftBodyVsFastMovingTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Install contact listener for soft bodies
        context.system.set_soft_body_contact_listener(Some(Arc::new(DrawContacts(context.renderer.clone()))));

        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Create sphere moving towards the cloth
        let shape = SphereShape::new(1.0, None)?;
        let (position, motion) = (RVec3::new(-2.0, 20.0, 0.0), EMotionType::Dynamic);
        let mut bcs = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::MOVING);
        bcs.motion_quality = EMotionQuality::LinearCast;
        bcs.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        bcs.mass_properties_override.mass = 25.0;
        bcs.linear_velocity = Vec3::new(0.0, -250.0, 0.0);
        bodies.create_and_add_body(&bcs, EActivation::Activate)?;

        // Create cloth that's fixated at the corners
        let rotation = Quat::rotation(Vec3::axis_x(), 0.1 * JPH_PI) * Quat::rotation(Vec3::axis_y(), 0.25 * JPH_PI);
        let mut cloth = SoftBodyCreationSettings::new(
            Arc::new(create_cloth_with_fixated_corners(30, 30, 0.75)?),
            RVec3::new(0.0, 15.0, 0.0),
            rotation,
            layers::MOVING,
        );
        cloth.update_position = false; // Don't update the position of the cloth as it is fixed to the world
        cloth.make_rotation_identity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes
        bodies.create_and_add_soft_body(&cloth, EActivation::Activate)?;

        // Create another body with a higher ID than the cloth
        bcs.position = RVec3::new(2.0, 20.0, 0.0);
        bodies.create_and_add_body(&bcs, EActivation::Activate)?;
        Ok(())
    }
}
