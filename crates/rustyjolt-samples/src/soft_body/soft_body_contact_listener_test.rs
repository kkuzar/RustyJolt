// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::create_cloth_with_fixated_corners;
use super::soft_body_vs_fast_moving_test::DrawContacts;
use crate::{CameraState, Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

const CYCLE_NAMES: [&str; 11] = [
    "Accept contact",
    "Sphere 10x mass",
    "Cloth 10x mass",
    "Sphere infinite mass",
    "Cloth infinite mass",
    "Sensor contact",
    "Reject contact",
    "Kinematic Sphere",
    "Kinematic Sphere, cloth infinite mass",
    "Kinematic sphere, sensor contact",
    "Kinematic Sphere, reject contact",
];

/// Draws the sensors that are in contact with the soft body.
pub(super) fn draw_sensors(renderer: &dyn DebugRenderer, context: Option<StepContext>, manifold: &SoftBodyManifold) {
    let Some(context) = context else { return };
    for i in 0..manifold.get_num_sensor_contacts() {
        let sensor_id = manifold.get_sensor_contact_body_id(i);
        if let Some(body) = context.body(sensor_id).filter(|b| b.is_in_broad_phase()) {
            renderer.draw_wire_box(&body.get_world_space_bounds(), Color::GREEN);
        }
    }
}

struct Listener {
    draw: DrawContacts,
    cycle: Arc<AtomicU32>,
}

impl SoftBodyContactListener for Listener {
    fn on_soft_body_contact_validate(
        &self,
        _: Option<StepContext>,
        _soft_body: BodyRef,
        _other_body: BodyRef,
        settings: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        match self.cycle.load(Ordering::Relaxed) {
            // Normal, and kinematic sphere
            0 | 7 => {}
            // Makes the sphere 10x as heavy
            1 => {
                settings.inv_mass_scale2 = 0.1;
                settings.inv_inertia_scale2 = 0.1;
            }
            // Makes the cloth 10x as heavy
            2 => settings.inv_mass_scale1 = 0.1,
            // Makes the sphere have infinite mass
            3 => {
                settings.inv_mass_scale2 = 0.0;
                settings.inv_inertia_scale2 = 0.0;
            }
            // Makes the cloth have infinite mass
            4 | 8 => settings.inv_mass_scale1 = 0.0,
            // Sensor contact
            5 | 9 => settings.is_sensor = true,
            // No contacts
            _ => return SoftBodyValidateResult::RejectContact,
        }
        SoftBodyValidateResult::AcceptContact
    }

    fn on_soft_body_contact_added(
        &self,
        context: Option<StepContext>,
        soft_body: BodyRef,
        manifold: &SoftBodyManifold,
    ) {
        // Draw contacts
        self.draw.draw(soft_body, manifold);

        // Draw the sensors that are in contact with the soft body
        draw_sensors(&*self.draw.0, context, manifold);
    }
}

/// What the callback settings of a soft body contact do.
#[derive(Default)]
pub struct SoftBodyContactListenerTest {
    time: f32,
    cycle: Arc<AtomicU32>,
    soft_body_id: BodyID,
    other_body_id: BodyID,
}

impl SoftBodyContactListenerTest {
    fn update_label(&self, context: &mut SampleContext) {
        // Draw current state
        context.set_body_label(self.other_body_id, CYCLE_NAMES[self.cycle.load(Ordering::Relaxed) as usize]);
    }

    fn start_cycle(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Create cloth that's fixated at the corners
        let mut cloth = SoftBodyCreationSettings::new(
            Arc::new(create_cloth_with_fixated_corners(15, 15, 0.75)?),
            RVec3::new(0.0, 5.0, 0.0),
            Quat::rotation(Vec3::axis_y(), 0.25 * JPH_PI),
            layers::MOVING,
        );
        cloth.update_position = false; // Don't update the position of the cloth as it is fixed to the world
        cloth.make_rotation_identity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes
        self.soft_body_id = context.body_interface().create_and_add_soft_body(&cloth, EActivation::Activate)?;

        // If we want a kinematic sphere
        let kinematic = self.cycle.load(Ordering::Relaxed) > 6;

        // Create sphere
        let motion = if kinematic { EMotionType::Kinematic } else { EMotionType::Dynamic };
        let shape = SphereShape::new(1.0, None)?;
        let position = RVec3::new(0.0, 7.0, 0.0);
        let mut bcs = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::MOVING);
        bcs.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        bcs.mass_properties_override.mass = 100.0;
        if kinematic {
            bcs.linear_velocity = Vec3::new(0.0, -2.5, 0.0);
        }
        self.other_body_id = context.body_interface().create_and_add_body(&bcs, EActivation::Activate)?;

        self.update_label(context);
        Ok(())
    }
}

impl Sample for SoftBodyContactListenerTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Install contact listener for soft bodies
        let listener = Listener { draw: DrawContacts(context.renderer.clone()), cycle: self.cycle.clone() };
        context.system.set_soft_body_contact_listener(Some(Arc::new(listener)));

        // Floor
        context.create_floor(200.0)?;

        // Start the 1st cycle
        self.start_cycle(context)
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        self.time += params.delta_time;
        if self.time > 2.5 {
            // Next cycle
            self.cycle.store((self.cycle.load(Ordering::Relaxed) + 1) % 10, Ordering::Relaxed);
            self.time = 0.0;

            // Remove the old scene
            let bodies = context.body_interface();
            bodies.remove_body(self.other_body_id);
            bodies.destroy_body(self.other_body_id);
            bodies.remove_body(self.soft_body_id);
            bodies.destroy_body(self.soft_body_id);

            // Start the new
            let _ = self.start_cycle(context); // It made the same scene in initialize
        }

        self.update_label(context);
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera.pos = RVec3::new(15.0, 10.0, 15.0);
    }

    fn is_deterministic(&self) -> bool {
        false
    }
}
