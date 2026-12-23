// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

struct MassListener;

/// The mass override of a body, from its user data.
fn get_inv_mass_scale(user_data: u64) -> f32 {
    let index = if user_data & 1 != 0 { user_data >> 1 } else { user_data >> 3 };
    [1.0, 0.0, 0.5, 2.0][index as usize & 0b11]
}

impl ContactListener for MassListener {
    fn on_contact_added(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        // We're only concerned with dynamic bodies (floor gets normal collision response)
        if body1.is_dynamic() && body2.is_dynamic() {
            let [scale1, scale2] = [body1, body2].map(|body| get_inv_mass_scale(body.get_user_data()));
            (settings.inv_mass_scale1, settings.inv_inertia_scale1) = (scale1, scale1);
            (settings.inv_mass_scale2, settings.inv_inertia_scale2) = (scale2, scale2);
        }
    }

    fn on_contact_persisted(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.on_contact_added(context, body1, body2, manifold, settings);
    }
}

/// Two spheres collide again and again, with other masses each time.
#[derive(Default)]
pub struct ModifyMassTest {
    bodies: [BodyID; 2],
    time: f32,
}

impl ModifyMassTest {
    fn reset_bodies(&self, context: &SampleContext, cycle: i32) {
        let bodies = context.body_interface();
        for (i, (&id, x)) in self.bodies.iter().zip([-5.0, 5.0]).enumerate() {
            let position = RVec3::from(Vec3::new(x, 5.0, 0.0));
            bodies.set_position_and_rotation(id, position, Quat::identity(), EActivation::Activate);
            bodies.set_linear_and_angular_velocity(id, Vec3::new(-2.0 * x, 0.0, 0.0), Vec3::zero());
            bodies.set_user_data(id, (cycle << 1) as u64 + i as u64);
        }
    }

    fn update_labels(&self, context: &mut SampleContext) {
        for id in self.bodies {
            let label = context.system.get_body_lock_interface().read(id).map(|lock| {
                let body = lock.body();
                let (scale, velocity) = (get_inv_mass_scale(body.get_user_data()), body.get_linear_velocity().get_x());
                format!("Inv mass scale: {scale:.1}\nVelocity X: {velocity:.1}")
            });
            if let Some(label) = label {
                context.set_body_label(id, label);
            }
        }
    }
}

impl Sample for ModifyMassTest {
    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(Arc::new(MassListener))
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Create two spheres on a collision course
        let (shape, motion) = (SphereShape::new(1.0, None)?, EMotionType::Dynamic);
        let mut settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion, layers::MOVING);
        settings.restitution = 1.0;
        for body in &mut self.bodies {
            *body = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
        self.reset_bodies(context, 0);
        self.update_labels(context);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        const TIME_BETWEEN_TESTS: f32 = 2.0;
        let old_cycle = (self.time / TIME_BETWEEN_TESTS) as i32;
        self.time += params.delta_time;
        let new_cycle = (self.time / TIME_BETWEEN_TESTS) as i32;
        if old_cycle != new_cycle {
            self.reset_bodies(context, new_cycle);
        }

        self.update_labels(context);
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}
