// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::default_sphere;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Float3, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// A soft sphere that a kinematic vertex drags.
#[derive(Default)]
pub struct SoftBodyKinematicTest {
    sphere_id: BodyID,
}

impl Sample for SoftBodyKinematicTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // A sphere
        let mut sphere_settings = default_sphere()?;
        sphere_settings.vertices[0].inv_mass = 0.0;
        sphere_settings.vertices[0].velocity = Float3::new(0.0, 0.0, 5.0);
        let position = RVec3::new(0.0, 5.0, 0.0);
        let settings = Arc::new(sphere_settings);
        let mut sphere = SoftBodyCreationSettings::new(settings, position, Quat::identity(), layers::MOVING);
        sphere.pressure = 2000.0;
        self.sphere_id = context.body_interface().create_and_add_soft_body(&sphere, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        // Update the velocity of the first vertex
        if let Some(mut body_lock) = context.system.get_body_lock_interface().write(self.sphere_id) {
            let mut body = body_lock.body();
            let com = body.as_ref().get_center_of_mass_position();
            let Some(mut mp) = body.get_soft_body_mut() else { return };
            if com.get_z() >= 10.0 {
                mp.get_vertex_mut(0).velocity = Vec3::new(0.0, 0.0, -5.0);
            } else if com.get_z() <= -10.0 {
                mp.get_vertex_mut(0).velocity = Vec3::new(0.0, 0.0, 5.0);
            }
        }
    }
}
