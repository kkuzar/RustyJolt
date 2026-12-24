// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::default_sphere;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_debug::CastShadow;
use rustyjolt_math::{Color, Quat, RVec3, std_min};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// A soft body that the sample updates and draws.
#[derive(Default)]
pub struct SoftBodyCustomUpdateTest {
    body_id: BodyID,
}

impl Sample for SoftBodyCustomUpdateTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Create sphere
        let position = RVec3::new(0.0, 5.0, 0.0);
        let settings = Arc::new(default_sphere()?);
        let mut sphere = SoftBodyCreationSettings::new(settings, position, Quat::identity(), layers::MOVING);
        sphere.pressure = 2000.0;
        self.body_id = context.body_interface().create_soft_body(&sphere)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Note that passing a variable delta time results in differences in behavior, usually you want to have a fixed
        // time step. For this demo we'll just clamp the delta time to 1/60th of a second and allow behavioral changes
        // due to frame rate fluctuations.
        let dt = std_min(params.delta_time, 1.0 / 60.0);

        // Call the update now
        context.system.custom_update_soft_body(self.body_id, dt).expect("made in initialize");

        // Draw it as well since it's not added to the world. C++: `SoftBodyShape::Draw`.
        let Some(lock) = context.system.get_body_lock_interface().read(self.body_id) else { return };
        let body = lock.body();
        let Some(mp) = body.get_soft_body() else { return };
        let com = body.get_center_of_mass_transform();
        for f in &mp.get_settings().faces {
            let vertices = f.vertex.map(|v| com * mp.get_vertex(v).position);
            context.renderer.draw_triangle(vertices, Color::WHITE, CastShadow::On);
        }
    }
}
