// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::default_sphere;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// Spheres and cubes with increasing restitution.
#[derive(Default)]
pub struct SoftBodyRestitutionTest;

impl Sample for SoftBodyRestitutionTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        let floor = context.create_floor(200.0)?;
        let locks = context.system.get_body_lock_interface();
        locks.write(floor).expect("added above").body().as_step().set_restitution(0.0);

        // Bodies with increasing restitution
        for (settings, z, pressure) in
            [(default_sphere()?, 0.0, 2000.0), (SoftBodySharedSettings::create_cube(5, 0.5)?, -5.0, 0.0)]
        {
            let (position, identity) = (RVec3::zero(), Quat::identity());
            let mut body = SoftBodyCreationSettings::new(Arc::new(settings), position, identity, layers::MOVING);
            body.pressure = pressure;

            for i in 0..=10 {
                body.position = RVec3::new(Real::from(-50.0 + i as f32 * 10.0), 10.0, z);
                body.restitution = 0.1 * i as f32;
                let id = context.body_interface().create_and_add_soft_body(&body, EActivation::Activate)?;

                context.set_body_label(id, format!("Restitution: {:.1}", f64::from(body.restitution)));
            }
        }
        Ok(())
    }
}
