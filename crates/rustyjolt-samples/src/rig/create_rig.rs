// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::ragdoll_loader;
use crate::{Error, Sample, SampleContext};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A ragdoll that is made without a file.
#[derive(Default)]
pub struct CreateRigTest {
    ragdoll: Option<Ragdoll>,
}

/// Creates a ragdoll and adds it to the world.
pub fn add_ragdoll(settings: &Arc<RagdollSettings>, context: &SampleContext) -> Result<Ragdoll, Error> {
    let mut ragdoll = settings.create_ragdoll(0, 0, &context.system)?;
    ragdoll.add_to_physics_system(&context.system, EActivation::Activate)?;
    Ok(ragdoll)
}

impl Sample for CreateRigTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Create ragdoll
        self.ragdoll = Some(add_ragdoll(&Arc::new(ragdoll_loader::create()?), context)?);
        Ok(())
    }
}
