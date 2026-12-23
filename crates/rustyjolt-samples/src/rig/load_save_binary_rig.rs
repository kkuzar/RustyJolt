// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::create_rig::add_ragdoll;
use super::load_save_rig::load_with_additional_constraint;
use super::ragdoll_loader;
use crate::{Error, Sample, SampleContext};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use std::sync::Arc;

/// A ragdoll that is written to a binary stream and read again.
#[derive(Default)]
pub struct LoadSaveBinaryRigTest {
    ragdoll: Option<Ragdoll>,
}

impl Sample for LoadSaveBinaryRigTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Save it to a binary stream, with the shapes and the group filter
        let mut data = Vec::new();
        load_with_additional_constraint()?.save_binary_state(&mut data, true, true)?;

        let factory = ragdoll_loader::factory();
        let settings = RagdollSettings::restore_from_binary_state(&mut StreamIn::new(&mut &*data, &factory))?;

        // Create ragdoll
        self.ragdoll = Some(add_ragdoll(&Arc::new(settings), context)?);
        Ok(())
    }
}
