// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::load_save_scene::{create_scene, factory};
use crate::layers::Layers;
use crate::{Error, Sample, SampleContext};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use std::sync::Arc;

/// Creates a scene, saves it in binary form, loads it and makes its bodies.
#[derive(Default)]
pub struct LoadSaveBinaryTest;

impl Sample for LoadSaveBinaryTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let scene = create_scene()?;

        // The scene that a world gives back
        let scene = {
            let layers = Arc::new(Layers);
            let system = PhysicsSystem::new(PhysicsSystemSettings {
                max_bodies: context.system.get_max_bodies(),
                num_body_mutexes: 0,
                max_body_pairs: 1024,
                max_contact_constraints: 1024,
                broad_phase_layer_interface: layers.clone(),
                object_vs_broad_phase_layer_filter: layers.clone(),
                object_layer_pair_filter: layers,
            })?;
            scene.create_bodies(&system)?;
            let mut scene_copy = PhysicsScene::default();
            scene_copy.from_physics_system(&system)?;
            scene_copy
        };

        let mut data = Vec::new();
        scene.save_binary_state(&mut data, true, true)?;

        let factory = factory();
        let scene = PhysicsScene::restore_from_binary_state(&mut StreamIn::new(&mut data.as_slice(), &factory))?;

        Ok(scene.create_bodies(&context.system)?)
    }
}
