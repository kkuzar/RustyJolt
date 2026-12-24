// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::create_rig::add_ragdoll;
use super::ragdoll_loader::{self, EConstraintOverride};
use crate::{Error, Sample, SampleContext, Setting, Value};
use rustyjolt_physics::*;
use std::sync::Arc;

const NAMES: [&str; 6] = ["Fixed", "Point", "Hinge", "Slider", "Cone", "Ragdoll"];
const TYPES: [EConstraintOverride; 6] = [
    EConstraintOverride::Fixed,
    EConstraintOverride::Point,
    EConstraintOverride::Hinge,
    EConstraintOverride::Slider,
    EConstraintOverride::Cone,
    EConstraintOverride::Ragdoll,
];

/// A ragdoll of a file, with a choice of its constraints.
pub struct LoadRigTest {
    ragdoll: Option<Ragdoll>,
    constraint_type: usize,
}

impl Default for LoadRigTest {
    fn default() -> Self {
        Self { ragdoll: None, constraint_type: 5 }
    }
}

impl Sample for LoadRigTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Load ragdoll
        let settings = ragdoll_loader::load("Human.tof", EMotionType::Dynamic, TYPES[self.constraint_type])?;

        // Create ragdoll
        self.ragdoll = Some(add_ragdoll(&Arc::new(settings), context)?);
        Ok(())
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let value = Value::Choice { value: &mut self.constraint_type, names: &NAMES };
        vec![Setting { name: "Constraint Type".into(), value, restart: true }]
    }
}
