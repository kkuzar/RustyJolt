// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::create_rig::add_ragdoll;
use super::ragdoll_loader::{self, EConstraintOverride};
use crate::{Error, Sample, SampleContext};
use rustyjolt_physics::*;
use rustyjolt_stream::{EStreamType, read_object_complete, write_object};
use std::sync::Arc;

/// A ragdoll that is written to an object stream and read again.
#[derive(Default)]
pub struct LoadSaveRigTest {
    ragdoll: Option<Ragdoll>,
}

/// The ragdoll of `Human.tof` with one more constraint, between the left and right arm, to test loading and saving of
/// additional constraints.
pub fn load_with_additional_constraint() -> Result<RagdollSettings, Error> {
    // Load ragdoll
    let mut settings = ragdoll_loader::load("Human.tof", EMotionType::Dynamic, EConstraintOverride::Ragdoll)?;

    let skeleton = settings.skeleton.as_ref().ok_or("no skeleton")?;
    let joint = |name| skeleton.get_joint_index(name).map(|joint| joint as i32).ok_or(name);
    let constraint = AdditionalConstraint {
        body_idx: [joint("L_Wrist_sjnt_0")?, joint("R_Wrist_sjnt_0")?],
        constraint: Some(Arc::new(DistanceConstraintSettings {
            space: EConstraintSpace::LocalToBodyCOM,
            max_distance: 0.1,
            min_distance: 0.1,
            ..Default::default()
        })),
    };
    settings.additional_constraints.push(constraint);
    Ok(settings)
}

impl Sample for LoadSaveRigTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Write ragdoll
        let mut data = Vec::new();
        write_object(&load_with_additional_constraint()?, EStreamType::Text, &mut data)?;

        // Read ragdoll back in
        let mut settings = read_object_complete::<RagdollSettings>(&data, &ragdoll_loader::factory())?;

        // Parent joint indices are not stored so need to be calculated again
        ragdoll_loader::calculate_parent_joint_indices(&mut Arc::make_mut(&mut settings).skeleton);

        // Create ragdoll
        self.ragdoll = Some(add_ragdoll(&settings, context)?);
        Ok(())
    }
}
