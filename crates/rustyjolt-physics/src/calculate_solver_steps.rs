// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::{BodyRef, ConstraintBase, PhysicsSettings};

/// Finds the number of iterations for an island: the highest of its bodies and constraints.
#[derive(Clone, Debug)]
pub struct CalculateSolverSteps {
    default_steps: [u32; 2],
    /// Velocity and position.
    steps: [u32; 2],
    apply_default: [bool; 2],
    num_on_contact_solved_callbacks: u32,
}

impl CalculateSolverSteps {
    /// For a new island.
    pub fn new(settings: &PhysicsSettings) -> Self {
        todo!()
    }

    /// Uses the overrides of a dynamic body. C++ calls it `operator ()`.
    pub fn add_body(&mut self, body: BodyRef) {
        todo!()
    }

    /// Uses the overrides of a constraint. C++ calls it `operator ()`.
    pub fn add_constraint(&mut self, constraint: &ConstraintBase) {
        todo!()
    }

    /// Counts a contact with [`ContactSettings::report_contact_solved`](crate::ContactSettings::report_contact_solved).
    pub fn mark_on_contact_solved_callback(&mut self) {
        todo!()
    }

    /// Uses the default when an object without override needs it. Call it before the functions below.
    pub fn finalize(&mut self) {
        todo!()
    }

    /// The number of velocity iterations.
    pub fn get_num_velocity_steps(&self) -> u32 {
        self.steps[0]
    }

    /// The number of position iterations.
    pub fn get_num_position_steps(&self) -> u32 {
        self.steps[1]
    }

    /// The number of contacts to report.
    pub fn get_num_on_contact_solved_callbacks(&self) -> u32 {
        self.num_on_contact_solved_callbacks
    }
}
