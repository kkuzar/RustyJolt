// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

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
        Self {
            default_steps: [settings.num_velocity_steps, settings.num_position_steps],
            steps: [0; 2],
            apply_default: [false; 2],
            num_on_contact_solved_callbacks: 0,
        }
    }

    fn add(&mut self, overrides: [u32; 2]) {
        for (i, steps) in overrides.into_iter().enumerate() {
            self.steps[i] = self.steps[i].max(steps);
            self.apply_default[i] |= steps == 0;
        }
    }

    /// Uses the overrides of a dynamic body. C++ calls it `operator ()`.
    pub fn add_body(&mut self, body: BodyRef) {
        self.add([body.get_num_velocity_steps_override(), body.get_num_position_steps_override()]);
    }

    /// Uses the overrides of a constraint. C++ calls it `operator ()`.
    pub fn add_constraint(&mut self, constraint: &ConstraintBase) {
        self.add([constraint.num_velocity_steps_override, constraint.num_position_steps_override].map(u32::from));
    }

    /// Counts a contact with [`ContactSettings::report_contact_solved`](crate::ContactSettings::report_contact_solved).
    pub fn mark_on_contact_solved_callback(&mut self) {
        self.num_on_contact_solved_callbacks += 1;
    }

    /// Uses the default when an object without override needs it. Call it before the functions below.
    pub fn finalize(&mut self) {
        for i in 0..2 {
            if self.apply_default[i] {
                self.steps[i] = self.steps[i].max(self.default_steps[i]);
            }
        }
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
