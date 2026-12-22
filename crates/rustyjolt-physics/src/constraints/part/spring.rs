// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::SpringSettings;

/// Makes a constraint soft. The other parts contain it.
#[derive(Clone, Copy, Debug, Default)]
pub struct SpringPart {}

impl SpringPart {
    /// Makes the constraint hard, with a bias for the velocity.
    pub fn calculate_spring_properties_with_bias(&mut self, bias: f32) {
        todo!()
    }

    /// Makes the constraint soft and returns its new effective mass. `c` is the value of the constraint equation. It is hard
    /// when stiffness and damping are 0.
    pub fn calculate_spring_properties_with_stiffness_and_damping(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        stiffness: f32,
        damping: f32,
    ) -> f32 {
        todo!()
    }

    /// As the function above, with another definition of the spring.
    pub fn calculate_spring_properties_with_frequency_and_damping(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        frequency: f32,
        damping: f32,
    ) -> f32 {
        todo!()
    }

    /// As the function above, with another definition of the spring.
    pub fn calculate_spring_properties_with_mass_normalized_stiffness_and_damping(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        stiffness: f32,
        damping: f32,
    ) -> f32 {
        todo!()
    }

    /// As the function above, with the mode of the settings.
    pub fn calculate_spring_properties_with_settings(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        spring_settings: &SpringSettings,
    ) -> f32 {
        todo!()
    }

    /// If the constraint is soft.
    pub fn is_active(&self) -> bool {
        todo!()
    }

    /// The bias for the velocity after the impulse `total_lambda`.
    pub fn get_bias(&self, total_lambda: f32) -> f32 {
        todo!()
    }
}
