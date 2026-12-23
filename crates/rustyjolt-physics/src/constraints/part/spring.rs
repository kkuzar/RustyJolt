// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{ESpringMode, SpringSettings};
use rustyjolt_math::{JPH_PI, square};

/// Makes a constraint soft. The other parts contain it.
#[derive(Clone, Copy, Debug, Default)]
pub struct SpringPart {
    bias: f32,
    softness: f32,
}

impl SpringPart {
    /// What the axis and the angle part have in common: the effective mass, hard without a spring. `None` when the constraint
    /// must be deactivated.
    #[inline]
    pub(super) fn calculate_effective_mass(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        spring_settings: Option<&SpringSettings>,
    ) -> Option<f32> {
        if inv_effective_mass < f32::MIN_POSITIVE {
            return None;
        }
        Some(match spring_settings {
            Some(settings) => {
                self.calculate_spring_properties_with_settings(delta_time, inv_effective_mass, bias, c, settings)
            }
            None => {
                self.calculate_spring_properties_with_bias(bias);
                1.0 / inv_effective_mass
            }
        })
    }

    /// Makes the constraint hard, with a bias for the velocity.
    #[inline]
    pub fn calculate_spring_properties_with_bias(&mut self, bias: f32) {
        *self = Self { bias, softness: 0.0 };
    }

    /// Makes the constraint soft and returns its new effective mass. `c` is the value of the constraint equation. One of
    /// stiffness and damping must be more than 0.
    #[inline]
    pub fn calculate_spring_properties_with_stiffness_and_damping(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        stiffness: f32,
        damping: f32,
    ) -> f32 {
        debug_assert!(stiffness > 0.0 || damping > 0.0);
        // Soft constraints as in "Reinventing The Spring", Erin Catto, GDC 2011, page 34. The softness (gamma) is divided by the
        // time step, because it belongs to an impulse and not to a force. The implicit Euler integration is always stable, but it
        // damps also when the damping is 0.
        self.softness = 1.0 / (delta_time * (damping + delta_time * stiffness));
        // beta / dt * C, where beta = dt * k / (c + dt * k)
        self.bias = bias + delta_time * stiffness * self.softness * c;
        // K = J M^-1 J^T + softness
        1.0 / (inv_effective_mass + self.softness)
    }

    /// As the function above, with another definition of the spring.
    #[inline]
    pub fn calculate_spring_properties_with_frequency_and_damping(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        frequency: f32,
        damping: f32,
    ) -> f32 {
        debug_assert!(frequency > 0.0);
        let effective_mass = 1.0 / inv_effective_mass;
        let omega = 2.0 * JPH_PI * frequency;
        // Page 45
        let k = effective_mass * square(omega);
        let d = 2.0 * effective_mass * damping * omega;
        self.calculate_spring_properties_with_stiffness_and_damping(delta_time, inv_effective_mass, bias, c, k, d)
    }

    /// As the function above, with another definition of the spring.
    #[inline]
    pub fn calculate_spring_properties_with_mass_normalized_stiffness_and_damping(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        stiffness: f32,
        damping: f32,
    ) -> f32 {
        let (k, d) = (stiffness / inv_effective_mass, damping / inv_effective_mass);
        self.calculate_spring_properties_with_stiffness_and_damping(delta_time, inv_effective_mass, bias, c, k, d)
    }

    /// As the function above, with the mode of the settings. The spring must have stiffness or damping.
    #[inline]
    pub fn calculate_spring_properties_with_settings(
        &mut self,
        delta_time: f32,
        inv_effective_mass: f32,
        bias: f32,
        c: f32,
        spring_settings: &SpringSettings,
    ) -> f32 {
        let calculate = match spring_settings.mode {
            ESpringMode::FrequencyAndDamping => Self::calculate_spring_properties_with_frequency_and_damping,
            ESpringMode::StiffnessAndDamping => Self::calculate_spring_properties_with_stiffness_and_damping,
            ESpringMode::MassNormalizedStiffnessAndDamping => {
                Self::calculate_spring_properties_with_mass_normalized_stiffness_and_damping
            }
        };
        calculate(self, delta_time, inv_effective_mass, bias, c, spring_settings.frequency, spring_settings.damping)
    }

    /// If the constraint is soft.
    #[inline(always)]
    pub fn is_active(&self) -> bool {
        self.softness != 0.0
    }

    /// The bias for the velocity after the impulse `total_lambda`.
    #[inline(always)]
    pub fn get_bias(&self, total_lambda: f32) -> f32 {
        // lambda = -K^-1 (J v + softness * total_lambda + b)
        self.softness * total_lambda + self.bias
    }
}
