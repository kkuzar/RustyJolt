// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::binary_enum;
use rustyjolt_stream::{binary_state, enum_attribute, rtti};

/// How a spring is defined.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ESpringMode {
    /// Frequency and damping.
    #[default]
    FrequencyAndDamping,
    /// Stiffness and damping.
    StiffnessAndDamping,
    /// Stiffness and damping divided by the mass or inertia, also known as acceleration mode. The spring does not depend
    /// on the mass.
    MassNormalizedStiffnessAndDamping,
}

binary_enum!(ESpringMode { FrequencyAndDamping, StiffnessAndDamping, MassNormalizedStiffnessAndDamping });
enum_attribute!(ESpringMode { FrequencyAndDamping, StiffnessAndDamping, MassNormalizedStiffnessAndDamping });

/// A linear or angular spring.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpringSettings {
    /// What [`frequency`](Self::frequency) and [`damping`](Self::damping) are.
    pub mode: ESpringMode,
    /// The frequency (unit: Hz), or in the two other modes the stiffness, `mStiffness` in C++. The constraint is hard when
    /// it is 0 or less.
    ///
    /// The stiffness `k` is that of the force `-k * x - c * v` (unit: N/m, or N m/rad for an angular spring). It is a large
    /// number: about `mass * gravity / change of the length`. The mass normalized force is multiplied by the effective
    /// mass of the constraint (unit: 1/s^2).
    pub frequency: f32,
    /// The ratio of damping: 0 is none and 1 is critical. In the two other modes it is `c` of the force.
    ///
    /// Without damping the spring still loses energy, so that the simulation does not explode.
    pub damping: f32,
}

binary_state!(SpringSettings { mode, frequency, damping });
rtti!(SpringSettings, "SpringSettings" { "mMode": mode, "mFrequency": frequency, "mDamping": damping });

impl SpringSettings {
    /// A spring.
    pub const fn new(mode: ESpringMode, frequency_or_stiffness: f32, damping: f32) -> Self {
        Self { mode, frequency: frequency_or_stiffness, damping }
    }

    /// If the frequency or stiffness is valid. If not, the spring is hard.
    pub fn has_stiffness(&self) -> bool {
        self.frequency > 0.0
    }

    /// If the spring has stiffness or damping. If not, the constraint is hard.
    pub fn has_stiffness_or_damping(&self) -> bool {
        self.frequency > 0.0 || (self.mode != ESpringMode::FrequencyAndDamping && self.damping > 0.0)
    }
}
