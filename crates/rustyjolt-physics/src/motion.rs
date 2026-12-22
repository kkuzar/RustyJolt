// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::{binary_enum, bit_field};
use rustyjolt_stream::{BinaryState, StreamIn, enum_attribute};
use std::io::{Result, Write};

/// If a body is rigid or soft.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EBodyType {
    /// The shape does not change.
    RigidBody,
    /// The vertices move.
    SoftBody,
}

/// If a body moved so little that it can go to sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum ECanSleep {
    CannotSleep,
    CanSleep,
}

/// How a body moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum EMotionType {
    /// Does not move.
    Static,
    /// Moves only with its velocity; forces do nothing.
    Kinematic,
    /// Moves by forces, as a normal object.
    Dynamic,
}

binary_enum!(EMotionType { Static, Kinematic, Dynamic });
enum_attribute!(EMotionType { Static, Kinematic, Dynamic });

/// How well collisions are found at a high velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EMotionQuality {
    /// Moves in steps. This is the cheapest, but a fast body goes through thin objects.
    Discrete,
    /// Casts the shape from the start to the end of the step, with the rotation of the start. The body stops at the
    /// first collision and loses the rest of the step. A long thin body that rotates fast can still go through objects.
    /// To not get stuck, a body always moves a part of its inner radius, so in the end it can go through objects.
    ///
    /// A contact listener can get contacts that do not happen: A hits B, but B already stopped at C.
    LinearCast,
}

binary_enum!(EMotionQuality { Discrete, LinearCast });
enum_attribute!(EMotionQuality { Discrete, LinearCast });

/// If a body that is added becomes active.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EActivation {
    /// Makes the body active.
    Activate,
    /// Does not change the state; an active body stays active.
    DontActivate,
}

/// The directions in which a body can move and the axes around which it can rotate, in world space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EAllowedDOFs(pub u8);

#[allow(missing_docs)]
impl EAllowedDOFs {
    /// Not valid for a body: use a static body.
    pub const NONE: Self = Self(0);
    pub const ALL: Self = Self(0b11_1111);
    pub const TRANSLATION_X: Self = Self(1);
    pub const TRANSLATION_Y: Self = Self(2);
    pub const TRANSLATION_Z: Self = Self(4);
    pub const ROTATION_X: Self = Self(8);
    pub const ROTATION_Y: Self = Self(16);
    pub const ROTATION_Z: Self = Self(32);
    /// Moves along X and Y, and rotates around Z.
    pub const PLANE_2D: Self = Self(Self::TRANSLATION_X.0 | Self::TRANSLATION_Y.0 | Self::ROTATION_Z.0);
}

bit_field!(EAllowedDOFs);
enum_attribute!(EAllowedDOFs(u8));

impl BinaryState for EAllowedDOFs {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.0.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.0.restore_binary_state(stream)
    }
}
