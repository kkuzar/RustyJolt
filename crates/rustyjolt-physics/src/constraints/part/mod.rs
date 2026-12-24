// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The parts of which the constraints consist. Each removes or links some degrees of freedom.

mod angle;
mod axis;
mod body_frame;
mod dual_axis;
mod gear;
mod hinge_rotation;
mod independent_axis;
mod point;
mod rack_and_pinion;
mod rotation_euler;
mod spring;
mod swing_twist;
mod velocity_pair;

pub use angle::*;
pub use axis::*;
pub(crate) use body_frame::*;
pub use dual_axis::*;
pub use gear::*;
pub use hinge_rotation::*;
pub(crate) use independent_axis::inertia_rotation;
pub use independent_axis::*;
pub use point::*;
pub use rack_and_pinion::*;
pub use rotation_euler::*;
pub use spring::*;
pub use swing_twist::*;
pub use velocity_pair::*;
