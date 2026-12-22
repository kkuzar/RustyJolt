// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// Use the X component when swizzling.
pub const SWIZZLE_X: usize = 0;
/// Use the Y component when swizzling.
pub const SWIZZLE_Y: usize = 1;
/// Use the Z component when swizzling.
pub const SWIZZLE_Z: usize = 2;
/// Use the W component when swizzling.
pub const SWIZZLE_W: usize = 3;
/// The value of this component does not matter. It is Z, like the hidden fourth component of `Vec3`.
pub const SWIZZLE_UNUSED: usize = 2;
