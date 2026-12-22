// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

mod settings;

use super::unported::*;
use crate::*;
pub use settings::HeightFieldShapeSettings;

unported_shape!(HeightFieldShape, HeightField, HeightField, HeightFieldShapeSettings(base));
unported_triangles!(HeightFieldTriangles);

/// `HeightFieldShapeConstants` of C++.
impl HeightFieldShape {
    /// The height of a sample without collision, to make holes.
    pub const NO_COLLISION_VALUE: f32 = f32::MAX;
    /// The largest value of [`HeightFieldShapeSettings::bits_per_sample`].
    pub const MAX_BITS_PER_SAMPLE: u32 = 16;

    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
