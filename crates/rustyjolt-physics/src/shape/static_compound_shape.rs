// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_stream::rtti;

unported_shape!(StaticCompoundShape, Compound, StaticCompound, StaticCompoundShapeSettings(base.base));

/// Creates a shape that consists of other shapes and does not change. The children are in [`CompoundShapeSettings`].
#[derive(Clone, Default)]
pub struct StaticCompoundShapeSettings {
    /// The base class of C++.
    pub base: CompoundShapeSettings,
}

rtti!(StaticCompoundShapeSettings, "StaticCompoundShapeSettings": dyn ShapeSettings { ..base });

impl StaticCompoundShape {
    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
