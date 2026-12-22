// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_stream::rtti;

unported_shape!(MutableCompoundShape, Compound, MutableCompound, MutableCompoundShapeSettings(base.base));

/// Creates a shape that consists of other shapes, which can change later. The children are in [`CompoundShapeSettings`].
#[derive(Clone, Default)]
pub struct MutableCompoundShapeSettings {
    /// The base class of C++.
    pub base: CompoundShapeSettings,
}

rtti!(MutableCompoundShapeSettings, "MutableCompoundShapeSettings": dyn ShapeSettings { ..base });

impl MutableCompoundShape {
    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
