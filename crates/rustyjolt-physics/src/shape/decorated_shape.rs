// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_stream::rtti;
use std::sync::Arc;

/// A child of a shape in the settings of the shape. When both are set, the shape is used. Only the settings are saved with
/// the ObjectStream.
#[derive(Clone, Default)]
pub struct ShapeSource {
    /// The settings of the child.
    pub settings: Option<Arc<dyn ShapeSettings>>,
    /// The child.
    pub shape: Option<Shape>,
}

impl From<Shape> for ShapeSource {
    fn from(shape: Shape) -> Self {
        Self { settings: None, shape: Some(shape) }
    }
}

impl From<Arc<dyn ShapeSettings>> for ShapeSource {
    fn from(settings: Arc<dyn ShapeSettings>) -> Self {
        Self { settings: Some(settings), shape: None }
    }
}

impl<T: ShapeSettings> From<T> for ShapeSource {
    fn from(settings: T) -> Self {
        Self::from(Arc::new(settings) as Arc<dyn ShapeSettings>)
    }
}

impl ShapeSource {
    /// The shape, created from its settings if necessary. `None` when there is neither.
    pub fn get(&self) -> Option<ShapeResult> {
        self.shape.clone().map(Ok).or_else(|| self.settings.as_ref().map(|settings| settings.create()))
    }
}

/// The values that all settings of shapes that change one other shape have.
#[derive(Clone, Default)]
pub struct DecoratedShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The shape to change.
    pub inner: ShapeSource,
}

rtti!(DecoratedShapeSettings, "DecoratedShapeSettings" { ..base, "mInnerShape": inner.settings });

impl DecoratedShapeSettings {
    /// The settings.
    pub fn new(inner: impl Into<ShapeSource>) -> Self {
        Self { base: ShapeSettingsBase::default(), inner: inner.into() }
    }
}
