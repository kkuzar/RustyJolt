// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::decorated_shape::*;
use crate::shape::scale_helpers::is_zero_scale;
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// Creates a shape with a scale.
#[derive(Clone)]
pub struct ScaledShapeSettings {
    /// The base class of C++.
    pub base: DecoratedShapeSettings,
    /// The scale, in the local space of the inner shape.
    pub scale: Vec3,
}

rtti!(ScaledShapeSettings, "ScaledShapeSettings": dyn ShapeSettings {
    ..base, "mScale": scale
});

impl Default for ScaledShapeSettings {
    fn default() -> Self {
        Self { base: DecoratedShapeSettings::default(), scale: Vec3::one() }
    }
}

impl ScaledShapeSettings {
    /// The settings.
    pub fn new(inner: impl Into<ShapeSource>, scale: Vec3) -> Self {
        Self { base: DecoratedShapeSettings::new(inner), scale }
    }
}

decorated_settings!(ScaledShapeSettings, ScaledShape);

/// A shape with a scale.
pub struct ScaledShape {
    base: DecoratedShape,
    scale: Vec3,
}

impl ScaledShape {
    /// The value before it is restored.
    pub(super) fn empty() -> Self {
        Self { base: DecoratedShape::empty(), scale: Vec3::one() }
    }

    /// The shape. An error when a component of `scale` is almost 0, or `inner` has too many shapes in shapes.
    pub fn new(inner: Shape, scale: Vec3) -> std::result::Result<Self, ShapeError> {
        Self { base: DecoratedShape::new(inner)?, scale }.validated()
    }

    /// A shape with the user data of the settings.
    pub fn from_settings(settings: &ScaledShapeSettings) -> std::result::Result<Self, ShapeError> {
        Self { base: DecoratedShape::from_settings(&settings.base)?, scale: settings.scale }.validated()
    }

    fn validate(&self) -> std::result::Result<(), ShapeError> {
        if is_zero_scale(self.scale) {
            return Err(ShapeError("Can't use zero scale!".into()));
        }
        // C++ has no test. This is also false for a scale that is not finite
        if !is_finite(self.get_center_of_mass()) {
            return Err(ShapeError("Invalid scale".into()));
        }
        Ok(())
    }

    fn validated(self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    /// The shape without the scale.
    pub fn get_inner_shape(&self) -> &Shape {
        &self.base.inner
    }

    /// The scale.
    pub fn get_scale(&self) -> Vec3 {
        self.scale
    }

    fn to_inner(&self, scale: Vec3, center_of_mass_transform: Mat44) -> (Vec3, Mat44) {
        (scale * self.scale, center_of_mass_transform)
    }

    fn ray_to_inner(&self, ray: &RayCast) -> RayCast {
        let inv_scale = self.scale.reciprocal();
        RayCast { origin: inv_scale * ray.origin, direction: inv_scale * ray.direction }
    }

    fn point_to_inner(&self, point: Vec3) -> Vec3 {
        self.scale.reciprocal() * point
    }

    fn cast_to_inner<'a>(&self, cast: &ShapeCast<'a>, _scale: Vec3) -> ShapeCast<'a> {
        *cast
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        register_decorated!(dispatch, Scaled, as_scaled);
    }
}

impl CustomShape for ScaledShape {
    decorated_functions!(Scaled);

    fn get_center_of_mass(&self) -> Vec3 {
        self.scale * self.base.inner.get_center_of_mass()
    }

    fn get_local_bounds(&self) -> AABox {
        self.base.inner.get_local_bounds().scaled(self.scale)
    }

    fn get_inner_radius(&self) -> f32 {
        self.scale.reduce_min() * self.base.inner.get_inner_radius()
    }

    fn get_volume(&self) -> f32 {
        (self.scale.get_x() * self.scale.get_y() * self.scale.get_z()).abs() * self.base.inner.get_volume()
    }

    fn get_mass_properties(&self) -> MassProperties {
        let mut p = self.base.inner.get_mass_properties();
        p.scale(self.scale);
        p
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        let normal = self.base.inner.get_surface_normal(id, local_surface_position / self.scale);

        // A matrix M transforms a normal with (M^-1)^T. Here M is diagonal, so that is 1 / scale.
        (normal / self.scale).normalized()
    }

    fn get_supporting_face(
        &self,
        id: SubShapeID,
        direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        let (scale, transform) = self.to_inner(scale, center_of_mass_transform);
        self.base.inner.get_supporting_face(id, direction, scale, transform, vertices);
    }

    fn get_sub_shape_transformed_shape(
        &self,
        _this: &Shape,
        id: SubShapeID,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> (TransformedShape, SubShapeID) {
        // No bits of the ID are for this shape
        (self.base.inner.transformed(position_com, rotation, scale * self.scale), id)
    }

    fn collect_transformed_shapes(
        &self,
        this: &Shape,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
        id: SubShapeIDCreator,
        collector: &mut TransformedShapeCollector,
        filter: ShapeFilterArg,
    ) {
        if filter.should_collide(this, id.get_id()) {
            let (inner, scale) = (&self.base.inner, scale * self.scale);
            inner.collect_transformed_shapes(bounds, position_com, rotation, scale, id, collector, filter);
        }
    }

    fn transform_shape(
        &self,
        _this: &Shape,
        center_of_mass_transform: Mat44,
        collector: &mut TransformedShapeCollector,
    ) {
        self.base.inner.transform_shape(center_of_mass_transform * Mat44::scale(self.scale), collector);
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        self.base.inner.is_valid_scale(scale * self.scale)
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        self.base.inner.make_scale_valid(self.scale * scale) / self.scale
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.base.save_binary_state(self.get_sub_type(), stream)?;
        self.scale.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.base.restore_binary_state(stream)?;
        self.scale.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }
}
