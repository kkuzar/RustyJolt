// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::decorated_shape::*;
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// Creates a shape with another center of mass.
#[derive(Clone, Default)]
pub struct OffsetCenterOfMassShapeSettings {
    /// The base class of C++.
    pub base: DecoratedShapeSettings,
    /// How far the center of mass moves.
    pub offset: Vec3,
}

rtti!(OffsetCenterOfMassShapeSettings, "OffsetCenterOfMassShapeSettings": dyn ShapeSettings {
    ..base, "mOffset": offset
});

impl OffsetCenterOfMassShapeSettings {
    /// The settings.
    pub fn new(offset: Vec3, inner: impl Into<ShapeSource>) -> Self {
        Self { base: DecoratedShapeSettings::new(inner), offset }
    }
}

decorated_settings!(OffsetCenterOfMassShapeSettings, OffsetCenterOfMassShape);

/// A shape with another center of mass.
pub struct OffsetCenterOfMassShape {
    base: DecoratedShape,
    offset: Vec3,
}

impl OffsetCenterOfMassShape {
    /// The value before it is restored.
    pub(super) fn empty() -> Self {
        Self { base: DecoratedShape::empty(), offset: Vec3::zero() }
    }

    /// The shape. An error when `offset` is not finite, or `inner` has too many shapes in shapes.
    pub fn new(inner: Shape, offset: Vec3) -> std::result::Result<Self, ShapeError> {
        Self { base: DecoratedShape::new(inner)?, offset }.validated()
    }

    /// A shape with the user data of the settings.
    pub fn from_settings(settings: &OffsetCenterOfMassShapeSettings) -> std::result::Result<Self, ShapeError> {
        Self { base: DecoratedShape::from_settings(&settings.base)?, offset: settings.offset }.validated()
    }

    fn validate(&self) -> std::result::Result<(), ShapeError> {
        // C++ has no test. This is also false for an offset that is not finite
        if is_finite(self.get_center_of_mass()) { Ok(()) } else { Err(ShapeError("Invalid offset".into())) }
    }

    fn validated(self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    /// The shape with its own center of mass.
    pub fn get_inner_shape(&self) -> &Shape {
        &self.base.inner
    }

    /// How far the center of mass moves.
    pub fn get_offset(&self) -> Vec3 {
        self.offset
    }

    fn to_inner(&self, scale: Vec3, center_of_mass_transform: Mat44) -> (Vec3, Mat44) {
        (scale, center_of_mass_transform.pre_translated(-scale * self.offset))
    }

    fn ray_to_inner(&self, ray: &RayCast) -> RayCast {
        RayCast { origin: ray.origin + self.offset, direction: ray.direction }
    }

    fn point_to_inner(&self, point: Vec3) -> Vec3 {
        point + self.offset
    }

    fn cast_to_inner<'a>(&self, cast: &ShapeCast<'a>, scale: Vec3) -> ShapeCast<'a> {
        cast.post_transformed(Mat44::translation(scale * self.offset))
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        register_decorated!(dispatch, OffsetCenterOfMass, as_offset_center_of_mass);
    }
}

impl CustomShape for OffsetCenterOfMassShape {
    decorated_functions!(OffsetCenterOfMass);

    fn get_center_of_mass(&self) -> Vec3 {
        self.base.inner.get_center_of_mass() + self.offset
    }

    fn get_local_bounds(&self) -> AABox {
        let bounds = self.base.inner.get_local_bounds();
        AABox::new(bounds.min - self.offset, bounds.max - self.offset)
    }

    fn get_inner_radius(&self) -> f32 {
        self.base.inner.get_inner_radius()
    }

    fn get_volume(&self) -> f32 {
        self.base.inner.get_volume()
    }

    fn get_mass_properties(&self) -> MassProperties {
        let mut p = self.base.inner.get_mass_properties();
        p.translate(self.offset);
        p
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        self.base.inner.get_surface_normal(id, local_surface_position + self.offset)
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
        let position_com = position_com - rotation * (scale * self.offset);
        (self.base.inner.transformed(position_com, rotation, scale), id)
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
            let position_com = position_com - rotation * (scale * self.offset);
            self.base.inner.collect_transformed_shapes(bounds, position_com, rotation, scale, id, collector, filter);
        }
    }

    fn transform_shape(
        &self,
        _this: &Shape,
        center_of_mass_transform: Mat44,
        collector: &mut TransformedShapeCollector,
    ) {
        // The transform has the scale
        self.base.inner.transform_shape(center_of_mass_transform.pre_translated(-self.offset), collector);
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        self.base.inner.is_valid_scale(scale)
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        self.base.inner.make_scale_valid(scale)
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.base.save_binary_state(self.get_sub_type(), stream)?;
        self.offset.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.base.restore_binary_state(stream)?;
        self.offset.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }
}
