// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::decorated_shape::*;
use crate::shape::scale_helpers::*;
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3, sign};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// How exact a rotation must be.
pub(super) const ROTATION_TOLERANCE: f32 = 1.0e-5;

/// Creates a shape that is rotated and moved.
#[derive(Clone)]
pub struct RotatedTranslatedShapeSettings {
    /// The base class of C++.
    pub base: DecoratedShapeSettings,
    /// The position of the inner shape.
    pub position: Vec3,
    /// The rotation of the inner shape.
    pub rotation: Quat,
}

rtti!(RotatedTranslatedShapeSettings, "RotatedTranslatedShapeSettings": dyn ShapeSettings {
    ..base, "mPosition": position, "mRotation": rotation
});

impl Default for RotatedTranslatedShapeSettings {
    fn default() -> Self {
        Self { base: DecoratedShapeSettings::default(), position: Vec3::zero(), rotation: Quat::identity() }
    }
}

impl RotatedTranslatedShapeSettings {
    /// The settings.
    pub fn new(position: Vec3, rotation: Quat, inner: impl Into<ShapeSource>) -> Self {
        Self { base: DecoratedShapeSettings::new(inner), position, rotation }
    }
}

decorated_settings!(RotatedTranslatedShapeSettings, RotatedTranslatedShape);

/// A shape that is rotated and moved.
pub struct RotatedTranslatedShape {
    base: DecoratedShape,
    is_rotation_identity: bool,
    center_of_mass: Vec3,
    rotation: Quat,
}

impl RotatedTranslatedShape {
    /// The value before it is restored.
    pub(super) fn empty() -> Self {
        Self {
            base: DecoratedShape::empty(),
            is_rotation_identity: true,
            center_of_mass: Vec3::zero(),
            rotation: Quat::identity(),
        }
    }

    /// The shape. An error when `rotation` is not normalized, or `inner` has too many shapes in shapes.
    pub fn new(position: Vec3, rotation: Quat, inner: Shape) -> std::result::Result<Self, ShapeError> {
        Self::from_base(DecoratedShape::new(inner)?, position, rotation, ROTATION_TOLERANCE)
    }

    /// A shape with the user data of the settings.
    pub fn from_settings(settings: &RotatedTranslatedShapeSettings) -> std::result::Result<Self, ShapeError> {
        Self::with_tolerance(settings, ROTATION_TOLERANCE)
    }

    /// See [`Shape::scale_shape`].
    pub(super) fn with_tolerance(
        settings: &RotatedTranslatedShapeSettings,
        tolerance: f32,
    ) -> std::result::Result<Self, ShapeError> {
        let base = DecoratedShape::from_settings(&settings.base)?;
        Self::from_base(base, settings.position, settings.rotation, tolerance)
    }

    fn from_base(
        base: DecoratedShape,
        position: Vec3,
        rotation: Quat,
        tolerance: f32,
    ) -> std::result::Result<Self, ShapeError> {
        let mut shape = Self { base, is_rotation_identity: false, center_of_mass: position, rotation };
        shape.validate_with(tolerance)?;
        // The position is not stored, because everything is relative to the center of mass
        shape.center_of_mass = position + rotation * shape.base.inner.get_center_of_mass();
        shape.validate_with(tolerance)?; // The sum can overflow
        Ok(shape)
    }

    /// For a file. As in C++, the rotation can be inexact, because [`Shape::scale_shape`] makes such shapes.
    fn validate(&mut self) -> std::result::Result<(), ShapeError> {
        self.validate_with(f32::MAX)
    }

    /// Tests the values and compares the rotation with the identity.
    fn validate_with(&mut self, tolerance: f32) -> std::result::Result<(), ShapeError> {
        // C++ only asserts
        if !self.rotation.is_normalized(tolerance) {
            return Err(ShapeError("Rotation needs to be normalized!".into()));
        }
        if !is_finite(self.center_of_mass) {
            return Err(ShapeError("Invalid position".into()));
        }
        self.is_rotation_identity = self.rotation.is_close(Quat::identity(), 1.0e-12);
        Ok(())
    }

    /// The shape without the rotation and translation.
    pub fn get_inner_shape(&self) -> &Shape {
        &self.base.inner
    }

    /// The rotation of the inner shape.
    pub fn get_rotation(&self) -> Quat {
        self.rotation
    }

    /// The position of the inner shape.
    pub fn get_position(&self) -> Vec3 {
        self.center_of_mass - self.rotation * self.base.inner.get_center_of_mass()
    }

    /// Brings a scale to the space of the inner shape.
    #[inline(always)] // For speed: called for each query of the shape
    pub fn transform_scale(&self, scale: Vec3) -> Vec3 {
        // A uniform scale stays the same
        if self.is_rotation_identity || is_uniform_scale(scale) { scale } else { rotate_scale(self.rotation, scale) }
    }

    #[inline(always)] // For speed: it returns a matrix
    fn to_inner(&self, scale: Vec3, center_of_mass_transform: Mat44) -> (Vec3, Mat44) {
        (self.transform_scale(scale), center_of_mass_transform * Mat44::rotation(self.rotation))
    }

    fn ray_to_inner(&self, ray: &RayCast) -> RayCast {
        ray.transformed(Mat44::rotation(self.rotation.conjugated()))
    }

    fn point_to_inner(&self, point: Vec3) -> Vec3 {
        Mat44::rotation(self.rotation.conjugated()) * point
    }

    fn cast_to_inner<'a>(&self, cast: &ShapeCast<'a>, _scale: Vec3) -> ShapeCast<'a> {
        cast.post_transformed(Mat44::rotation(self.rotation).transposed_3x3())
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        register_decorated!(dispatch, RotatedTranslated, as_rotated_translated);

        // Both shapes at once: the filter does not see a pair with only one inner shape
        let this = EShapeSubType::RotatedTranslated;
        dispatch.register_collide_shape(
            this,
            this,
            |shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, collector, filter| {
                let Some(shape1) = shape1.as_rotated_translated() else { return };
                let Some(shape2) = shape2.as_rotated_translated() else { return };
                let (scale1, transform1) = shape1.to_inner(scale1, *transform1);
                let (scale2, transform2) = shape2.to_inner(scale2, *transform2);
                CollisionDispatch::collide_shape_vs_shape(
                    &shape1.base.inner,
                    &shape2.base.inner,
                    scale1,
                    scale2,
                    &transform1,
                    &transform2,
                    id1,
                    id2,
                    settings,
                    collector,
                    filter,
                );
            },
        );
        dispatch.register_cast_shape(
            this,
            this,
            |cast, settings, shape, scale, filter, transform2, id1, id2, collector| {
                let Some(shape1) = cast.shape.as_rotated_translated() else { return };
                let Some(shape2) = shape.as_rotated_translated() else { return };
                let inverse2 = Mat44::rotation(shape2.rotation).transposed_3x3();
                let (scale1, start) = shape1.to_inner(cast.scale, inverse2 * cast.center_of_mass_start);
                let cast = ShapeCast::new(&shape1.base.inner, scale1, start, inverse2.multiply_3x3(cast.direction));
                let (scale, transform2) = shape2.to_inner(scale, *transform2);
                CollisionDispatch::cast_shape_vs_shape_local_space(
                    &cast,
                    settings,
                    &shape2.base.inner,
                    scale,
                    filter,
                    &transform2,
                    id1,
                    id2,
                    collector,
                );
            },
        );
    }
}

impl CustomShape for RotatedTranslatedShape {
    decorated_functions!(RotatedTranslated);

    fn get_center_of_mass(&self) -> Vec3 {
        self.center_of_mass
    }

    fn get_local_bounds(&self) -> AABox {
        self.base.inner.get_local_bounds().transformed(Mat44::rotation(self.rotation))
    }

    fn get_inner_radius(&self) -> f32 {
        self.base.inner.get_inner_radius()
    }

    fn get_volume(&self) -> f32 {
        self.base.inner.get_volume()
    }

    fn get_mass_properties(&self) -> MassProperties {
        let mut p = self.base.inner.get_mass_properties();
        // An overflow, for example from a wrong file, stays infinite: the product of matrices asserts against it
        if (0..3).all(|c| is_finite(p.inertia.get_column3(c))) {
            p.rotate(Mat44::rotation(self.rotation));
        }
        p
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        let transform = Mat44::rotation(self.rotation.conjugated());
        let normal = self.base.inner.get_surface_normal(id, transform * local_surface_position);
        transform.multiply_3x3_transposed(normal)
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
        let direction = Mat44::rotation(self.rotation).multiply_3x3_transposed(direction);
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
        let (rotation, scale) = (rotation * self.rotation, self.transform_scale(scale));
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
            let (rotation, scale) = (rotation * self.rotation, self.transform_scale(scale));
            self.base.inner.collect_transformed_shapes(bounds, position_com, rotation, scale, id, collector, filter);
        }
    }

    fn transform_shape(
        &self,
        _this: &Shape,
        center_of_mass_transform: Mat44,
        collector: &mut TransformedShapeCollector,
    ) {
        self.base.inner.transform_shape(center_of_mass_transform * Mat44::rotation(self.rotation), collector);
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        if is_zero_scale(scale) {
            return false;
        }
        if self.is_rotation_identity || is_uniform_scale(scale) {
            return self.base.inner.is_valid_scale(scale);
        }
        can_scale_be_rotated(self.rotation, scale) && self.base.inner.is_valid_scale(rotate_scale(self.rotation, scale))
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        if self.is_rotation_identity || is_uniform_scale(scale) {
            return self.base.inner.make_scale_valid(scale);
        }
        if can_scale_be_rotated(self.rotation, scale) {
            let inner_scale = self.base.inner.make_scale_valid(rotate_scale(self.rotation, scale));
            return rotate_scale(self.rotation.conjugated(), inner_scale);
        }
        let abs_uniform_scale = make_uniform_scale(scale.abs());
        let uniform_scale = scale.get_sign() * abs_uniform_scale;
        if can_scale_be_rotated(self.rotation, uniform_scale) {
            return uniform_scale;
        }
        sign(scale.get_x()) * abs_uniform_scale
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.base.save_binary_state(self.get_sub_type(), stream)?;
        self.center_of_mass.save_binary_state(stream)?;
        self.rotation.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.base.restore_binary_state(stream)?;
        self.center_of_mass.restore_binary_state(stream)?;
        self.rotation.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }
}
