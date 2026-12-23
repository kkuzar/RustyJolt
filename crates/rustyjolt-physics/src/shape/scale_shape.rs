// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::scale_helpers::is_zero_scale;
use crate::*;
use rustyjolt_math::{Mat44, Vec3};

impl Shape {
    /// A shape with this scale, also for a scale that [`Self::is_valid_scale`] does not allow: the scale then goes to the
    /// children, and each gets the closest one that it can have. The result is then a compound without the user data of this
    /// shape. A scale that is 0 in one direction or not finite is an error. When the directions differ very much, about 1 to
    /// 1000, a rotation can be inexact: as in C++, debug builds assert, and others return a shape that is not exact.
    pub fn scale_shape(&self, scale: Vec3) -> ShapeResult {
        let is_unit = |scale: Vec3| scale.is_close(Vec3::one(), 1.0e-12);
        if is_zero_scale(scale) {
            return Err(ShapeError("Can't use zero scale!".into()));
        }
        if self.is_valid_scale(scale) {
            return if is_unit(scale) { Ok(self.clone()) } else { Ok(ScaledShape::new(self.clone(), scale)?.into()) };
        }

        let mut leaves = AllHitCollisionCollector::default();
        self.transform_shape(Mat44::scale(scale) * Mat44::translation(self.get_center_of_mass()), &mut leaves);
        let mut compound = StaticCompoundShapeSettings::default();
        for leaf in leaves.hits {
            let (scale, rotation) = (leaf.get_shape_scale(), leaf.shape_rotation);
            let Some(mut shape) = leaf.shape else { continue };
            // The scale is not finite, or the transform overflows
            if !rotation.is_normalized(f32::MAX) {
                return Err(ShapeError("Invalid scale".into()));
            }
            if !is_unit(scale) {
                shape = ScaledShape::new(shape, scale)?.into();
            }
            let position = Vec3::from(leaf.shape_position_com) - rotation * shape.get_center_of_mass();
            compound.base.add_shape(position, rotation, shape, 0);
        }
        compound.create_with_tolerance(f32::MAX) // C++ only asserts
    }
}
