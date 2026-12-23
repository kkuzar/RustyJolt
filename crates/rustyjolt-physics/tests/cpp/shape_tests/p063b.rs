// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{DMat44, DVec3, JPH_PI, Quat};

// CPP: ShapeTests::TestIsValidSubShapeID
#[test]
fn is_valid_sub_shape_id() {
    let shape1 = MutableCompoundShapeSettings::default().create().unwrap();

    let mut shape2_settings = MutableCompoundShapeSettings::default();
    for _ in 0..3 {
        let sphere = Shape::from(SphereShape::new(1.0, None).unwrap());
        shape2_settings.base.add_shape(Vec3::zero(), Quat::identity(), sphere, 0);
    }
    let shape2 = shape2_settings.create().unwrap();
    let (shape1, shape2) = (shape1.as_mutable_compound().unwrap(), shape2.as_mutable_compound().unwrap());

    // Get sub shape IDs of shape 2 and test if they're valid. The last one doesn't exist.
    for index in 0..4 {
        let id = shape2.get_sub_shape_id_from_index(index, SubShapeIDCreator::default()).get_id();
        assert_eq!(shape2.get_sub_shape_index_from_id(id).is_some(), index < 3);

        // Shape 1 has no parts so these sub shape ID's should not be valid
        assert!(shape1.get_sub_shape_index_from_id(id).is_none());
    }
}

// CPP: ShapeTests::TestEmptyMutableCompound
#[test]
fn empty_mutable_compound() {
    // Create empty shape
    let shape = MutableCompoundShapeSettings::default().create().unwrap();
    let compound = shape.as_mutable_compound().unwrap();

    // A non-identity rotation
    let rotation = Quat::rotation(Vec3::replicate(1.0 / 3.0_f32.sqrt()), 0.1 * JPH_PI);

    // Check that local bounding box is a single point
    let point = |p: Vec3| AABox::new(p, p);
    assert_eq!(shape.get_local_bounds(), point(Vec3::zero()));

    // Check that get world space bounds returns a single point
    let position = Vec3::new(100.0, 200.0, 300.0);
    let scale = Vec3::new(1.0, 2.0, 3.0);
    let transform = Mat44::rotation_translation(rotation, position);
    assert_eq!(shape.get_world_space_bounds(transform, scale), point(position));

    // Check that get world space bounds returns a single point for double precision parameters
    let transform = DMat44::rotation_translation(rotation, DVec3::from(position));
    assert_eq!(shape.get_world_space_bounds_d(transform, scale), point(position));

    // Add a shape
    let cube = Shape::from(BoxShape::new(Vec3::replicate(1.0), DEFAULT_CONVEX_RADIUS, None).unwrap());
    compound.add_shape(Vec3::zero(), Quat::identity(), cube, 0, usize::MAX).unwrap();
    assert_eq!(shape.get_local_bounds(), AABox::new(Vec3::replicate(-1.0), Vec3::replicate(1.0)));

    // Remove it again
    compound.remove_shape(0).unwrap();

    // Check that the bounding box has zero size again
    assert_eq!(shape.get_local_bounds(), point(Vec3::zero()));
}
