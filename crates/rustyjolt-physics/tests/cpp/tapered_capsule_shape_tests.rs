// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::Vec3;
use rustyjolt_physics::*;

/// Creates the shape with this density and user data.
fn create(mut settings: TaperedCapsuleShapeSettings) -> Shape {
    settings.base.density = 1234.0;
    settings.base_mut().user_data = 5678;
    let shape = settings.create().unwrap();
    assert_eq!(shape.get_user_data(), 5678);
    shape
}

// CPP: TaperedCapsuleShapeTests::TestConstruction
#[test]
fn construction() {
    // Regular tapered capsule
    let shape = create(TaperedCapsuleShapeSettings::new(2.0, 1.0, 3.0, None));
    let tapered = shape.as_tapered_capsule().unwrap();
    assert_eq!(tapered.get_top_radius(), 1.0);
    assert_eq!(tapered.get_bottom_radius(), 3.0);
    assert_eq!(tapered.get_half_height(), 2.0);
    assert_eq!(tapered.base.density, 1234.0);

    // Equal radii turns into a capsule
    let shape = create(TaperedCapsuleShapeSettings::new(2.0, 1.0, 1.0, None));
    let capsule = shape.as_capsule().unwrap();
    assert_eq!(capsule.get_radius(), 1.0);
    assert_eq!(capsule.get_half_height_of_cylinder(), 2.0);
    assert_eq!(capsule.base.density, 1234.0);

    // One sphere containing the other turns into a sphere
    let shape = create(TaperedCapsuleShapeSettings::new(1.0, 2.0, 4.0, None));
    let rotated_translated = shape.as_rotated_translated().unwrap();
    assert_eq!(rotated_translated.get_position(), Vec3::new(0.0, -1.0, 0.0));
    let sphere = rotated_translated.get_inner_shape().as_sphere().unwrap();
    assert_eq!(sphere.get_radius(), 4.0);
    assert_eq!(sphere.base.density, 1234.0);
    assert_eq!(rotated_translated.get_inner_shape().get_user_data(), 5678);

    // Sphere without offset
    let shape = create(TaperedCapsuleShapeSettings::new(0.0, 4.0, 2.0, None));
    let sphere = shape.as_sphere().unwrap();
    assert_eq!(sphere.get_radius(), 4.0);
    assert_eq!(sphere.base.density, 1234.0);
}
