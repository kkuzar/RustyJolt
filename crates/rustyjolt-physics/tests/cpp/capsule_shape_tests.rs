// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_physics::*;

/// Creates the shape with this density and user data.
fn create(mut settings: CapsuleShapeSettings) -> Shape {
    settings.base.density = 1234.0;
    settings.base_mut().user_data = 5678;
    let shape = settings.create().unwrap();
    assert_eq!(shape.get_user_data(), 5678);
    shape
}

// CPP: CapsuleShapeTests::TestConstruction
#[test]
fn construction() {
    // Regular capsule
    let shape = create(CapsuleShapeSettings::new(2.0, 1.0, None));
    let capsule = shape.as_capsule().unwrap();
    assert_eq!(capsule.get_radius(), 1.0);
    assert_eq!(capsule.get_half_height_of_cylinder(), 2.0);
    assert_eq!(capsule.base.density, 1234.0);

    // Zero height capsule turns into a sphere
    let shape = create(CapsuleShapeSettings::new(0.0, 2.0, None));
    let sphere = shape.as_sphere().unwrap();
    assert_eq!(sphere.get_radius(), 2.0);
    assert_eq!(sphere.base.density, 1234.0);
}
