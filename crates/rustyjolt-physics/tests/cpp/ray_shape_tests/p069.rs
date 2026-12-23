// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;

/// A hull of a box that is off center, so that its center of mass is not zero.
fn box_hull() -> Shape {
    let mut points = Vec::new();
    for x in [-2.0, 3.0] {
        for y in [-4.0, 5.0] {
            points.extend([-6.0, 7.0].map(|z| Vec3::new(x, y, z)));
        }
    }
    ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create().unwrap()
}

// CPP: RayShapeTests::TestScaledShapeRay
#[test]
fn scaled_shape_ray() {
    let hull = box_hull();
    let v = Vec3::new;

    // Scale the hull
    let shape1 = Shape::from(ScaledShape::new(hull.clone(), v(2.0, 3.0, 4.0)).unwrap());
    test_ray_helper(shape1.clone(), v(-4.0, 0.0, 0.0), v(6.0, 0.0, 0.0));
    test_ray_helper(shape1.clone(), v(0.0, -12.0, 0.0), v(0.0, 15.0, 0.0));
    test_ray_helper(shape1, v(0.0, 0.0, -24.0), v(0.0, 0.0, 28.0));

    // Scale the hull and turn it inside out
    let shape2 = Shape::from(ScaledShape::new(hull, v(-2.0, 3.0, 4.0)).unwrap());
    test_ray_helper(shape2.clone(), v(-6.0, 0.0, 0.0), v(4.0, 0.0, 0.0));
    test_ray_helper(shape2.clone(), v(0.0, -12.0, 0.0), v(0.0, 15.0, 0.0));
    test_ray_helper(shape2, v(0.0, 0.0, -24.0), v(0.0, 0.0, 28.0));
}

/// Rays against two boxes in a compound, which `create` makes from their positions, rotations and shape.
fn compound_ray(create: fn([(Vec3, Quat); 2], Shape) -> Shape) {
    let hull = box_hull();
    let v = Vec3::new;

    // Off center, so that the center of mass is not zero
    let position1 = v(10.0, 20.0, 30.0);
    let rotation1 = Quat::rotation(Vec3::axis_x(), 0.1 * JPH_PI) * Quat::rotation(Vec3::axis_y(), 0.2 * JPH_PI);
    let position2 = v(40.0, 50.0, 60.0);
    let rotation2 = Quat::rotation(Vec3::axis_z(), 0.3 * JPH_PI);

    let compound = create([(position1, rotation1), (position2, rotation2)], hull);

    for (position, rotation) in [(position1, rotation1), (position2, rotation2)] {
        for (a, b) in [
            (v(-2.0, 0.0, 0.0), v(3.0, 0.0, 0.0)),
            (v(0.0, -4.0, 0.0), v(0.0, 5.0, 0.0)),
            (v(0.0, 0.0, -6.0), v(0.0, 0.0, 7.0)),
        ] {
            test_ray_helper(compound.clone(), position + rotation * a, position + rotation * b);
        }
    }
}

// CPP: RayShapeTests::TestStaticCompoundShapeRay
#[test]
fn static_compound_shape_ray() {
    compound_ray(|children, hull| {
        let mut settings = StaticCompoundShapeSettings::default();
        children.iter().for_each(|&(p, r)| settings.base.add_shape(p, r, hull.clone(), 0));
        settings.create().unwrap()
    });
}

// CPP: RayShapeTests::TestMutableCompoundShapeRay
#[test]
fn mutable_compound_shape_ray() {
    compound_ray(|children, hull| {
        let mut settings = MutableCompoundShapeSettings::default();
        children.iter().for_each(|&(p, r)| settings.base.add_shape(p, r, hull.clone(), 0));
        settings.create().unwrap()
    });
}
