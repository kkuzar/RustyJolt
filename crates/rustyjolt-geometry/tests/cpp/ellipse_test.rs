// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_geometry::Ellipse;
use rustyjolt_math::{Float2, Vec3, square};

// CPP: EllipseTest::TestEllipseIsInside
#[test]
fn test_ellipse_is_inside() {
    let e = Ellipse::new(1.0, 2.0);

    assert!(e.is_inside(Float2::new(0.1, 0.1)));

    assert!(!e.is_inside(Float2::new(2.0, 0.0)));
}

// CPP: EllipseTest::TestEllipseClosestPoint
#[test]
fn test_ellipse_closest_point() {
    let e = Ellipse::new(1.0, 2.0);
    assert_eq!(e.get_closest_point(Float2::new(2.0, 0.0)), Float2::new(1.0, 0.0));
    assert_eq!(e.get_closest_point(Float2::new(-2.0, 0.0)), Float2::new(-1.0, 0.0));
    assert_eq!(e.get_closest_point(Float2::new(0.0, 4.0)), Float2::new(0.0, 2.0));
    assert_eq!(e.get_closest_point(Float2::new(0.0, -4.0)), Float2::new(0.0, -2.0));

    let e2 = Ellipse::new(2.0, 2.0);
    let sqrt2 = 2.0_f32.sqrt();
    assert_approx!(e2.get_closest_point(Float2::new(4.0, 4.0)), Float2::new(sqrt2, sqrt2));
}

// CPP: EllipseTest::TestEllipseClosestPointFarAway
#[test]
fn test_ellipse_closest_point_far_away() {
    // For a point this far away, (t + a^2)^3 in the derivative of g(t) used to overflow to infinity, the derivative
    // became 0 and t became NaN, after which the Newton Raphson iteration never terminated.
    let e = Ellipse::new(1.0, 1.0);
    let sqrt_half = 0.5_f32.sqrt();
    assert_approx!(e.get_closest_point(Float2::new(1.0e13, 0.0)), Float2::new(1.0, 0.0));
    assert_approx!(e.get_closest_point(Float2::new(0.0, -1.0e13)), Float2::new(0.0, -1.0));
    assert_approx!(e.get_closest_point(Float2::new(-1.0e20, 1.0e20)), Float2::new(-sqrt_half, sqrt_half));

    let e2 = Ellipse::new(0.5, 0.25);
    assert_approx!(e2.get_closest_point(Float2::new(1.0e13, 0.0)), Float2::new(0.5, 0.0));
    assert_approx!(e2.get_closest_point(Float2::new(0.0, 1.0e13)), Float2::new(0.0, 0.25));

    // For a point far away the closest point is the point where the normal is parallel to the point
    let c = e2.get_closest_point(Float2::new(3.0e12, 4.0e12));
    assert_approx!(square(c.x / 0.5) + square(c.y / 0.25), 1.0, 1.0e-5);
    let n = e2.get_normal(c);
    assert_approx!(Vec3::new(n.x, n.y, 0.0).normalized(), Vec3::new(0.6, 0.8, 0.0), 1.0e-5);
}

// CPP: EllipseTest::TestEllipseClosestPointNaN
#[test]
fn test_ellipse_closest_point_nan() {
    // Check that the algorithm terminates with a NaN input
    let e = Ellipse::new(1.0, 1.0);
    let c = e.get_closest_point(Float2::new(f32::NAN, 0.0));
    assert!(c.x.is_nan());
    assert_eq!(c.y, 0.0);

    let c = e.get_closest_point(Float2::new(0.0, f32::NAN));
    assert_eq!(c.x, 0.0);
    assert!(c.y.is_nan());
}
