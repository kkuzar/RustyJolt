// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{std_max, std_min};
use rustyjolt_stream::LinearCurve;

fn assert_approx(a: f32, b: f32) {
    assert!((b - a).abs() <= 1.0e-6, "{a} is not close to {b}");
}

// CPP: LinearCurveTest::Test0PointCurve
#[test]
fn test_0_point_curve() {
    let curve = LinearCurve::default();

    assert_eq!(curve.get_value(1.0), 0.0);
}

// CPP: LinearCurveTest::Test1PointCurve
#[test]
fn test_1_point_curve() {
    let mut curve = LinearCurve::default();
    curve.add_point(1.0, 20.0);

    assert_eq!(curve.get_value(0.9), 20.0);
    assert_eq!(curve.get_value(1.0), 20.0);
    assert_eq!(curve.get_value(1.1), 20.0);
}

// CPP: LinearCurveTest::Test2PointCurve
#[test]
fn test_2_point_curve() {
    let mut curve = LinearCurve::default();
    curve.add_point(-1.0, 40.0);
    curve.add_point(-3.0, 20.0);
    curve.sort();

    assert_approx(curve.get_value(-3.1), 20.0);
    assert_approx(curve.get_value(-3.0), 20.0);
    assert_approx(curve.get_value(-2.0), 30.0);
    assert_approx(curve.get_value(-1.0), 40.0);
    assert_approx(curve.get_value(-0.9), 40.0);
}

// CPP: LinearCurveTest::Test3PointCurve
#[test]
fn test_3_point_curve() {
    let mut curve = LinearCurve::default();
    curve.add_point(1.0, 20.0);
    curve.add_point(5.0, 60.0);
    curve.add_point(3.0, 40.0);
    curve.sort();

    assert_approx(curve.get_value(0.9), 20.0);
    assert_approx(curve.get_value(1.0), 20.0);
    assert_approx(curve.get_value(2.0), 30.0);
    assert_approx(curve.get_value(3.0), 40.0);
    assert_approx(curve.get_value(4.0), 50.0);
    assert_approx(curve.get_value(5.0), 60.0);
    assert_approx(curve.get_value(5.1), 60.0);
}

// CPP: LinearCurveTest::TestValueBetweenPoints
#[test]
fn test_value_between_points() {
    // Without clamping, round off makes the interpolation evaluate to -/+1.2e-7 at x = 1
    for y1 in [1.25, -1.25] {
        let mut curve = LinearCurve::default();
        curve.add_point(0.03, y1);
        curve.add_point(1.0, 0.0);

        assert_eq!(curve.get_value(1.0), 0.0);
        for i in 3..=100 {
            let y = curve.get_value(0.01 * i as f32);
            assert!(y >= std_min(y1, 0.0));
            assert!(y <= std_max(y1, 0.0));
        }
    }
}
