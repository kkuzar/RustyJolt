// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `PathConstraintTests.cpp`.

use crate::common::*;
use rustyjolt_math::Vec3;
use rustyjolt_physics::{PathConstraintPath, PathConstraintPathHermite};

// A straight line using a hermite spline
// CPP: PathConstraintTests::TestPathConstraintPathHermite
#[test]
fn test_path_constraint_path_hermite() {
    // At t = 0.1 this spline has a local minimum at 0.7, which breaks Newton Raphson without the bisection first
    let p1 = Vec3::new(1424.96313, 468.565399, 483.655975);
    let t1 = Vec3::new(61.4222832, 42.8926392, -1.70530257e-13);
    let n1 = Vec3::new(0.0, 0.0, 1.0);
    let p2 = Vec3::new(1445.20105, 482.364319, 483.655975);
    let t2 = Vec3::new(20.2380009, 13.7989082, -5.68434189e-14);
    let n2 = Vec3::new(0.0, 0.0, 1.0);

    let mut path = PathConstraintPathHermite::default();
    path.add_point(p1, t1, n1);
    path.add_point(p2, t2, n2);

    // Positions before and after the line return 0 and 1
    let before_start = path.get_closest_point(p1 - 0.01 * t1, 0.0);
    assert!(before_start == 0.0);
    let after_end = path.get_closest_point(p2 + 0.01 * t2, 0.0);
    assert!(after_end == 1.0);

    for i in 0..=10 {
        let fraction = 0.1 * i as f32;
        let pos = path.get_point_on_path(fraction).position;
        let closest_fraction = path.get_closest_point(pos, 0.0);
        assert_approx!(fraction, closest_fraction, 1.0e-4);
    }
}
