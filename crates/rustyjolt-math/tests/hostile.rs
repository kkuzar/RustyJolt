// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Values that damaged saved data can give.

use rustyjolt_math::center_angle_around_zero;

#[test]
fn an_angle_that_the_loop_cannot_change() {
    // A damaged limit of a hinge constraint came here and the step did not end
    for angle in [f32::MAX, -1.0e38, f32::INFINITY, f32::NEG_INFINITY] {
        assert!(center_angle_around_zero(angle).abs() <= std::f32::consts::PI);
    }
}
