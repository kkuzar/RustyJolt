// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_math::*;

// CPP: TrigonometryTests::TestACosApproximate
#[test]
fn test_a_cos_approximate() {
    // Check error over entire range [-1, 1]
    for i in -1000..=1000 {
        let x = i as f32 / 1000.0;
        let acos1 = reference::acos(f64::from(x)) as f32;
        let acos2 = acos_approximate(x);
        assert_approx!(acos1, acos2, 4.3e-3);
    }

    // Check edge cases for exact matches
    assert_eq!(acos_approximate(1.0), 0.0);
    assert_eq!(acos_approximate(1.0e-12), JPH_PI / 2.0);
    assert_eq!(acos_approximate(-1.0e-12), JPH_PI / 2.0);
    assert_eq!(acos_approximate(-1.0), JPH_PI);
}
