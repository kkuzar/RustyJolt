// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_geometry::{AABox, RayInvDirection, ray_aabox};
use rustyjolt_math::Vec3;

// CPP: RayAABoxTests::TestRayAABox
#[test]
fn test_ray_aabox() {
    let b = AABox::new(Vec3::replicate(-1.0), Vec3::one());

    for axis in 0..3 {
        let fraction = |origin: f32, direction: f32| {
            let (mut o, mut d) = (Vec3::zero(), Vec3::zero());
            o.set_component(axis, origin);
            d.set_component(axis, direction);
            ray_aabox(o, &RayInvDirection::new(d), &b)
        };

        // Ray starting in the center of the box, pointing high
        assert_approx!(-1.0, fraction(0.0, 1.0), 1.0e-6);

        // Ray starting in the center of the box, pointing low
        assert_approx!(-1.0, fraction(0.0, -1.0), 1.0e-6);

        // Ray starting high, pointing to low
        assert_approx!(0.1, fraction(1.1, -1.0), 1.0e-6);

        // Ray starting high, pointing to high
        assert_eq!(fraction(1.1, 1.0), f32::MAX);

        // Ray starting low, pointing to high
        assert_approx!(0.1, fraction(-1.1, 1.0), 1.0e-6);

        // Ray starting low, pointing to low
        assert_eq!(fraction(-1.1, -1.0), f32::MAX);
    }

    // Test ray that hits top plane under an angle
    let expected_hit = Vec3::new(0.0, 1.0, 0.0);
    let expected_fraction = 0.123;
    let direction = Vec3::new(4.0, -4.0, 0.0);
    let origin = expected_hit - expected_fraction * direction;
    assert_approx!(expected_fraction, ray_aabox(origin, &RayInvDirection::new(direction), &b), 1.0e-6);
}
