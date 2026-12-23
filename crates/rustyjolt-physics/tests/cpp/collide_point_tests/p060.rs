// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::{cube_probes, num_hits, xz_probes};
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;

fn xz_and_zero_probes() -> impl Iterator<Item = Vec3> {
    xz_probes().into_iter().chain([Vec3::zero()])
}

// CPP: CollidePointTests::TestCollidePointVsCapsule
#[test]
fn collide_point_vs_capsule() {
    let (half_height, radius) = (0.2, 0.1);
    let shape = CapsuleShape::new(half_height, radius, None).unwrap().into();

    // Top and bottom hits
    for y in [half_height, -half_height] {
        for probe in xz_and_zero_probes() {
            assert_eq!(num_hits(&shape, 0.99 * radius * probe + Vec3::new(0.0, y, 0.0)), 1);
        }
    }

    // Center hit
    assert_eq!(num_hits(&shape, Vec3::zero()), 1);

    // Misses
    for probe in cube_probes() {
        assert_eq!(num_hits(&shape, 1.01 * Vec3::new(radius, half_height + radius, radius) * probe), 0);
    }
}

// CPP: CollidePointTests::TestCollidePointVsTaperedCapsule
#[test]
fn collide_point_vs_tapered_capsule() {
    let (half_height, top_radius, bottom_radius) = (0.4, 0.1, 0.2);
    let shape = TaperedCapsuleShapeSettings::new(half_height, top_radius, bottom_radius, None).create().unwrap();

    // Center hit
    assert_eq!(num_hits(&shape, Vec3::zero()), 1);

    for (y, radius) in [(half_height, top_radius), (-half_height, bottom_radius)] {
        let center = Vec3::new(0.0, y, 0.0);

        // Hits
        for probe in xz_and_zero_probes() {
            assert_eq!(num_hits(&shape, 0.99 * radius * probe + center), 1);
        }

        // Misses
        assert_eq!(num_hits(&shape, Vec3::new(0.0, y + (radius + 0.01) * y.signum(), 0.0)), 0);
        for probe in xz_probes() {
            assert_eq!(num_hits(&shape, 1.01 * radius * probe + center), 0);
        }
    }
}

// CPP: CollidePointTests::TestCollidePointVsCylinder
#[test]
fn collide_point_vs_cylinder() {
    let (half_height, radius) = (0.2, 0.1);
    let shape = CylinderShape::new(half_height, radius, DEFAULT_CONVEX_RADIUS, None).unwrap().into();

    // Top and bottom hits
    for y in [half_height, -half_height] {
        for probe in xz_and_zero_probes() {
            assert_eq!(num_hits(&shape, 0.99 * (radius * probe + Vec3::new(0.0, y, 0.0))), 1);
        }
    }

    // Center hit
    assert_eq!(num_hits(&shape, Vec3::zero()), 1);

    // Misses
    for probe in cube_probes() {
        assert_eq!(num_hits(&shape, 1.01 * Vec3::new(radius, half_height, radius) * probe), 0);
    }
}
