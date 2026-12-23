// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use rustyjolt_math::{JPH_PI, Mat44, Quat};

const HALF_BOX_SIZE: Vec3 = Vec3::new(0.1, 0.2, 0.3);

fn cube() -> Shape {
    BoxShape::new(HALF_BOX_SIZE, DEFAULT_CONVEX_RADIUS, None).unwrap().into()
}

/// As [`test_probes`], with a function that brings a point of the box to the space of the shape.
fn test_transformed_probes(shape: &Shape, transform: impl Fn(Vec3) -> Vec3) {
    // Hits
    for probe in [Vec3::zero()].into_iter().chain(cube_probes()) {
        assert_eq!(num_hits(shape, transform(0.99 * HALF_BOX_SIZE * probe)), 1);
    }

    // Misses
    for probe in cube_probes() {
        assert_eq!(num_hits(shape, transform(1.01 * HALF_BOX_SIZE * probe)), 0);
    }
}

// CPP: CollidePointTests::TestCollidePointVsRotatedTranslated
#[test]
fn collide_point_vs_rotated_translated() {
    let translation = Vec3::new(10.0, 11.0, 12.0);
    let rotation = Quat::rotation(Vec3::new(1.0, 2.0, 3.0).normalized(), 0.3 * JPH_PI);
    let transform = Mat44::rotation_translation(rotation, translation);
    let shape = RotatedTranslatedShapeSettings::new(translation, rotation, cube()).create().unwrap();
    test_transformed_probes(&shape, |point| transform * point);
}

// CPP: CollidePointTests::TestCollidePointVsScaled
#[test]
fn collide_point_vs_scaled() {
    let scale = Vec3::new(2.0, 3.0, -4.0);
    let shape = ScaledShape::new(cube(), scale).unwrap().into();
    test_transformed_probes(&shape, |point| scale * point);
}

// CPP: CollidePointTests::TestCollidePointVsOffsetCenterOfMass
#[test]
fn collide_point_vs_offset_center_of_mass() {
    let shape = OffsetCenterOfMassShapeSettings::new(Vec3::new(10.0, 11.0, 12.0), cube()).create().unwrap();
    test_probes(&shape, HALF_BOX_SIZE);
}
