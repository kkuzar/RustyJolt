// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use rustyjolt_math::{JPH_PI, Mat44, Quat};

// CPP: CollidePointTests::TestCollidePointVsMutableCompound
#[test]
fn collide_point_vs_mutable_compound() {
    let half_box_size = Vec3::new(0.1, 0.2, 0.3);
    let cube = Shape::from(BoxShape::new(half_box_size, DEFAULT_CONVEX_RADIUS, None).unwrap());
    let children = [
        (Vec3::new(10.0, 11.0, 12.0), Quat::rotation(Vec3::new(1.0, 2.0, 3.0).normalized(), 0.3 * JPH_PI)),
        (Vec3::new(-1.0, -2.0, -3.0), Quat::rotation(Vec3::new(4.0, 5.0, 6.0).normalized(), 0.2 * JPH_PI)),
    ];
    let mut settings = MutableCompoundShapeSettings::default();
    for (translation, rotation) in children {
        settings.base.add_shape(translation, rotation, cube.clone(), 0);
    }
    let shape = settings.create().unwrap();

    for (translation, rotation) in children {
        let transform = Mat44::rotation_translation(rotation, translation);
        // Hits
        for probe in [Vec3::zero()].into_iter().chain(cube_probes()) {
            assert_eq!(num_hits(&shape, transform * (0.99 * half_box_size * probe)), 1);
        }

        // Misses
        for probe in cube_probes() {
            assert_eq!(num_hits(&shape, transform * (1.01 * half_box_size * probe)), 0);
        }
    }
}
