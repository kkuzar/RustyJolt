// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `IsValid` and `IsSphere` of the capsule settings.

use rustyjolt_physics::*;
use rustyjolt_testkit::Golden;

#[test]
fn shape_predicates() {
    let golden = Golden::load("phys.shape_predicates");
    golden.check("capsules", |i, o| {
        let small = [(); 3].map(|()| i.i32() as f32);
        for [a, b, c] in [small, [(); 3].map(|()| i.f32())] {
            let capsule = CapsuleShapeSettings::new(a, b, None);
            o.u32(capsule.is_valid().into());
            o.u32(capsule.is_sphere().into());
            let tapered = TaperedCapsuleShapeSettings::new(a, b, c, None);
            o.u32(tapered.is_valid().into());
            o.u32(tapered.is_sphere().into());
        }
    });
}
