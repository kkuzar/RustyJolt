// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Threads that query a mutable compound while another one edits it.

use rustyjolt_math::{Quat, Vec3};
use rustyjolt_physics::*;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

const NUM_SPHERES: usize = 9;

/// Each query sees all children at one position, or all at the other one.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn a_query_sees_the_shape_before_or_after_an_edit() {
    let (one, sphere) = (Quat::identity(), Shape::from(SphereShape::new(1.0, None).unwrap()));
    let mut settings = MutableCompoundShapeSettings::default();
    for _ in 0..NUM_SPHERES {
        settings.base.add_shape(Vec3::zero(), one, sphere.clone(), 0);
    }
    let shape = settings.create().unwrap();
    let compound = shape.as_mutable_compound().unwrap();
    let save = || {
        let mut data = Vec::new();
        shape.save_binary_state(&mut data).unwrap();
        data
    };
    let positions = [Vec3::zero(), 10.0 * Vec3::axis_x()];
    let states = positions.map(|position| {
        compound.modify_shapes(0, &[(position, one); NUM_SPHERES], None).unwrap();
        save()
    });
    let stop = AtomicBool::new(false);

    std::thread::scope(|s| {
        for _ in 0..3 {
            s.spawn(|| {
                while !stop.load(Relaxed) {
                    for position in positions {
                        let mut hits = AllHitCollisionCollector::default();
                        let id = SubShapeIDCreator::default();
                        shape.collide_point(position, id, &mut hits, ShapeFilterArg::default());
                        // 9 or 10 children, all at this position or all at the other one
                        assert!([0, NUM_SPHERES, NUM_SPHERES + 1].contains(&hits.hits.len()), "{}", hits.hits.len());
                    }
                    let data = save();
                    assert!(states.contains(&data) || data.len() > states[0].len());
                }
            });
        }
        for n in 0..30_000 {
            let position = positions[n % 2];
            compound.modify_shapes(0, &[(position, one); NUM_SPHERES], None).unwrap();
            if n % 7 == 0 {
                compound.add_shape(position, one, sphere.clone(), 0, n % 11).unwrap();
                compound.remove_shape(n % 11 % (NUM_SPHERES + 1)).unwrap();
            }
        }
        stop.store(true, Relaxed);
    });
}
