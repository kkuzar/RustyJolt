// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of `ActiveBodies`: jobs that read the list without its lock while other jobs activate bodies.
#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_core::sync::Arc;
use rustyjolt_physics::*;

fn check(f: impl Fn(Arc<(ActiveBodies, BodyArrays)>) + Send + Sync + 'static) {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(3);
    builder.max_branches = 100_000;
    builder.check(move || {
        let arrays = BodyArrays::new(2);
        for i in 0..2 {
            arrays.set_motion_type(i, EMotionType::Dynamic);
            arrays.set_flag(i, body_flags::IS_IN_BROAD_PHASE, true);
        }
        f(Arc::new((ActiveBodies::new(2), arrays)));
    });
}

fn ids(active: &ActiveBodies) -> Vec<BodyID> {
    (0..active.len(EBodyType::RigidBody)).map(|i| active.get(EBodyType::RigidBody, i)).collect()
}

/// A place below the length always has an ID, and a list that only grows keeps its order.
#[test]
fn activate_against_readers() {
    check(|data| {
        let writers = [0, 1].map(|i| {
            let data = data.clone();
            thread::spawn(move || data.0.activate(&data.1, &[BodyID::new(i)]))
        });
        let seen = ids(&data.0);
        assert!(seen.iter().all(|id| id.get_index() < 2));
        writers.into_iter().for_each(|writer| writer.join().unwrap());
        let last = ids(&data.0);
        assert!(last.len() == 2 && last[0] != last[1] && last.starts_with(&seen));
        for (place, id) in last.iter().enumerate() {
            assert_eq!(data.1.get_index_in_active_bodies(id.get_index()), place as u32);
        }
    });
}

/// The body that moves to the free place stays active for a reader.
#[test]
fn deactivate_against_readers() {
    check(|data| {
        let [a, b] = [0, 1].map(BodyID::new);
        data.0.activate(&data.1, &[a, b]);
        let writer = {
            let data = data.clone();
            thread::spawn(move || data.0.deactivate(&data.1, &[a]))
        };
        assert!(ids(&data.0).iter().all(|id| id.get_index() < 2));
        assert_ne!(data.1.get_index_in_active_bodies(1), BodyArrays::INACTIVE_INDEX);
        writer.join().unwrap();
        assert_eq!(ids(&data.0), [b]);
        assert_eq!(data.1.get_index_in_active_bodies(1), 0);
    });
}
