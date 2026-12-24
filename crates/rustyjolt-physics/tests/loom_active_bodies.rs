// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of `ActiveBodies`: jobs that read the list without its lock while other jobs activate bodies.
#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A manager with two bodies, and their cold data as a step has it.
struct World(BodyManager, ColdShards);

impl World {
    fn activate(&self, ids: &[BodyID]) {
        self.0.active_bodies().activate(Bodies::new(self.0.arrays(), &self.1), ids);
    }
}

fn check(f: impl Fn(Arc<World>, [BodyID; 2]) + Send + Sync + 'static) {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(3);
    builder.max_branches = 100_000;
    builder.check(move || {
        let layers = Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1));
        let manager = BodyManager::new(2, 1, layers.clone());
        let ids = [(); 2].map(|()| {
            let mut settings = BodyCreationSettings::default();
            settings.set_shape(SphereShape::new(1.0, None).unwrap());
            settings.motion_type = EMotionType::Dynamic;
            let id = manager.add_body(Body::new(&settings, &*layers).unwrap()).ok().unwrap();
            manager.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, true);
            id
        });
        let cold = manager.lock_all_bodies().take_cold();
        f(Arc::new(World(manager, cold)), ids);
    });
}

fn ids(active: &ActiveBodies) -> Vec<BodyID> {
    (0..active.len(EBodyType::RigidBody)).map(|i| active.get(EBodyType::RigidBody, i)).collect()
}

/// A place below the length always has an ID, and a list that only grows keeps its order.
#[test]
fn activate_against_readers() {
    check(|data, bodies| {
        let writers = bodies.map(|id| {
            let data = data.clone();
            thread::spawn(move || data.activate(&[id]))
        });
        let seen = ids(data.0.active_bodies());
        assert!(seen.iter().all(|id| id.get_index() < 2));
        writers.into_iter().for_each(|writer| writer.join().unwrap());
        let last = ids(data.0.active_bodies());
        assert!(last.len() == 2 && last[0] != last[1] && last.starts_with(&seen));
        for (place, id) in last.iter().enumerate() {
            assert_eq!(data.0.arrays().get_index_in_active_bodies(id.get_index()), place as u32);
        }
    });
}

/// The body that moves to the free place stays active for a reader.
#[test]
fn deactivate_against_readers() {
    check(|data, bodies| {
        let [a, b] = bodies;
        data.activate(&[a, b]);
        let writer = {
            let data = data.clone();
            thread::spawn(move || data.0.active_bodies().deactivate(data.0.arrays(), &[a]))
        };
        assert!(ids(data.0.active_bodies()).iter().all(|id| id.get_index() < 2));
        assert_ne!(data.0.arrays().get_index_in_active_bodies(1), BodyArrays::INACTIVE_INDEX);
        writer.join().unwrap();
        assert_eq!(ids(data.0.active_bodies()), [b]);
        assert_eq!(data.0.arrays().get_index_in_active_bodies(1), 0);
    });
}

/// One thread puts a body to sleep while another one wakes a second body. Both take the lock of the list.
#[test]
fn activate_against_deactivate() {
    check(|data, [a, b]| {
        data.activate(&[a]);
        let writer = {
            let data = data.clone();
            thread::spawn(move || data.0.active_bodies().deactivate(data.0.arrays(), &[a]))
        };
        data.activate(&[b]);
        writer.join().unwrap();
        assert_eq!(ids(data.0.active_bodies()), [b]);
        assert_eq!(data.0.arrays().get_index_in_active_bodies(b.get_index()), 0);
        assert_eq!(data.0.arrays().get_index_in_active_bodies(a.get_index()), BodyArrays::INACTIVE_INDEX);
    });
}
