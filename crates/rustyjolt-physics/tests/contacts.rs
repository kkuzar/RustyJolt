// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Contacts of several jobs. The golden test `contact_solver` compares the results with C++.

#[path = "common/no_broad_phase.rs"]
mod no_broad_phase;

use no_broad_phase::NoBroadPhase;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

/// A row of boxes on a floor. Body 0 is the floor.
struct World {
    bodies: BodyManager,
    ids: Vec<BodyID>,
    contacts: ContactConstraintManager,
    islands: IslandBuilder,
    settings: PhysicsSettings,
}

impl World {
    fn new(num_boxes: u32, max_body_pairs: u32, max_contacts: u32) -> Self {
        let bodies = BodyManager::new(num_boxes + 1, 0, Arc::new(Layers));
        let add = |i: u32| {
            let mut s = BodyCreationSettings::default();
            s.set_shape(BoxShape::new(Vec3::replicate(0.5), 0.05, None).unwrap());
            s.position = RVec3::new(i as Real, 0.0, 0.0);
            s.motion_type = if i == 0 { EMotionType::Static } else { EMotionType::Dynamic };
            s.linear_velocity = Vec3::new((i % 3) as f32 - 1.0, -1.0, 0.25 * (i % 5) as f32);
            let Ok(id) = bodies.add_body(Body::new(&s, &Layers).unwrap()) else { panic!("no space") };
            bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, true);
            bodies.active_bodies().activate(bodies.lock_all_bodies().bodies(), &[id]);
            id
        };
        let ids = (0..=num_boxes).map(add).collect();
        let contacts = ContactConstraintManager::new(max_body_pairs, max_contacts);
        let islands = IslandBuilder::new(num_boxes + 1, contacts.get_max_constraints());
        Self { bodies, ids, contacts, islands, settings: PhysicsSettings::default() }
    }

    /// Returns the errors and the number of contacts.
    fn step(&self, num_threads: u32) -> (u32, u32) {
        let lock = self.bodies.lock_all_bodies();
        let bodies = lock.bodies();
        let callbacks = self.contacts.get_callbacks();
        let context = ContactContext {
            step: StepContext::new(bodies, &NoBroadPhase, &self.contacts),
            callbacks: &callbacks,
            settings: &self.settings,
            gravity: Vec3::new(0.0, -9.81, 0.0),
            delta_time: 1.0 / 60.0,
            active_bodies: self.bodies.active_bodies(),
            islands: &self.islands,
        };
        let find = |thread: u32| {
            let mut job = self.contacts.begin_job(Some(thread));
            let mut writer = job.writer(context);
            for i in (1..self.ids.len()).filter(|i| *i as u32 % num_threads == thread) {
                let body = bodies.get(self.ids[i].get_index());
                // The floor, and the box before this one
                for (other, normal) in [(0, Vec3::new(0.0, -1.0, 0.0)), (i - 1, Vec3::new(-1.0, 0.0, 0.0))] {
                    let other = bodies.get(self.ids[other].get_index());
                    if other.is_static() && normal.get_x() != 0.0
                        || writer.get_contacts_from_cache(body, other)
                        || !writer.add_body_pair(body, other)
                    {
                        continue;
                    }
                    let tangent = normal.get_normalized_perpendicular();
                    let points = || [-0.5, 0.5].map(|x| 0.5 * normal + x * tangent).into_iter().collect();
                    let manifold = ContactManifold {
                        base_offset: body.get_center_of_mass_position(),
                        world_space_normal: normal,
                        penetration_depth: 0.0,
                        sub_shape_id1: SubShapeID::default(),
                        sub_shape_id2: SubShapeID::default(),
                        relative_contact_points_on1: points(),
                        relative_contact_points_on2: points(),
                    };
                    writer.add_contact_constraint(&mut true, body, other, &manifold);
                }
            }
            writer.finish()
        };
        let counts: Vec<ContactCounts> = std::thread::scope(|scope| {
            let find = &find;
            let threads: Vec<_> = (0..num_threads).map(|i| scope.spawn(move || find(i))).collect();
            threads.into_iter().map(|thread| thread.join().unwrap()).collect()
        });

        let contacts = self.contacts.take_contacts();
        let active = context.active_bodies.get_active_bodies(EBodyType::RigidBody);
        let islands = self.islands.finalize(active.iter().map(|id| id.get_index()), &[], contacts.len());
        let mut solver = ContactSolver::default();
        for handles in (0..islands.len()).map(|island| islands.contacts(island)) {
            contacts.indices_to_handles(handles);
            contacts.sort(handles);
            solver.load(&contacts, handles, bodies);
            solver.warm_start(&contacts, bodies, 1.0, None);
            (0..10).for_each(|_| _ = solver.solve_velocity(&contacts));
            solver.store_velocities(bodies);
            self.contacts.store_applied_impulses(&contacts, &solver);
            contacts.solve_position(handles, bodies, &self.settings);
        }
        let num_contacts = contacts.len();
        self.contacts.finalize_cache_and_call_contact_removed(
            context.step,
            &callbacks,
            counts.iter().map(|c| c.num_body_pairs).sum(),
            counts.iter().map(|c| c.num_manifolds).sum(),
        );
        self.contacts.recycle(contacts);
        (counts.iter().fold(0, |errors, c| errors | c.errors), num_contacts)
    }

    fn velocities(&self) -> Vec<[u32; 6]> {
        let lock = self.bodies.lock_all_bodies();
        let velocity = |id: &BodyID| {
            let body = lock.bodies().get(id.get_index());
            let (v, w) = (body.get_linear_velocity(), body.get_angular_velocity());
            [v[0], v[1], v[2], w[0], w[1], w[2]].map(f32::to_bits)
        };
        self.ids.iter().map(velocity).collect()
    }
}

#[test]
fn the_number_of_threads_does_not_change_the_result() {
    let [one, four] = [1, 4].map(|num_threads| {
        let world = World::new(100, 1000, 1000);
        // The second step uses the cache
        let results = [(); 3].map(|()| world.step(num_threads));
        assert_eq!(results, [(0, 199); 3]);
        world.velocities()
    });
    assert!(one == four);
}

#[test]
fn too_many_contacts_and_pairs_are_errors() {
    let contacts_full = EPhysicsUpdateError::CONTACT_CONSTRAINTS_FULL.0;
    let pairs_full = EPhysicsUpdateError::BODY_PAIR_CACHE_FULL.0;
    let world = World::new(2000, 100_000, 100);
    assert_eq!(world.step(4), (contacts_full, 100));
    // As in C++, the cache has the other pairs without contacts, so they come back only when the bodies move
    assert_eq!(world.step(4), (0, 100));
    // Pairs and manifolds share the memory of the cache
    let world = World::new(2000, 4, 4);
    for _ in 0..3 {
        assert_ne!(world.step(4).0 & pairs_full, 0);
    }
}
