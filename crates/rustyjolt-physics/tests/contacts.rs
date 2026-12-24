// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Contacts of several jobs. The golden test `contact_solver` compares the results with C++.

#![cfg_attr(feature = "double-precision", expect(clippy::useless_conversion))] // `Real` to `f64`

#[path = "common/no_broad_phase.rs"]
mod no_broad_phase;

use no_broad_phase::NoBroadPhase;
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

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

    fn context<'a>(&'a self, bodies: Bodies<'a>, callbacks: &'a ContactCallbacks) -> ContactContext<'a> {
        ContactContext {
            step: StepContext::new(bodies, &NoBroadPhase, &self.contacts),
            callbacks,
            settings: &self.settings,
            gravity: Vec3::new(0.0, -9.81, 0.0),
            delta_time: 1.0 / 60.0,
            active_bodies: self.bodies.active_bodies(),
            islands: &self.islands,
        }
    }

    /// Returns the errors and the number of contacts. With a `batch_size` the threads also solve the island in batches.
    fn step(&self, num_threads: u32, batch_size: Option<u32>) -> (u32, u32) {
        let lock = self.bodies.lock_all_bodies();
        let bodies = lock.bodies();
        let callbacks = self.contacts.get_callbacks();
        let context = self.context(bodies, &callbacks);
        let find = |thread: u32| {
            let mut job = self.contacts.begin_job(Some(thread));
            let mut writer = job.writer(context);
            for i in (1..self.ids.len()).filter(|i| *i as u32 % num_threads == thread) {
                let body = bodies.get(self.ids[i].get_index());
                // The floor, and the box before this one
                for (other, normal) in [(0, Vec3::new(0.0, -1.0, 0.0)), (i - 1, Vec3::new(-1.0, 0.0, 0.0))] {
                    let other = bodies.get(self.ids[other].get_index());
                    if other.is_static() && normal.get_x() != 0.0
                        || self.settings.use_body_pair_contact_cache && writer.get_contacts_from_cache(body, other)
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
        // One thread is the calling one: wasm32-wasip1 cannot spawn
        let counts: Vec<ContactCounts> = if num_threads == 1 {
            vec![find(0)]
        } else {
            std::thread::scope(|scope| {
                let find = &find;
                let threads: Vec<_> = (0..num_threads).map(|i| scope.spawn(move || find(i))).collect();
                threads.into_iter().map(|thread| thread.join().unwrap()).collect()
            })
        };

        let contacts = self.contacts.take_contacts();
        let active = context.active_bodies.get_active_bodies(EBodyType::RigidBody);
        let islands = self.islands.finalize(active.iter().map(|id| id.get_index()), &[], contacts.len());
        let mut solver = ContactSolver::default();
        for handles in (0..islands.len()).map(|island| islands.contacts(island)) {
            contacts.indices_to_handles(handles);
            contacts.sort(handles);
            if let Some(batch_size) = batch_size {
                self.solve_large_island(&contacts, &islands, bodies, num_threads, batch_size);
                continue;
            }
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

    /// The only island in batches, as `PhysicsSystem` does it when there are several threads.
    fn solve_large_island(
        &self,
        contacts: &Contacts,
        islands: &Islands,
        bodies: Bodies,
        num_threads: u32,
        batch_size: u32,
    ) {
        assert_eq!(islands.len(), 1);
        let splitter = LargeIslandSplitter::new(islands, self.ids.len() as u32, batch_size);
        assert!(splitter.is_large_island(0));
        let split = |handle: &AtomicU32| {
            let handle = handle.load(Relaxed);
            let c = contacts.get(handle);
            let [body1, body2] = [c.body1, c.body2].map(|id| {
                let body = bodies.get(id.get_index());
                body.is_dynamic().then(|| body.get_index_in_active_bodies_internal())
            });
            (handle, splitter.masks().assign_split(body1, body2))
        };
        let items: Vec<_> = islands.contacts(0).iter().map(split).collect();
        splitter.split_island(0, &items, &[], 10, 2, 0);
        let solvers: Vec<_> = (0..splitter.max_batches()).map(|_| Mutex::new(ContactSolver::default())).collect();
        let solve_velocity = |b: &SplitBatch| {
            let solver = &mut *solvers[b.batch as usize].lock().unwrap();
            if b.iteration == 0 {
                solver.load_batch(contacts, b.contacts);
                solver.warm_start_batch(contacts, bodies, 1.0);
            } else {
                solver.solve_velocity_batch(contacts, bodies);
            }
            if b.is_last_iteration {
                self.contacts.store_applied_impulses(contacts, solver);
            }
        };
        let work = |is_position: bool| {
            loop {
                match splitter.fetch_next_batch() {
                    Fetch::Batch(b) => {
                        if is_position {
                            contacts.solve_position(b.contacts, bodies, &self.settings);
                        } else {
                            solve_velocity(&b);
                        }
                        _ = splitter.mark_batch_processed(b);
                    }
                    Fetch::Waiting => std::thread::yield_now(),
                    Fetch::Done => break,
                }
            }
        };
        for is_position in [false, true] {
            std::thread::scope(|scope| (0..num_threads).for_each(|_| _ = scope.spawn(|| work(is_position))));
            splitter.prepare_for_solve_positions();
        }
    }

    /// The bits of the velocities, positions and rotations.
    fn state(&self) -> Vec<[u64; 13]> {
        let lock = self.bodies.lock_all_bodies();
        let state = |id: &BodyID| {
            let body = lock.bodies().get(id.get_index());
            let (v, w) = (body.get_linear_velocity(), body.get_angular_velocity());
            let (p, q) = (body.get_center_of_mass_position(), body.get_rotation().get_xyzw());
            let [px, py, pz] = [p[0], p[1], p[2]].map(|v| f64::from(v).to_bits());
            let [a, b, c, d, e, f, g, h, i, j] =
                [v[0], v[1], v[2], w[0], w[1], w[2], q[0], q[1], q[2], q[3]].map(|v| v.to_bits().into());
            [a, b, c, d, e, f, g, h, i, j, px, py, pz]
        };
        self.ids.iter().map(state).collect()
    }
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn the_number_of_threads_does_not_change_the_result() {
    let [one, four] = [1, 4].map(|num_threads| {
        let world = World::new(100, 1000, 1000);
        // The second step uses the cache
        let results = [(); 3].map(|()| world.step(num_threads, None));
        assert_eq!(results, [(0, 199); 3]);
        world.state()
    });
    assert!(one == four);
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn threads_solve_a_large_island_as_one_thread() {
    let run = |num_threads, batch_size| {
        let world = World::new(300, 1000, 1000);
        (0..3).for_each(|_| assert_eq!(world.step(num_threads, Some(batch_size)), (0, 599)));
        world.state()
    };
    let one = run(1, 32);
    for (num_threads, batch_size) in [(4, 32), (8, 16), (4, 5), (8, 32), (4, 16), (8, 5)] {
        assert!(run(num_threads, batch_size) == one, "{num_threads} threads, batches of {batch_size}");
    }
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn too_many_contacts_and_pairs_are_errors() {
    let contacts_full = EPhysicsUpdateError::CONTACT_CONSTRAINTS_FULL.0;
    let pairs_full = EPhysicsUpdateError::BODY_PAIR_CACHE_FULL.0;
    let world = World::new(2000, 100_000, 100);
    assert_eq!(world.step(4, None), (contacts_full, 100));
    // As in C++, the cache has the other pairs without contacts, so they come back only when the bodies move
    assert_eq!(world.step(4, None), (0, 100));
    // Pairs and manifolds share the memory of the cache
    let world = World::new(2000, 4, 4);
    for _ in 0..3 {
        assert_ne!(world.step(4, None).0 & pairs_full, 0);
    }
}

/// A point keeps its impulse also when its distance is equal to the maximum.
#[test]
fn a_point_that_did_not_move_keeps_its_impulse() {
    let run = |max_dist_sq| {
        let mut world = World::new(3, 100, 100);
        world.settings.use_body_pair_contact_cache = false;
        world.settings.contact_point_preserve_lambda_max_dist_sq = max_dist_sq;
        (0..2).for_each(|_| assert_eq!(world.step(1, None), (0, 5)));
        world.state()
    };
    let expected = run(1.0e-4);
    assert!(run(0.0) == expected);
    assert!(run(-1.0) != expected);
}

/// `Mat44::inverse_rotation_translation` has the translation `0 - v`, so a point of -0 becomes 0.
#[test]
fn points_in_the_cache_have_no_negative_zero() {
    let save = |zero: f32| {
        let world = World::new(1, 10, 10);
        let lock = world.bodies.lock_all_bodies();
        let callbacks = world.contacts.get_callbacks();
        let context = world.context(lock.bodies(), &callbacks);
        let [body1, body2] = [0, 1].map(|i| lock.bodies().get(world.ids[i].get_index()));
        let mut job = world.contacts.begin_job(Some(0));
        let mut writer = job.writer(context);
        assert!(writer.add_body_pair(body1, body2));
        let manifold = ContactManifold {
            base_offset: body1.get_center_of_mass_position(),
            world_space_normal: Vec3::axis_y(),
            penetration_depth: 0.0,
            sub_shape_id1: SubShapeID::default(),
            sub_shape_id2: SubShapeID::default(),
            relative_contact_points_on1: [Vec3::replicate(zero)].into_iter().collect(),
            relative_contact_points_on2: [Vec3::replicate(zero)].into_iter().collect(),
        };
        writer.add_contact_constraint(&mut true, body1, body2, &manifold);
        let counts = writer.finish();
        drop(job);
        world.contacts.finalize_cache_and_call_contact_removed(
            context.step,
            &callbacks,
            counts.num_body_pairs,
            counts.num_manifolds,
        );
        let mut recorder = StateRecorder::default();
        world.contacts.save_state(&mut recorder, None).unwrap();
        recorder.get_data().to_vec()
    };
    assert_eq!(save(-0.0), save(0.0));
}
