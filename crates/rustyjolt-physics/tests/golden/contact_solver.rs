// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `oracle/src/PhysContactSolver.cpp` explains the script.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

#[path = "../common/no_broad_phase.rs"]
mod no_broad_phase;

use no_broad_phase::NoBroadPhase;
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::Golden;
use std::sync::{Arc, Mutex};

struct Script(u32);

impl Script {
    fn next(&mut self, max: u32) -> u32 {
        self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.0 >> 8) % max
    }

    fn f(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * (self.next(1 << 24) as f32 / 16777216.0)
    }

    fn v(&mut self, max: f32) -> Vec3 {
        let (x, y, z) = (self.f(-max, max), self.f(-max, max), self.f(-max, max));
        Vec3::new(x, y, z)
    }

    fn dir(&mut self) -> Vec3 {
        if self.next(3) == 0 {
            return Vec3::axis_y();
        }
        let v = self.v(1.0);
        if v.length_sq() > 0.01 { v.normalized() } else { Vec3::axis_x() }
    }
}

#[derive(Default)]
struct Log(Vec<u32>);

impl Log {
    fn u(&mut self, v: u32) {
        self.0.push(v);
    }

    /// Every NaN counts as the same value, as in the oracle.
    fn f(&mut self, v: f32) {
        self.u(if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() });
    }

    fn v(&mut self, v: Vec3) {
        [v[0], v[1], v[2]].into_iter().for_each(|x| self.f(x));
    }

    fn r(&mut self, v: RVec3) {
        #[cfg(not(feature = "double-precision"))]
        self.v(v);
        #[cfg(feature = "double-precision")]
        [v[0], v[1], v[2]]
            .into_iter()
            .for_each(|x| self.u64(if x.is_nan() { 0x7ff8_0000_0000_0000 } else { x.to_bits() }));
    }

    fn u64(&mut self, v: u64) {
        self.0.extend([v as u32, (v >> 32) as u32]);
    }

    fn get_hash(&self) -> u64 {
        let bytes: Vec<u8> = self.0.iter().flat_map(|w| w.to_le_bytes()).collect();
        hash_bytes(&bytes, HASH_SEED)
    }

    fn hash(&mut self, o: &mut Log) {
        o.u(self.0.len() as u32);
        o.u64(self.get_hash());
        self.0.clear();
    }
}

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

struct Listener(Mutex<(Script, Log)>);

fn ids(log: &mut Log, kind: u32, body1: BodyID, id1: SubShapeID, body2: BodyID, id2: SubShapeID) {
    let [body1, body2] = [body1, body2].map(BodyID::get_index_and_sequence_number);
    log.0.extend([kind, body1, id1.get_value(), body2, id2.get_value()]);
}

impl Listener {
    fn contact(&self, kind: u32, body1: BodyRef, body2: BodyRef, m: &ContactManifold, settings: &mut ContactSettings) {
        let (s, log) = &mut *self.0.lock().unwrap();
        ids(log, kind, body1.get_id(), m.sub_shape_id1, body2.get_id(), m.sub_shape_id2);
        log.r(m.base_offset);
        log.v(m.world_space_normal);
        log.f(m.penetration_depth);
        log.u(body1.is_active().into());
        log.u(body2.is_active().into());
        m.relative_contact_points_on1.iter().for_each(|&v| log.v(v));
        m.relative_contact_points_on2.iter().for_each(|&v| log.v(v));
        log.f(settings.combined_friction);
        log.f(settings.combined_restitution);
        log.u(settings.is_sensor.into());

        settings.report_contact_solved = s.next(2) != 0;
        match s.next(8) {
            0 => settings.is_sensor = true,
            1 => {
                settings.combined_friction = s.f(0.0, 1.0);
                settings.combined_restitution = s.f(0.0, 1.0);
            }
            2 => {
                settings.inv_mass_scale1 = 0.5 * s.next(4) as f32;
                settings.inv_inertia_scale1 = 0.5 * s.next(4) as f32;
                settings.inv_mass_scale2 = 0.5 * s.next(4) as f32;
                settings.inv_inertia_scale2 = 0.5 * s.next(4) as f32;
            }
            3 => {
                settings.relative_linear_surface_velocity = s.v(1.0);
                settings.relative_angular_surface_velocity = s.v(1.0);
            }
            _ => {}
        }
    }
}

impl ContactListener for Listener {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.contact(0, body1, body2, manifold, settings);
    }

    fn on_contact_persisted(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.contact(1, body1, body2, manifold, settings);
    }

    fn on_contact_solved(&self, _context: StepContext, body1: BodyRef, body2: BodyRef, m: &SolvedContactManifold) {
        let (_, log) = &mut *self.0.lock().unwrap();
        ids(log, 2, body1.get_id(), m.sub_shape_id1, body2.get_id(), m.sub_shape_id2);
        log.r(m.friction_point);
        [m.world_space_normal, m.linear_impulse, m.angular_impulse1, m.angular_impulse2]
            .into_iter()
            .for_each(|v| log.v(v));
        log.v(m.friction_impulse);
        log.f(m.angular_friction_impulse);
        m.relative_contact_points.iter().for_each(|v| (0..4).for_each(|i| log.f(v[i])));
    }

    fn on_contact_removed(&self, _context: StepContext, pair: &SubShapeIDPair) {
        ids(&mut self.0.lock().unwrap().1, 3, pair.body1_id, pair.sub_shape_id1, pair.body2_id, pair.sub_shape_id2);
    }
}

/// What the context of a step borrows.
struct System {
    bodies: BodyManager,
    contacts: ContactConstraintManager,
    islands: IslandBuilder,
    settings: PhysicsSettings,
    gravity: Vec3,
}

struct World {
    s: Script,
    listener: Arc<Listener>,
    system: Arc<System>,
    ids: Vec<BodyID>,
    depth: f32,
    reset_velocities: bool,
    changes: [[u32; 8]; 8],
    solver: ContactSolver,
    log: Log,
}

impl World {
    /// With a scale the impulses overflow.
    fn new(seed: u32, velocity_scale: Option<f32>) -> Self {
        let mut s = Script(seed);
        let max_pairs = if s.next(4) == 0 { 1 + s.next(12) } else { 128 };
        let max_contacts = if s.next(4) == 0 { 1 + s.next(20) } else { 256 };
        let contacts = ContactConstraintManager::new(max_pairs, max_contacts);
        let gravity = s.v(10.0);
        let listener = Arc::new(Listener(Mutex::new((Script(s.next(1 << 24)), Log::default()))));
        if s.next(4) != 0 {
            contacts.set_callbacks(|c| c.listener = Some(listener.clone()));
        }
        if s.next(3) == 0 {
            contacts.set_callbacks(|c| {
                fn bit(id: SubShapeID) -> f32 {
                    (id.get_value() & 1) as f32
                }
                c.combine_friction = |body1, id1, body2, id2| {
                    body1.get_friction() + 0.25 * body2.get_friction() + 0.125 * bit(id1) + 0.0625 * bit(id2)
                };
                c.combine_restitution = |body1, _, body2, _| body1.get_restitution() + 0.25 * body2.get_restitution();
            });
        }

        let speed = if s.next(2) == 0 { 0.01 } else { 3.0 };
        let offset = if s.next(2) == 0 { 0.0 } else { 1000.0 };
        let depth = if speed == 3.0 { 0.05 } else { 0.02 };
        let bodies = BodyManager::new(16, 0, Arc::new(Layers));
        let mut ids = Vec::new();
        for _ in 0..2 + s.next(7) {
            let half_extent = Vec3::replicate(1.0) + s.v(0.5);
            let position = Vec3::replicate(offset) + s.v(2.0);
            let axis = s.dir();
            let rotation = if s.next(4) == 0 { Quat::identity() } else { Quat::rotation(axis, s.f(-3.0, 3.0)) };
            let mut b = BodyCreationSettings::default();
            b.set_shape(BoxShape::new(half_extent, 0.05, None).unwrap());
            b.position = position.into();
            b.rotation = rotation;
            b.motion_type = match s.next(6) {
                0 => EMotionType::Static,
                1 => EMotionType::Kinematic,
                _ => EMotionType::Dynamic,
            };
            b.is_sensor = s.next(10) == 0;
            if s.next(4) == 0 {
                b.allowed_dofs =
                    EAllowedDOFs(if s.next(2) == 0 { 1 + s.next(63) as u8 } else { 8 * (1 + s.next(7) as u8) });
            }
            b.friction = if s.next(4) == 0 { 0.0 } else { s.f(0.0, 1.0) };
            b.restitution = if s.next(2) == 0 { 0.0 } else { s.f(0.0, 1.0) };
            b.gravity_factor = if s.next(3) == 0 { s.f(-1.0, 2.0) } else { 1.0 };
            if s.next(4) == 0 {
                b.num_velocity_steps_override = s.next(13);
                b.num_position_steps_override = s.next(5);
            }
            b.linear_velocity = s.v(speed);
            b.angular_velocity = s.v(speed);
            if b.motion_type == EMotionType::Kinematic && s.next(2) == 0 {
                b.linear_velocity = Vec3::zero();
                b.angular_velocity = s.v(3.0);
            }
            if let Some(scale) = velocity_scale {
                b.linear_velocity *= scale;
                b.angular_velocity *= scale;
                (b.max_linear_velocity, b.max_angular_velocity) = (1.0e19, 1.0e19);
                b.override_mass_properties = EOverrideMassProperties::CalculateInertia;
                b.mass_properties_override.mass = 1.0e22;
                (b.friction, b.num_velocity_steps_override) = (0.0, 1);
            }
            let force = s.v(100.0);
            let Ok(id) = bodies.add_body(Body::new(&b, &Layers).unwrap()) else { panic!("no space") };
            bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, true);
            let lock = bodies.lock_all_bodies();
            if s.next(4) != 0 {
                bodies.active_bodies().activate(lock.bodies(), &[id]);
            }
            if b.motion_type == EMotionType::Dynamic {
                lock.bodies().get_step(id.get_index()).add_force(force);
            }
            ids.push(id);
        }
        let islands = IslandBuilder::new(16, contacts.get_max_constraints());
        let system = Arc::new(System { bodies, contacts, islands, settings: PhysicsSettings::default(), gravity });
        let (changes, solver, log) = Default::default();
        Self { s, listener, system, ids, depth, reset_velocities: false, changes, solver, log }
    }

    fn manifold(&self, bodies: Bodies, a: usize, b: usize, m: u32, swap: bool) -> ContactManifold {
        let body = bodies.get(self.ids[a].get_index());
        let mut p = Script((a * 16 + b) as u32 * 1000003 + m * 7919);
        p.next(2);
        let rotation = Mat44::rotation(body.get_rotation());
        let world_space_normal = rotation.multiply_3x3(p.dir()).normalized();
        let min_depth = if p.next(4) == 0 { -0.1 } else { -0.02 };
        let penetration_depth = p.f(min_depth, self.depth);
        let base_offset = body.get_center_of_mass_position() + p.v(1.0);
        let mut manifold = ContactManifold {
            base_offset,
            world_space_normal,
            penetration_depth,
            sub_shape_id1: SubShapeID::from_value(p.next(2) << 16 | m),
            sub_shape_id2: SubShapeID::from_value(p.next(3).wrapping_sub(1)),
            relative_contact_points_on1: Default::default(),
            relative_contact_points_on2: Default::default(),
        };
        let com = Vec3::from(body.get_center_of_mass_position() - base_offset);
        for k in 0..1 + p.next(4) {
            let mut local = p.v(1.0);
            if k == 0 {
                local += self.changes[a][b] as f32 * Vec3::replicate(0.0625);
            }
            let on1 = com + rotation.multiply_3x3(local);
            manifold.relative_contact_points_on1.push(on1);
            manifold.relative_contact_points_on2.push(on1 - penetration_depth * world_space_normal);
        }
        if swap { manifold.swap_shapes() } else { manifold }
    }

    fn add_contacts(&mut self, bodies: Bodies, writers: &mut [ContactWriter; 2]) {
        let is_static = |id: BodyID| bodies.get(id.get_index()).is_static();
        for a in 0..self.ids.len() {
            for b in a + 1..self.ids.len() {
                if self.s.next(3) == 0 || is_static(self.ids[a]) && is_static(self.ids[b]) {
                    continue;
                }
                let writer = &mut writers[self.s.next(2) as usize];
                let swap = self.s.next(2) != 0;
                let (first, second) = if swap { (b, a) } else { (a, b) };
                let [body1, body2] = [first, second].map(|i| bodies.get(self.ids[i].get_index()));
                if self.s.next(4) != 0 {
                    let handled = writer.get_contacts_from_cache(body1, body2);
                    self.log.u(handled.into());
                    if handled {
                        continue;
                    }
                }
                let has_pair = writer.add_body_pair(body1, body2);
                self.log.u(has_pair.into());
                if !has_pair {
                    continue;
                }
                if self.s.next(4) == 0 {
                    self.changes[a][b] += 1;
                }
                let mut link = true;
                for m in 0..1 + self.s.next(3) {
                    writer.add_contact_constraint(&mut link, body1, body2, &self.manifold(bodies, a, b, m, swap));
                }
                self.log.u(link.into());
            }
        }
    }

    fn add_ccd_contacts(&mut self, bodies: Bodies, writer: &mut ContactWriter) {
        for _ in 0..self.s.next(4) {
            let num_bodies = self.ids.len() as u32;
            let (a, b) = (self.s.next(num_bodies) as usize, self.s.next(num_bodies) as usize);
            let [body1, body2] = [a, b].map(|i| bodies.get(self.ids[i].get_index()));
            if a == b || body1.is_sensor() || body2.is_sensor() {
                continue;
            }
            let m = self.s.next(4);
            let mut s = ContactSettings::default();
            writer.on_ccd_contact_added(body1, body2, &self.manifold(bodies, a.min(b), a.max(b), m, b < a), &mut s);
            self.log.f(s.combined_friction);
            self.log.f(s.combined_restitution);
            self.log.u(s.is_sensor.into());
            [s.inv_mass_scale1, s.inv_inertia_scale1, s.inv_mass_scale2, s.inv_inertia_scale2]
                .into_iter()
                .for_each(|v| self.log.f(v));
        }
    }

    /// Solves an island, at once or in batches. Returns the number of position steps.
    fn solve(
        &mut self,
        context: &ContactContext,
        bodies: Bodies,
        contacts: &Contacts,
        handles: &[AtomicU32],
        ratio: f32,
        batch: usize,
    ) -> u32 {
        contacts.indices_to_handles(handles);
        contacts.sort(handles);
        for handle in handles {
            let c = contacts.get(handle.load(Relaxed));
            [c.body1, c.body2].into_iter().for_each(|id| self.log.u(id.get_index_and_sequence_number()));
            self.log.0.extend(c.sort_key);
        }
        let mut steps = CalculateSolverSteps::new(context.settings);
        // Batches do not share bodies in a step, but one after the other must also be right
        let mut solvers: Vec<_> = handles.chunks(batch).map(|_| ContactSolver::default()).collect();
        if let [solver] = &mut solvers[..] {
            // With the memory of the last island
            std::mem::swap(solver, &mut self.solver);
        }
        for (solver, handles) in solvers.iter_mut().zip(handles.chunks(batch)) {
            solver.load(contacts, handles, bodies);
            solver.warm_start(contacts, bodies, ratio, Some(&mut steps));
            solver.store_velocities(bodies);
        }
        steps.finalize();
        let (velocity_steps, position_steps) = (steps.get_num_velocity_steps(), steps.get_num_position_steps());
        let num_callbacks = steps.get_num_on_contact_solved_callbacks();
        self.log.0.extend([velocity_steps, position_steps, num_callbacks]);
        let mut num_steps = 0;
        while num_steps < velocity_steps {
            let mut any = false;
            for solver in &mut solvers {
                solver.load_velocities(bodies);
                any |= solver.solve_velocity(contacts);
                solver.store_velocities(bodies);
            }
            if !any {
                break;
            }
            num_steps += 1;
        }
        self.log.u(num_steps);
        solvers.iter().for_each(|solver| self.system.contacts.store_applied_impulses(contacts, solver));
        if num_callbacks > 0 {
            self.system.contacts.report_contacts_solved(
                context.step,
                context.callbacks,
                contacts,
                handles,
                num_callbacks,
            );
        }
        if let [solver] = &mut solvers[..] {
            std::mem::swap(solver, &mut self.solver);
        }
        position_steps
    }

    fn step(&mut self, o: &mut Log) {
        let delta_time = if self.s.next(2) == 0 { 1.0 / 60.0 } else { 1.0 / 30.0 };
        let ratio = if self.s.next(2) == 0 { 1.0 } else { 0.5 };
        let batch = [usize::MAX, 1, 3][self.s.next(3) as usize];
        let (listener, system, ids) = (self.listener.clone(), self.system.clone(), self.ids.clone());
        let hash_calls = |o: &mut Log| listener.0.lock().unwrap().1.hash(o);
        let callbacks = system.contacts.get_callbacks();
        let lock = system.bodies.lock_all_bodies();
        let bodies = lock.bodies();
        let context = ContactContext {
            step: StepContext::new(bodies, &NoBroadPhase, &system.contacts),
            callbacks: &callbacks,
            settings: &system.settings,
            gravity: system.gravity,
            delta_time,
            active_bodies: system.bodies.active_bodies(),
            islands: &system.islands,
        };

        let mut counts = {
            let [mut job0, mut job1] = [0, 1].map(|job| system.contacts.begin_job(Some(job)));
            let mut writers = [job0.writer(context), job1.writer(context)];
            self.add_contacts(bodies, &mut writers);
            writers.map(ContactWriter::finish).to_vec()
        };
        let contacts = system.contacts.take_contacts();
        self.log.u(contacts.len());
        self.log.hash(o);
        hash_calls(o);

        let active = context.active_bodies.get_active_bodies(EBodyType::RigidBody);
        let islands = system.islands.finalize(active.iter().map(|id| id.get_index()), &[], contacts.len());
        let mut position_steps = Vec::new();
        for island in 0..islands.len() {
            let handles = islands.contacts(island);
            let has_contacts = !handles.is_empty();
            position_steps.push(if has_contacts {
                self.solve(&context, bodies, &contacts, handles, ratio, batch)
            } else {
                0
            });
        }
        self.log.hash(o);
        hash_calls(o);
        let each_body = || ids.iter().map(|id| bodies.get_step(id.get_index()));
        for body in each_body() {
            self.log.v(body.get_linear_velocity());
            self.log.v(body.get_angular_velocity());
            self.log.u(body.is_active().into());
        }
        self.log.hash(o);

        if self.reset_velocities {
            for body in each_body().filter(|body| !body.is_static()) {
                body.set_linear_velocity(Vec3::zero());
                body.set_angular_velocity(Vec3::zero());
            }
        }

        let mut job = system.contacts.begin_job(None);
        let mut writer = job.writer(context);
        self.add_ccd_contacts(bodies, &mut writer);
        counts.push(writer.finish());
        drop(job);
        self.log.hash(o);
        hash_calls(o);

        for body in each_body().filter(|body| body.is_active()) {
            body.clamp_linear_velocity();
            body.clamp_angular_velocity();
            body.add_rotation_step(body.get_angular_velocity() * delta_time);
            body.add_position_step(body.get_linear_velocity() * delta_time);
        }
        for (island, steps) in (0..).zip(position_steps) {
            let handles = islands.contacts(island);
            let is_wrong = |_: &u32| contacts.solve_position(handles, bodies, context.settings);
            self.log.u((0..steps).take_while(is_wrong).count() as u32);
        }
        for body in each_body() {
            self.log.r(body.get_center_of_mass_position());
            let q = body.get_rotation().get_xyzw();
            (0..4).for_each(|i| self.log.f(q[i]));
        }
        self.log.hash(o);

        counts.iter().for_each(|c| o.0.extend([c.num_body_pairs, c.num_manifolds, c.errors]));
        let (num_body_pairs, num_manifolds) =
            (counts.iter().map(|c| c.num_body_pairs).sum(), counts.iter().map(|c| c.num_manifolds).sum());
        system.contacts.finalize_cache_and_call_contact_removed(
            context.step,
            &callbacks,
            num_body_pairs,
            num_manifolds,
        );
        system.contacts.recycle(contacts);
        hash_calls(o);
        for &a in &ids {
            for &b in &ids {
                self.log.u(system.contacts.were_bodies_in_contact(a, b).into());
            }
        }
        let mut recorder = StateRecorder::default();
        system.contacts.save_state(&mut recorder, None).unwrap();
        // The sign of a NaN differs per CPU and compiler. The floats are not aligned.
        let mut data = recorder.get_data().to_vec();
        let mut at = 0;
        while let Some(i) = data[at..].windows(4).position(|bytes| bytes == [0, 0, 0xc0, 0xff]) {
            data[at + i + 3] = 0x7f;
            at += i + 4;
        }
        self.log.u(data.len() as u32);
        self.log.u64(hash_bytes(&data, HASH_SEED));
        self.log.hash(o);

        let sleep = self.s.next(2 * ids.len() as u32) as usize;
        if let Some(&id) = ids.get(sleep)
            && !bodies.get(id.get_index()).is_static()
        {
            context.active_bodies.deactivate(bodies.arrays(), &[id]);
        }
    }
}

#[test]
fn contact_solver() {
    let golden = Golden::load("physics.contact_solver");
    golden.check("steps", |i, o| {
        let (seed, num_steps) = (i.u32(), i.u32());
        for w in 0..32 {
            let mut log = Log::default();
            let mut world = World::new(seed.wrapping_add(0x9e3779b9_u32.wrapping_mul(w)), None);
            (0..num_steps).for_each(|_| world.step(&mut log));
            if w == 0 { o.u32s(&log.0) } else { o.u64(log.get_hash()) }
        }
    });
    golden.check("not_a_number", |i, o| {
        let mut world = World::new(i.u32(), None);
        let mut log = Log::default();
        for n in 0..3 {
            log.0.clear();
            world.reset_velocities = n == 2;
            world.step(&mut log);
        }
        o.u64(log.get_hash());
    });
    golden.check("overflow", |i, o| {
        let mut run = |seed: u32, scale: f32| {
            let mut world = World::new(seed, Some(scale));
            world.reset_velocities = true;
            let mut log = Log::default();
            world.step(&mut log);
            o.u64(log.get_hash());
        };
        let (seed, scale) = (i.u32(), i.f32());
        for w in 0..8 {
            run(seed.wrapping_add(0x9e3779b9_u32.wrapping_mul(w)), scale);
        }
        // Friction with mass in one direction only
        (0..2).for_each(|_| run(i.u32(), i.f32()));
    });
}
