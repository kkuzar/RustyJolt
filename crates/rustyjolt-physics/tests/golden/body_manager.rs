// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The same operations as in C++ give the same IDs, active list and saved bytes. See `oracle/src/PhysBodyManager.cpp`.

use rustyjolt_core::hash_combine;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out, Random};
use std::sync::{Arc, Mutex};

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        4
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 3)
    }
}

/// Hashes the calls in their order.
#[derive(Default)]
struct Listener(Mutex<u64>);

impl Listener {
    fn add(&self, kind: u32, id: BodyID, user_data: u64) {
        let mut hash = self.0.lock().unwrap();
        hash_combine(&mut hash, &kind);
        hash_combine(&mut hash, &id);
        hash_combine(&mut hash, &user_data);
    }
}

impl BodyActivationListener for Listener {
    fn on_body_activated(&self, id: BodyID, user_data: u64) {
        self.add(1, id, user_data);
    }

    fn on_body_deactivated(&self, id: BodyID, user_data: u64) {
        self.add(2, id, user_data);
    }
}

struct EvenFilter;

impl StateRecorderFilter for EvenFilter {
    fn should_save_body(&self, body: BodyRef) -> bool {
        body.get_index().is_multiple_of(2)
    }
}

struct World {
    random: Random,
    listener: Arc<Listener>,
    shape: Shape,
    bodies: BodyManager,
    free: Vec<Body>,
    num_created: u64,
}

impl World {
    fn new(seed: u32, max_bodies: u32) -> Self {
        let listener = Arc::new(Listener::default());
        let bodies = BodyManager::new(max_bodies, 4, Arc::new(Layers));
        bodies.active_bodies().set_listener(Some(listener.clone()));
        let shape = BoxShape::new(Vec3::new(0.5, 1.0, 2.0), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
        Self { random: Random::new(seed), listener, shape, bodies, free: Vec::new(), num_created: 0 }
    }

    fn new_body(&mut self) -> Body {
        let [kind, layer, position] = [8, 8, 100].map(|n| self.random.bits() % n);
        let motion_type = match kind {
            0 | 1 => EMotionType::Static,
            2 | 3 => EMotionType::Kinematic,
            _ => EMotionType::Dynamic,
        };
        let position = RVec3::new(position as Real, kind as Real, layer as Real);
        let layer = ObjectLayer(layer as _);
        let mut settings =
            BodyCreationSettings::new(self.shape.clone(), position, Quat::identity(), motion_type, layer);
        settings.allow_dynamic_or_kinematic = kind == 0;
        settings.motion_quality = quality(!layer.0.is_multiple_of(2));
        self.num_created += 1;
        settings.user_data = self.num_created;
        Body::new(&settings, &Layers).unwrap()
    }

    fn in_world(&self, id: BodyID) -> bool {
        self.bodies.arrays().get_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE)
    }

    fn set_in_world(&self, id: BodyID, v: bool) {
        self.bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, v);
    }

    fn pick(&mut self, in_world: bool) -> BodyID {
        let mut found = self.bodies.get_body_ids();
        found.retain(|&id| self.in_world(id) == in_world);
        let r = self.random.bits() as usize;
        if found.is_empty() { BodyID::INVALID } else { found[r % found.len()] }
    }

    fn pick_many(&mut self) -> Vec<BodyID> {
        (0..self.random.bits() % 6).map(|_| self.pick(true)).collect()
    }

    fn activate(&self, ids: &[BodyID]) {
        let mut lock = self.bodies.body_lock_interface().write_multi(ids);
        for i in 0..ids.len() {
            if let Some(body) = lock.body(i).filter(|body| !body.as_ref().is_static()) {
                body.as_step().reset_sleep_timer();
            }
        }
        self.bodies.activate_bodies(ids);
    }

    fn deactivate(&self, ids: &[BodyID]) {
        let _lock = self.bodies.body_lock_interface().write_multi(ids);
        self.bodies.deactivate_bodies(ids);
    }

    fn operation(&mut self, hash: &mut u64) {
        let operation = self.random.bits() % 16;
        match operation {
            0..=3 => {
                let old =
                    if !self.free.is_empty() && self.random.bits().is_multiple_of(2) { self.free.pop() } else { None };
                let body = old.unwrap_or_else(|| self.new_body());
                let result = if operation == 0 {
                    let index = self.random.bits() % (self.bodies.get_max_bodies() + 2);
                    let id = BodyID::with_sequence_number(index, self.random.bits() as u8);
                    self.bodies.add_body_with_custom_id(body, id).map(|()| id)
                } else {
                    self.bodies.add_body(body)
                };
                hash_combine(hash, &u32::from(result.is_ok()));
                hash_combine(hash, result.as_ref().unwrap_or(&BodyID::INVALID));
                self.free.extend(result.err());
            }
            4..=6 => {
                let id = self.pick(false);
                if !id.is_invalid() {
                    self.set_in_world(id, true);
                    if operation != 4 {
                        self.activate(&[id]);
                    }
                }
            }
            7 => {
                let id = self.pick(true);
                if !id.is_invalid() {
                    self.deactivate(&[id]);
                    self.set_in_world(id, false);
                }
            }
            8 | 9 => {
                let mut ids = Vec::new();
                for _ in 0..1 + self.random.bits() % 3 {
                    let id = self.pick(false);
                    if !id.is_invalid() && !ids.contains(&id) {
                        ids.push(id);
                    }
                }
                if operation == 8 {
                    let bodies = self.bodies.remove_bodies(&ids);
                    self.free.extend(bodies.into_iter().map(Option::unwrap));
                } else {
                    self.bodies.destroy_bodies(&ids);
                }
            }
            10 | 11 => {
                let ids = self.pick_many();
                self.activate(&ids);
            }
            12 => {
                let ids = self.pick_many();
                self.deactivate(&ids);
            }
            13 => {
                let id = self.pick(true);
                let quality = quality(!self.random.bits().is_multiple_of(2));
                if !id.is_invalid() {
                    self.bodies.active_bodies().set_motion_quality(self.bodies.arrays(), id, quality);
                }
            }
            14 => {
                let in_world = self.random.bits().is_multiple_of(2);
                let id = self.pick(in_world);
                if let Some(mut body) = self.bodies.body_lock_interface().write(id) {
                    self.bodies.invalidate_contact_cache_for_body(body.body().as_step());
                }
            }
            _ => {
                if self.random.bits().is_multiple_of(4) {
                    self.bodies.validate_contact_cache_for_all_bodies();
                }
            }
        }
    }

    fn hash_state(&self, hash: &mut u64) {
        let (arrays, active) = (self.bodies.arrays(), self.bodies.active_bodies());
        hash_combine(hash, &self.bodies.get_num_bodies());
        for id in self.bodies.get_body_ids() {
            let index = id.get_index();
            hash_combine(hash, &id);
            hash_combine(hash, &arrays.get_user_data(index));
            hash_combine(hash, &u32::from(arrays.get_flag(index, body_flags::INVALIDATE_CONTACT_CACHE)));
            hash_combine(hash, &arrays.get_index_in_active_bodies(index));
        }
        let ids = active.get_active_bodies(EBodyType::RigidBody);
        hash_combine(hash, &(ids.len() as u32));
        ids.iter().for_each(|id| hash_combine(hash, id));
        hash_combine(hash, &active.get_num_active_ccd_bodies());
        hash_combine(hash, &*self.listener.0.lock().unwrap());
    }

    fn save(&self, filter: Option<&dyn StateRecorderFilter>) -> StateRecorder {
        let mut stream = StateRecorder::default();
        self.bodies.save_state(self.bodies.lock_all_bodies().bodies(), &mut stream, filter).unwrap();
        stream
    }
}

fn quality(linear_cast: bool) -> EMotionQuality {
    if linear_cast { EMotionQuality::LinearCast } else { EMotionQuality::Discrete }
}

fn put_bytes(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    for bytes in bytes.chunks(4) {
        let mut word = [0; 4];
        word[..bytes.len()].copy_from_slice(bytes);
        o.u32(u32::from_le_bytes(word));
    }
}

fn script(i: &mut In, o: &mut Out) {
    let seed = i.u32();
    let mut world = World::new(seed, [0, 1, 3, 20, 200][i.u32() as usize]);
    for _ in 0..8 {
        let mut hash = 0;
        for _ in 0..500 {
            world.operation(&mut hash);
            world.hash_state(&mut hash);
        }
        o.u64(hash);
    }
    let s = world.bodies.get_body_stats();
    let rigid = [s.num_bodies_static, s.num_bodies_dynamic, s.num_active_bodies_dynamic];
    let kinematic = [s.num_bodies_kinematic, s.num_active_bodies_kinematic];
    [s.num_bodies, s.max_bodies].into_iter().chain(rigid).chain(kinematic).for_each(|v| o.u32(v));
    [s.num_soft_bodies, s.num_active_soft_bodies].into_iter().for_each(|v| o.u32(v));
}

fn state(i: &mut In, o: &mut Out) {
    let mut world = World::new(i.u32(), 8);
    let filter: Option<&dyn StateRecorderFilter> = if i.u32() != 0 { Some(&EvenFilter) } else { None };
    (0..200).for_each(|_| world.operation(&mut 0));
    let mut saved = world.save(filter);
    put_bytes(o, saved.get_data());

    for _ in 0..10 {
        let id = world.pick(true);
        let activate = world.random.bits().is_multiple_of(2);
        if id.is_invalid() {
            continue;
        }
        if activate {
            world.activate(&[id]);
        } else {
            world.deactivate(&[id]);
        }
        let mut lock = world.bodies.body_lock_interface().write(id).unwrap();
        if lock.body().as_ref().is_active() {
            lock.body().as_step().set_linear_velocity(Vec3::new(1.0, 2.0, 3.0));
        }
    }
    world.bodies.restore_state(&mut world.bodies.lock_all_bodies(), &mut saved).unwrap();
    o.u32(1);
    let hash_state = |world: &World| {
        let mut hash = 0;
        world.hash_state(&mut hash);
        hash
    };
    o.u64(hash_state(&world));
    o.u32(world.save(filter).is_equal(&saved).into());

    let id = world.pick(true);
    if !id.is_invalid() {
        let mut one = StateRecorder::default();
        let lock = world.bodies.body_lock_interface().read(id).unwrap();
        world.bodies.save_body_state(lock.body(), &mut one).unwrap();
        let is_active = lock.body().is_active();
        drop(lock);
        put_bytes(o, one.get_data());
        if is_active {
            world.deactivate(&[id]);
        } else {
            world.activate(&[id]);
        }
        let mut lock = world.bodies.body_lock_interface().write(id).unwrap();
        world.bodies.restore_body_state(&mut lock.body(), &mut one).unwrap();
        drop(lock);
        o.u64(hash_state(&world));
    }
}

#[test]
fn body_ids() {
    let g = Golden::load("physics.body_ids");
    g.check("script", script);
    g.check("state", state);
    g.check("locks", |i, o| o.u32(BodyManager::new(1, i.u32(), Arc::new(Layers)).shards().len() as u32));
}
