// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Random calls of the body interface, equal to those of `oracle/src/PhysBodyInterface.cpp`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use rustyjolt_core::hash_combine;
use rustyjolt_geometry::AABox;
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

struct Filter(u32);

impl BroadPhaseLayerFilter for Filter {
    fn should_collide(&self, layer: BroadPhaseLayer) -> bool {
        u32::from(layer.0) != self.0 % 6
    }
}

impl ObjectLayerFilter for Filter {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        u32::from(layer.0) != self.0 % 11
    }
}

struct World {
    random: Random,
    hash: u64,
    listener: Arc<Listener>,
    shapes: [Shape; 3],
    bodies: BodyManager,
    broad_phase: BroadPhaseQuadTree,
    ids: Vec<BodyID>,
}

fn range(random: &mut Random, min: f32, max: f32) -> f32 {
    min + (max - min) * ((random.bits() >> 8) as f32 / 16_777_216.0)
}

fn range3(random: &mut Random, min: f32, max: f32) -> Vec3 {
    let [x, y, z] = [(); 3].map(|()| range(random, min, max));
    Vec3::new(x, y, z)
}

/// Often 0 or so small that it does not activate a body.
fn random_vector(random: &mut Random) -> Vec3 {
    let r = random.bits() % 8;
    let v = range3(random, -10.0, 10.0);
    match r {
        0 | 1 => Vec3::zero(),
        2 => 1.0e-8 * v,
        _ => v,
    }
}

fn random_rotation(random: &mut Random) -> Quat {
    let x = range(random, 0.1, 1.0);
    let [y, z, w] = [(); 3].map(|()| range(random, -1.0, 1.0));
    Quat::new(x, y, z, w).normalized()
}

/// The values of the getters, as words.
#[derive(Default)]
struct Words(Vec<u32>);

impl Words {
    fn u32(&mut self, v: u32) {
        self.0.push(v);
    }

    fn u64(&mut self, v: u64) {
        self.0.extend([v as u32, (v >> 32) as u32]);
    }

    fn bool(&mut self, v: bool) {
        self.u32(v.into());
    }

    fn f32s(&mut self, v: &[f32]) {
        v.iter().for_each(|v| self.u32(v.to_bits()));
    }
}

fn put(o: &mut Words, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

fn put_quat(o: &mut Words, q: Quat) {
    o.f32s(&[q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
}

#[cfg(not(feature = "double-precision"))]
fn put_r(o: &mut Words, v: RVec3) {
    put(o, v);
}

#[cfg(feature = "double-precision")]
fn put_r(o: &mut Words, v: RVec3) {
    [v[0], v[1], v[2]].iter().for_each(|v| o.u64(v.to_bits()));
}

fn put_column(o: &mut Words, v: Vec4) {
    o.f32s(&[v[0], v[1], v[2], v[3]]);
}

fn put_transform(o: &mut Words, m: RMat44) {
    (0..3).for_each(|i| put_column(o, m.get_column4(i)));
    put_r(o, m.get_translation());
    if cfg!(not(feature = "double-precision")) {
        o.f32s(&[1.0]);
    }
}

impl World {
    fn new(seed: u32) -> Self {
        let listener = Arc::new(Listener::default());
        let bodies = BodyManager::new(12, 4, Arc::new(Layers));
        bodies.active_bodies().set_listener(Some(listener.clone()));
        let new_box = |x, y, z| BoxShape::new(Vec3::new(x, y, z), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
        let shapes = [new_box(0.5, 1.0, 2.0), SphereShape::new(1.5, None).unwrap().into(), new_box(1.0, 0.25, 0.5)];
        let broad_phase = BroadPhaseQuadTree::new(&bodies);
        Self { random: Random::new(seed), hash: 0, listener, shapes, bodies, broad_phase, ids: Vec::new() }
    }

    fn settings(&mut self) -> BodyCreationSettings {
        let r = self.random.bits();
        let position = range3(&mut self.random, -5.0, 5.0).into();
        let rotation = random_rotation(&mut self.random);
        let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic, EMotionType::Dynamic]
            [(r >> 5) as usize % 4];
        let shape = self.shapes[(r >> 3) as usize % 3].clone();
        let mut settings =
            BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer(((r >> 7) % 8) as _));
        settings.allow_dynamic_or_kinematic = (r >> 10).is_multiple_of(2);
        settings.is_sensor = (r >> 11).is_multiple_of(4);
        settings.allow_sleeping = !(r >> 13).is_multiple_of(4);
        settings.motion_quality = quality(!(r >> 15).is_multiple_of(2));
        settings.user_data = r.into();
        settings
    }

    fn get<R>(&self, id: BodyID, f: impl FnOnce(BodyRef) -> R) -> Option<R> {
        self.bodies.body_lock_interface().read(id).map(|lock| f(lock.body()))
    }

    fn in_world(&self, id: BodyID) -> bool {
        self.get(id, |body| body.is_in_broad_phase()) == Some(true)
    }

    /// A new body, one that was destroyed, or the invalid ID.
    fn pick(&mut self) -> BodyID {
        let r = self.random.bits();
        let n = self.ids.len();
        if n == 0 || r.is_multiple_of(32) { BodyID::INVALID } else { self.ids[n - 1 - (r >> 5) as usize % n.min(16)] }
    }

    /// Different bodies in or not in the world.
    fn pick_many(&mut self, in_world: bool) -> Vec<BodyID> {
        let mut ids = Vec::new();
        for _ in 0..self.random.bits() % 6 {
            let id = self.pick();
            if self.get(id, |body| body.is_in_broad_phase()) == Some(in_world) && !ids.contains(&id) {
                ids.push(id);
            }
        }
        ids
    }

    fn created(&mut self, id: Option<BodyID>) {
        hash_combine(&mut self.hash, &id.unwrap_or_default());
        self.ids.extend(id);
    }

    fn operation(&mut self) {
        let [operation, k] = [self.random.bits() % 53, self.random.bits()];
        let id = self.pick();
        let random = &mut self.random;
        let [v1, v2] = [(); 2].map(|()| random_vector(random));
        let p = RVec3::from(range3(random, -5.0, 5.0));
        let q = random_rotation(random);
        let f = range(random, 0.0, 20.0);
        let b = random.bits().is_multiple_of(2);
        let activation =
            if random.bits().is_multiple_of(2) { EActivation::Activate } else { EActivation::DontActivate };
        let (exists, in_world) = (self.get(id, |_| ()).is_some(), self.in_world(id));
        if (matches!(operation, 30..=37) || operation == 10) && exists && !in_world {
            return;
        }
        if operation < 2 || operation == 4 {
            let settings = self.settings();
            let bi = BodyInterface::new(&self.bodies, &self.broad_phase);
            let custom = BodyID::with_sequence_number(k % 12, (k >> 8) as u8);
            let id = match operation {
                0 => bi.create_body(&settings),
                1 => bi.create_and_add_body(&settings, activation),
                _ => bi.create_body_with_id(custom, &settings).map(|()| custom),
            };
            return self.created(id.ok());
        }
        let many = match operation {
            8 => self.pick_many(false),
            9 | 12 | 13 => self.pick_many(true),
            _ => Vec::new(),
        };
        let bi = BodyInterface::new(&self.bodies, &self.broad_phase);
        match operation {
            2 if exists && !in_world => bi.destroy_body(id),
            3 if exists && !in_world => {
                let id = bi.assign_body_id(bi.unassign_body_id(id).unwrap()).ok();
                self.created(Some(id.unwrap()));
            }
            2 | 3 => {}
            5 | 6 | 51 | 52 => {
                if !in_world {
                    bi.add_body(id, activation).unwrap();
                }
            }
            7 => bi.remove_body(id),
            8 => {
                let mut ids = many;
                let state = bi.add_bodies_prepare(&mut ids).unwrap();
                if k.is_multiple_of(4) {
                    bi.add_bodies_abort(&mut ids, state);
                } else {
                    bi.add_bodies_finalize(&mut ids, state, activation).unwrap();
                }
                ids.iter().for_each(|id| hash_combine(&mut self.hash, id));
            }
            9 => bi.remove_bodies(&mut { many }),
            10 => bi.activate_body(id),
            11 => bi.deactivate_body(id),
            12 => bi.activate_bodies(&many),
            13 => bi.deactivate_bodies(&many),
            14 => {
                let (center, two) = (Vec3::from(p), Vec3::replicate(2.0));
                bi.activate_bodies_in_aabox(&AABox::new(center - two, center + two), &Filter(k), &Filter(k));
            }
            15 => {
                // C++ writes to a null pointer for a static body
                if self.get(id, |body| body.is_static()) != Some(true) {
                    bi.reset_sleep_timer(id);
                }
            }
            16 => bi.set_shape(id, self.shapes[k as usize % 3].clone(), b, activation).unwrap(),
            17 => bi.notify_shape_changed(id, 0.1 * v1, b, activation).unwrap(),
            18 => bi.set_object_layer(id, ObjectLayer((k % 8) as _)).unwrap(),
            19 => bi.set_position_and_rotation(id, p, q, activation),
            20 => {
                let (mut position, mut rotation) = (bi.get_position(id), bi.get_rotation(id));
                match k % 4 {
                    1 => position += RVec3::from(Vec3::new(1.0e-5, 0.0, 0.0)),
                    2 => rotation = q,
                    3 => position = p,
                    _ => {}
                }
                bi.set_position_and_rotation_when_changed(id, position, rotation, activation);
            }
            21 => bi.set_position(id, p, activation),
            22 => bi.set_rotation(id, q, activation),
            23 => {
                if self.get(id, |body| body.is_static()) != Some(true) {
                    let (position, rotation) = if b { (p, q) } else { (bi.get_position(id), bi.get_rotation(id)) };
                    bi.move_kinematic(id, position, rotation, 0.1 + f);
                }
            }
            24 => bi.set_linear_and_angular_velocity(id, v1, v2),
            25 => bi.set_linear_velocity(id, v1),
            26 => bi.add_linear_velocity(id, v1),
            27 => bi.add_linear_and_angular_velocity(id, v1, v2),
            28 => bi.set_angular_velocity(id, v1),
            29 => bi.set_position_rotation_and_velocity(id, p, q, v1, v2),
            30 => bi.add_force(id, v1, activation),
            31 => bi.add_force_at(id, v1, p, activation),
            32 => bi.add_torque(id, v1, activation),
            33 => bi.add_force_and_torque(id, v1, v2, activation),
            34 => bi.add_impulse(id, v1),
            35 => bi.add_impulse_at(id, v1, p),
            36 => bi.add_angular_impulse(id, v1),
            37 => {
                let (up, gravity) = (Vec3::axis_y(), Vec3::new(0.0, -9.81, 0.0));
                let applied = bi.apply_buoyancy_impulse(id, p, up, 1.0 + f, 0.5, 0.1, v1, gravity, 0.01);
                hash_combine(&mut self.hash, &u32::from(applied));
            }
            38 => {
                let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][k as usize % 3];
                let can_move = self.get(id, |body| body.can_be_kinematic_or_dynamic()) != Some(false);
                if can_move || motion_type == EMotionType::Static {
                    bi.set_motion_type(id, motion_type, activation);
                }
            }
            39 => bi.set_motion_quality(id, quality(b)),
            40 => {
                bi.set_restitution(id, f);
                bi.set_friction(id, 2.0 * f);
            }
            41 => bi.set_gravity_factor(id, f),
            42 => bi.set_max_linear_velocity(id, f),
            43 => bi.set_max_angular_velocity(id, f),
            44 => bi.set_use_manifold_reduction(id, b),
            45 => bi.set_is_sensor(id, b),
            46 => {
                let group = CollisionGroup { group_filter: None, group_id: k % 100, sub_group_id: k % 7 };
                bi.set_collision_group(id, group);
            }
            47 => bi.set_user_data(id, k.into()),
            48 => bi.invalidate_contact_cache(id),
            49 => self.broad_phase.optimize().unwrap(),
            _ => {
                // Time passes for the sleep timers
                if k.is_multiple_of(4) {
                    self.bodies.validate_contact_cache_for_all_bodies();
                }
                for id in self.bodies.get_body_ids() {
                    let mut lock = self.bodies.body_lock_interface().write(id).unwrap();
                    if lock.body().as_ref().is_active() {
                        lock.body().as_step().update_sleep_state_internal(0.1, 1000.0, 1000.0);
                    }
                }
            }
        }
    }

    /// All getters, also for a body that does not exist.
    fn hash_body(&mut self, id: BodyID) {
        let bi = BodyInterface::new(&self.bodies, &self.broad_phase);
        let o = &mut Words::default();
        let (position, rotation) = bi.get_position_and_rotation(id);
        put_r(o, position);
        put_quat(o, rotation);
        let (linear, angular) = bi.get_linear_and_angular_velocity(id);
        put(o, linear);
        put(o, angular);
        put_r(o, bi.get_position(id));
        put_quat(o, bi.get_rotation(id));
        put_r(o, bi.get_center_of_mass_position(id));
        put_transform(o, bi.get_world_transform(id));
        put_transform(o, bi.get_center_of_mass_transform(id));
        put(o, bi.get_linear_velocity(id));
        put(o, bi.get_angular_velocity(id));
        put(o, bi.get_point_velocity(id, RVec3::new(1.0, 2.0, 3.0)));
        o.bool(bi.is_added(id));
        o.bool(bi.is_active(id));
        o.u32(bi.get_object_layer(id).0.into());
        o.u32(bi.get_body_type(id) as u32);
        o.u32(bi.get_motion_type(id) as u32);
        o.u32(bi.get_motion_quality(id) as u32);
        o.f32s(&[bi.get_restitution(id), bi.get_friction(id), bi.get_gravity_factor(id)]);
        o.f32s(&[bi.get_max_linear_velocity(id), bi.get_max_angular_velocity(id)]);
        o.bool(bi.get_use_manifold_reduction(id));
        o.bool(bi.is_sensor(id));
        o.u64(bi.get_user_data(id));
        let group = bi.get_collision_group(id);
        o.u32(group.group_id);
        o.u32(group.sub_group_id);
        let shape = bi.get_transformed_shape(id);
        o.u32(shape.body_id.get_index_and_sequence_number());
        if self.get(id, |_| ()).is_some() {
            put_r(o, shape.shape_position_com);
            put_quat(o, shape.shape_rotation);
        }
        let address = |shape: &Option<Shape>| shape.as_ref().map(Shape::as_ptr);
        let actual = address(&bi.get_shape(id));
        o.u32(self.shapes.iter().position(|shape| Some(shape.as_ptr()) == actual).unwrap_or(3) as u32);
        o.bool(address(&shape.shape) == actual);
        o.bool(Arc::ptr_eq(&bi.get_material(id, SubShapeID::default()), default_physics_material()));
        if self.get(id, |body| body.is_dynamic()) != Some(false) {
            let inertia = bi.get_inverse_inertia(id);
            (0..4).for_each(|i| put_column(o, inertia.get_column4(i)));
        }
        self.get(id, |body| {
            let bounds = body.get_world_space_bounds();
            put(o, bounds.min);
            put(o, bounds.max);
            o.bool(body.is_collision_cache_invalid());
            o.u32(self.bodies.arrays().get_index_in_active_bodies(id.get_index()));
            // Also the forces and the sleep timer
            let mut stream = StateRecorder::default();
            self.bodies.save_body_state(body, &mut stream).unwrap();
            stream.get_data().iter().for_each(|&byte| o.u32(byte.into()));
        });
        o.0.iter().for_each(|word| hash_combine(&mut self.hash, word));
    }

    fn hash_all(&mut self) {
        let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
        let all = AABox::new(Vec3::replicate(-1000.0), Vec3::replicate(1000.0));
        self.broad_phase.collide_aabox(&all, &mut hits, &(), &());
        let active = self.bodies.active_bodies();
        hits.hits.extend(active.get_active_bodies(EBodyType::RigidBody));
        hits.hits.iter().for_each(|id| hash_combine(&mut self.hash, id));
        hash_combine(&mut self.hash, &active.get_num_active_ccd_bodies());
        hash_combine(&mut self.hash, &*self.listener.0.lock().unwrap());
        self.bodies.get_body_ids().into_iter().for_each(|id| self.hash_body(id));
        let id = self.pick();
        self.hash_body(id);
    }
}

fn quality(linear_cast: bool) -> EMotionQuality {
    if linear_cast { EMotionQuality::LinearCast } else { EMotionQuality::Discrete }
}

fn script(i: &mut In, o: &mut Out) {
    // The second number is for C++: with or without locks
    let mut world = World::new(i.u32s::<2>()[0]);
    for n in 0..1000 {
        world.operation();
        world.hash_all();
        if n % 20 == 19 {
            o.u64(world.hash);
        }
    }
}

#[test]
fn body_interface() {
    Golden::load("physics.body_interface").check("script", script);
}
