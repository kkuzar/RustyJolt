// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Updates of bodies that overlap, with all callbacks. See `oracle/src/PhysProcessPair.cpp`.

use super::put;
use rustyjolt_core::{HASH_SEED, JobSystem, JobSystemSingleThreaded, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out, Random};
use std::sync::{Arc, Mutex};

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8)
    }
}

fn range(random: &mut Random, min: f32, max: f32) -> f32 {
    min + (max - min) * ((random.bits() >> 8) as f32 / 16_777_216.0)
}

fn range3(random: &mut Random, min: f32, max: f32) -> Vec3 {
    let [x, y, z] = [(); 3].map(|()| range(random, min, max));
    Vec3::new(x, y, z)
}

/// Records all callbacks of an update in their order.
struct Log {
    validate_mode: u32,
    /// The number of callbacks and their words.
    calls: Mutex<(u32, Vec<u32>)>,
}

impl Log {
    fn add(&self, kind: u32, body1: BodyRef, body2: BodyRef, words: Vec<u32>) {
        let mut calls = self.calls.lock().unwrap();
        calls.0 += 1;
        calls.1.extend([kind, body1.get_id().get_index(), body2.get_id().get_index()]);
        calls.1.extend(words);
    }

    fn add_manifold(&self, kind: u32, body1: BodyRef, body2: BodyRef, m: &ContactManifold, settings: &ContactSettings) {
        let mut o = Vec::new();
        push_r(&mut o, m.base_offset);
        push(&mut o, m.world_space_normal);
        o.extend([m.penetration_depth.to_bits(), m.sub_shape_id1.get_value(), m.sub_shape_id2.get_value()]);
        o.extend([settings.is_sensor.into(), m.relative_contact_points_on1.len() as u32]);
        let points = m.relative_contact_points_on1.iter().chain(m.relative_contact_points_on2.iter());
        points.for_each(|&p| push(&mut o, p));
        self.add(kind, body1, body2, o);
    }
}

fn push(o: &mut Vec<u32>, v: Vec3) {
    o.extend((0..3).map(|i| v[i].to_bits()));
}

fn push_r(o: &mut Vec<u32>, v: RVec3) {
    for i in 0..3 {
        o.extend(v[i].to_le_bytes().chunks(4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])));
    }
}

fn push_transform(o: &mut Vec<u32>, m: Mat44) {
    (0..4).for_each(|c| o.extend((0..4).map(|r| m.get_column4(c)[r].to_bits())));
}

impl ContactListener for Log {
    fn on_contact_validate(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        r: &CollideShapeResult,
    ) -> ValidateResult {
        use ValidateResult::*;
        let (id1, id2) = (r.sub_shape_id1.get_value(), r.sub_shape_id2.get_value());
        let mut o = Vec::new();
        push_r(&mut o, base_offset);
        push(&mut o, r.penetration_axis);
        o.extend([r.penetration_depth.to_bits(), id1, id2]);
        self.add(0, body1, body2, o);
        let v = id1.wrapping_add(id2);
        match (self.validate_mode, v % 8) {
            (0, _) => AcceptAllContactsForThisBodyPair,
            (1, _) => [RejectContact, AcceptContact, AcceptContact][v as usize % 3],
            (_, 7) => RejectAllContactsForThisBodyPair,
            (_, 6) => AcceptAllContactsForThisBodyPair,
            (_, 5) => RejectContact,
            _ => AcceptContact,
        }
    }

    fn on_contact_added(&self, _: StepContext, b1: BodyRef, b2: BodyRef, m: &ContactManifold, s: &mut ContactSettings) {
        self.add_manifold(1, b1, b2, m, s);
    }

    fn on_contact_persisted(
        &self,
        _: StepContext,
        b1: BodyRef,
        b2: BodyRef,
        m: &ContactManifold,
        s: &mut ContactSettings,
    ) {
        self.add_manifold(2, b1, b2, m, s);
    }
}

impl SimShapeFilter for Log {
    fn should_collide(
        &self,
        body1: BodyRef,
        shape1: &Shape,
        id1: SubShapeID,
        body2: BodyRef,
        shape2: &Shape,
        id2: SubShapeID,
    ) -> bool {
        let words =
            [shape1.get_sub_type() as u32, id1.get_value(), shape2.get_sub_type() as u32, id2.get_value()].to_vec();
        self.add(3, body1, body2, words);
        !(body1.get_id().get_index() + body2.get_id().get_index()).is_multiple_of(3)
    }
}

/// Gives hits of many parts of two bodies, as a compound shape would: up to 63, in up to 64 directions.
fn hits(seed: u32, collector: &mut CollideShapeCollector) {
    let mut random = Random::new(seed);
    let r = random.bits();
    let num = [1, 3, 64][(r >> 6) as usize % 3];
    let directions = [(); 64].map(|()| {
        let d = (range3(&mut random, -1.0, 1.0) + Vec3::new(0.0, 0.0, 1.1)).normalized();
        d * if random.bits() & 1 != 0 { 1.0 } else { -1.0 }
    });
    for i in 0..r % 64 {
        if collector.should_early_out() {
            break;
        }
        let h = random.bits();
        let normal =
            (directions[if num == 64 { i } else { h % num } as usize] + range3(&mut random, -0.03, 0.03)).normalized();
        let penetration_axis = normal * range(&mut random, 0.5, 2.0);
        let penetration_depth = 0.01 * (((h >> 6) % 4) as i32 - 1) as f32;
        let on1 = range3(&mut random, -1.0, 1.0);
        let on2 = on1 - normal * penetration_depth;
        let ids = [i, (h >> 10) % 6].map(SubShapeID::from_value);
        let mut result =
            CollideShapeResult::new(on1, on2, penetration_axis, penetration_depth, ids[0], ids[1], BodyID::INVALID);
        if !(h >> 13).is_multiple_of(4) {
            let x = normal.get_normalized_perpendicular();
            let y = normal.cross(x);
            let size = range(&mut random, 0.2, 1.5);
            let corners = [1.0, 1.0, -1.0, -1.0];
            for c in 0..4 {
                result.shape1_face.push(on1 + corners[c] * x + corners[(c + 3) % 4] * y);
                result.shape2_face.push(on2 + size * (corners[3 - c] * x + corners[(6 - c) % 4] * y));
            }
        }
        collector.add_hit(&result);
    }
}

/// 3 updates of bodies that overlap. With `replace` the collisions of the shapes are replaced by those of `hits`.
fn update(i: &mut In, o: &mut Out, replace: bool) {
    let seed = i.u32();
    let mut random = Random::new(seed);
    let r = random.bits();

    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 8,
        num_body_mutexes: 0,
        max_body_pairs: 64,
        max_contact_constraints: 1024,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let log = Arc::new(Log { validate_mode: (r >> 7) % 3, calls: Mutex::default() });
    system.set_contact_listener(Some(log.clone()));
    if !(r >> 6).is_multiple_of(2) {
        system.set_sim_shape_filter(Some(log.clone()));
    }
    system.set_physics_settings(PhysicsSettings {
        internal_edge_removal_vertex_tolerance_sq: 1.0e-6, // Not the default
        use_manifold_reduction: !r.is_multiple_of(4),
        use_body_pair_contact_cache: !(r >> 2).is_multiple_of(4),
        check_active_edges: !(r >> 4).is_multiple_of(4),
        num_position_steps: if (r >> 14).is_multiple_of(2) { 2 } else { 0 },
        max_in_flight_body_pairs: if (r >> 9).is_multiple_of(2) { 16384 } else { 1 },
        ..Default::default()
    });
    let calls = log.clone();
    system.set_sim_collide_body_vs_body(Arc::new(move |body1, body2, m1, m2, settings, collector, filter| {
        let mut o = Vec::new();
        push_transform(&mut o, m1);
        push_transform(&mut o, m2);
        o.push(settings.base.active_edge_mode as u32);
        o.push(settings.base.collect_faces_mode as u32);
        o.push(settings.max_separation_distance.to_bits());
        push(&mut o, settings.base.active_edge_movement_direction);
        o.push(settings.internal_edge_removal_vertex_tolerance_sq.to_bits());
        calls.add(4, body1, body2, o);
        if replace {
            let ids = 100 * body1.get_id().get_index() + body2.get_id().get_index();
            hits(seed.wrapping_add(ids), collector);
        } else {
            PhysicsSystem::default_sim_collide_body_vs_body(body1, body2, m1, m2, settings, collector, filter);
        }
    }));

    let mut table = GroupFilterTable::new(5);
    table.disable_collision(0, 1);
    table.disable_collision(2, 3);
    let table: Arc<dyn GroupFilter> = Arc::new(table);
    let shapes: [Shape; 3] = [
        BoxShape::new(Vec3::new(0.5, 1.0, 0.7), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
        SphereShape::new(0.8, None).unwrap().into(),
        BoxShape::new(Vec3::new(1.0, 0.25, 0.5), 0.0, None).unwrap().into(),
    ];
    let bodies = system.get_body_interface();
    let mut ids = Vec::new();
    for b in 0..2 + (r >> 11) % 3 {
        use EMotionType::*;
        let s = random.bits();
        let motion = if b == 0 { Dynamic } else { [Static, Kinematic, Dynamic, Dynamic][s as usize % 4] };
        let activate = motion != Static && !(s >> 10).is_multiple_of(4);
        let position = range3(&mut random, -0.8, 0.8);
        let rotation = range3(&mut random, -1.0, 1.0);
        let velocity = range3(&mut random, -0.3, 0.3);
        let mut body = BodyCreationSettings::new(
            shapes[(s >> 2) as usize % 3].clone(),
            RVec3::from(position),
            Quat::new(rotation[0], rotation[1], rotation[2], 1.0).normalized(),
            motion,
            ObjectLayer(if motion == Static { 0 } else { 1 }),
        );
        body.is_sensor = (s >> 4).is_multiple_of(4);
        body.use_manifold_reduction = !(s >> 6).is_multiple_of(4);
        body.enhanced_internal_edge_removal = !(s >> 8).is_multiple_of(2);
        body.collide_kinematic_vs_non_dynamic = !(s >> 9).is_multiple_of(2);
        if !(r >> 10).is_multiple_of(2) {
            body.collision_group = CollisionGroup { group_filter: Some(table.clone()), group_id: 0, sub_group_id: b };
        }
        if activate {
            body.linear_velocity = velocity;
        }
        let activation = if activate { EActivation::Activate } else { EActivation::DontActivate };
        ids.push(bodies.create_and_add_body(&body, activation).unwrap());
    }

    let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
    for step in 0..3 {
        if step == 2 && !(r >> 13).is_multiple_of(2) {
            bodies.invalidate_contact_cache(ids[1]);
        }
        o.u32(system.update(1.0 / 1000.0, 1, &jobs).0);
        let (num_calls, words) = std::mem::take(&mut *log.calls.lock().unwrap());
        o.u32(num_calls);
        let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        o.u64(hash_bytes(&bytes, HASH_SEED));
        for &id in &ids {
            o.bool(bodies.is_active(id));
            o.bool(system.were_bodies_in_contact(ids[0], id));
            put(o, bodies.get_linear_velocity(id));
            put(o, bodies.get_angular_velocity(id));
        }
    }
}

#[test]
fn process_pair() {
    let g = Golden::load("physics.process_pair");
    g.check("shapes", |i, o| update(i, o, false));
    g.check("hits", |i, o| update(i, o, true));
}
