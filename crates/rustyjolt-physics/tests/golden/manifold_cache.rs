// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `oracle/src/PhysicsManifoldCache.cpp` explains the script.

use rustyjolt_core::{HASH_SEED, Hash, hash_bytes};
use rustyjolt_math::Float3;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::cell::RefCell;

struct Script(u32);

impl Script {
    fn next(&mut self, max: u32) -> u32 {
        self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.0 >> 8) % max
    }

    fn f(&mut self) -> f32 {
        self.next(1 << 24) as f32 / 65536.0 - 128.0
    }

    fn f3(&mut self) -> Float3 {
        Float3 { x: self.f(), y: self.f(), z: self.f() }
    }
}

struct Filter(u32);

impl StateRecorderFilter for Filter {
    fn should_save_contact(&self, body1: BodyID, body2: BodyID) -> bool {
        (body1.get_index() + body2.get_index()) % 2 == self.0
    }

    fn should_restore_contact(&self, body1: BodyID, body2: BodyID) -> bool {
        self.should_save_contact(body1, body2)
    }
}

fn hash(o: &mut Out, words: &[u32]) {
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    o.u32(words.len() as u32);
    o.u64(hash_bytes(&bytes, HASH_SEED));
}

fn data(o: &mut Out, recorder: &StateRecorder) {
    let data = recorder.get_data();
    o.u32(data.len() as u32);
    o.u64(hash_bytes(data, HASH_SEED));
    data.iter().take(160).for_each(|&b| o.u32(b.into()));
}

fn save(caches: &ManifoldCaches, filter: &dyn StateRecorderFilter) -> StateRecorder {
    let mut recorder = StateRecorder::default();
    caches.save_state(&mut recorder, filter).unwrap();
    recorder
}

fn step(s: &mut Script, o: &mut Out, caches: &ManifoldCaches, num_bodies: u32) {
    let (write, read) = (caches.write(caches.step()), caches.read(caches.step()));
    let mut log = Vec::new();
    let mut allocators = [write.get_contact_allocator(), write.get_contact_allocator()];
    let mut body_pairs = std::collections::BTreeSet::new();
    let log64 = |log: &mut Vec<u32>, v: u64| log.extend([v as u32, (v >> 32) as u32]);
    for _ in 0..s.next(if num_bodies > 8 { 1500 } else { 100 }) {
        let allocator = &mut allocators[s.next(2) as usize];
        let body_a = BodyID::with_sequence_number(s.next(num_bodies), s.next(2) as u8);
        let body_b = BodyID::new(num_bodies + s.next(8));
        let key = BodyPair { body_a, body_b };
        log64(&mut log, key.get_hash());
        if body_pairs.contains(&key) {
            continue;
        }
        let first_cached_manifold = INVALID_MANIFOLD_HANDLE;
        // The script gives the values only when there is space
        let mut ahead = Script(s.0);
        let pair = CachedBodyPair { delta_position: ahead.f3(), delta_rotation: ahead.f3(), first_cached_manifold };
        let kv = allocator.create_body_pair(&key, key.get_hash(), &pair);
        log.push(kv.is_some().into());
        let Some(pair) = kv else { continue };
        *s = ahead;
        body_pairs.insert(key);
        for m in (1..=s.next(5)).rev() {
            let sub_shape_id1 = SubShapeID::from_value(s.next(2) << 16 | m);
            let sub_shape_id2 = SubShapeID::from_value(s.next(2).wrapping_sub(1));
            let key = SubShapeIDPair { body1_id: body_a, sub_shape_id1, body2_id: body_b, sub_shape_id2 };
            let num_points = 1 + s.next(4);
            let mut ahead = Script(s.0);
            let manifold = CachedManifold {
                next_with_same_body_pair: pair.get().first_cached_manifold,
                contact_normal: ahead.f3(),
                friction_lambda: [ahead.f(), ahead.f()],
                angular_friction_lambda: ahead.f(),
                flags: 0,
                contact_points: (0..num_points)
                    .map(|_| CachedContactPoint {
                        position1: ahead.f3(),
                        position2: ahead.f3(),
                        non_penetration_lambda: ahead.f(),
                    })
                    .collect(),
            };
            let kv = allocator.create_manifold(&key, key.get_hash(), &manifold);
            log64(&mut log, key.get_hash());
            log.push(kv.map_or(INVALID_MANIFOLD_HANDLE, |kv| kv.handle()));
            let Some(kv) = kv else { break };
            *s = ahead;
            assert!(kv.get() == manifold && kv.key() == key);
            let old = read.find_manifold(&key, key.get_hash());
            log.push(old.is_some().into());
            if let Some(old) = old {
                log.extend([old.contact_points().len() as u32, old.get().friction_lambda[1].to_bits()]);
                old.add_flags(CachedManifold::CONTACT_PERSISTED);
            }
            if s.next(8) == 0 {
                kv.clear_contact_points();
            } else {
                pair.set_first_cached_manifold(kv.handle());
            }
        }
    }

    for _ in 0..s.next(8) {
        let (body1_id, body2_id) = (BodyID::new(s.next(num_bodies)), BodyID::new(num_bodies + s.next(8)));
        let sub_shape_id1 = SubShapeID::from_value(1 + s.next(2));
        let key = SubShapeIDPair { body1_id, sub_shape_id1, body2_id, sub_shape_id2: SubShapeID::default() };
        let allocator = &mut allocators[s.next(2) as usize];
        let (kv, created) = allocator.find_or_create_manifold(&key, key.get_hash(), &CachedManifold::ccd_contact());
        log.extend([created.into(), kv.map_or(INVALID_MANIFOLD_HANDLE, |kv| kv.handle())]);
        if let (true, Some(old)) = (created, read.find_manifold(&key, key.get_hash())) {
            old.add_flags(CachedManifold::CONTACT_PERSISTED);
        }
    }

    let (mut num_body_pairs, mut num_manifolds) = (0, 0);
    for a in allocators {
        o.u32s(&[a.num_body_pairs, a.num_manifolds, a.errors.0]);
        num_body_pairs += a.num_body_pairs;
        num_manifolds += a.num_manifolds;
    }
    hash(o, &log);
    drop((write, read));

    let removed = RefCell::new(Vec::new());
    let on_contact_removed = |key: &SubShapeIDPair| {
        removed.borrow_mut().extend([
            key.body1_id.get_index_and_sequence_number(),
            key.sub_shape_id1.get_value(),
            key.body2_id.get_index_and_sequence_number(),
            key.sub_shape_id2.get_value(),
        ]);
    };
    let listen = s.next(4) != 0;
    caches.finalize(num_body_pairs, num_manifolds, if listen { Some(&on_contact_removed) } else { None });
    hash(o, &removed.borrow());
}

fn state(o: &mut Out, caches: &ManifoldCaches, num_bodies: u32) {
    for a in (0..8).map(BodyID::new) {
        let contacts = (0..8).map(|b| {
            let body_b = BodyID::new(num_bodies + b);
            u32::from(caches.were_bodies_in_contact(a, body_b)) << b
                | u32::from(caches.were_bodies_in_contact(body_b, a)) << (8 + b)
        });
        o.u32(contacts.fold(0, |all, bits| all | bits));
    }

    let cache = caches.read(caches.step());
    let mut all = Vec::new();
    for pair in cache.get_all_body_pairs_sorted() {
        let mut handle = pair.get().first_cached_manifold;
        while handle != INVALID_MANIFOLD_HANDLE {
            let manifold = cache.from_handle(handle).get();
            all.extend([handle, manifold.flags.into(), manifold.contact_points.len() as u32]);
            handle = manifold.next_with_same_body_pair;
        }
    }
    hash(o, &all);
    data(o, &save(caches, &()));
}

#[test]
fn manifold_cache() {
    let g = Golden::load("physics.manifold_cache");
    g.check("cache", |i: &mut In, o| {
        let (mut max_body_pairs, mut max_constraints, mut num_bodies) = (i.u32(), i.u32(), 8);
        if i.u32() == 0 {
            (max_body_pairs, max_constraints, num_bodies) = (max_body_pairs * 40, max_constraints * 40, 1000);
        }
        let caches = ManifoldCaches::new(max_body_pairs, max_constraints);
        let other_constraints = if i.u32() == 0 { max_constraints / 2 } else { max_constraints };
        let other = ManifoldCaches::new(max_body_pairs, other_constraints);

        let mut script = Script(i.u32());
        for _ in 0..i.u32() {
            step(&mut script, o, &caches, num_bodies);
            state(o, &caches, num_bodies);
        }

        let (mut all, mut part0, mut part1) =
            (save(&caches, &()), save(&caches, &Filter(0)), save(&caches, &Filter(1)));
        data(o, &part0);
        let success = match i.u32() {
            0 => {
                let success = other.restore_state(&mut all, &()).is_ok();
                if success {
                    all.rewind();
                    all.is_validating = true;
                    o.bool(other.restore_state(&mut all, &()).is_ok());
                }
                success
            }
            1 => {
                part1.is_last_part = false;
                other.restore_state(&mut part1, &()).is_ok() && other.restore_state(&mut part0, &()).is_ok()
            }
            _ => other.restore_state(&mut all, &Filter(1)).is_ok(),
        };
        o.bool(success);
        if success {
            state(o, &other, num_bodies);
            step(&mut script, o, &other, num_bodies);
            state(o, &other, num_bodies);
        }
    });
    g.check("limits", |_, o| {
        o.u32s(&[MAX_CONTACT_CONSTRAINTS_LIMIT, MAX_BODY_PAIRS_LIMIT, MAX_CONTACT_POINTS as u32]);
        o.u32s(&[80, 40, 60 + 3 * 28]);
    });
}
