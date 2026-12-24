// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Damaged states and many threads on [`ManifoldCaches`]. `golden/manifold_cache.rs` compares it with C++.

use rustyjolt_core::Hash;
use rustyjolt_core::sync::{AtomicBool, AtomicU32, Ordering::*, thread};
use rustyjolt_math::Float3;
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::io::{ErrorKind, Write};

fn pair_key(a: u32, b: u32) -> BodyPair {
    BodyPair { body_a: BodyID::new(a), body_b: BodyID::new(b) }
}

fn key(a: u32, b: u32, sub_shape: u32) -> SubShapeIDPair {
    let sub_shape_id1 = SubShapeID::from_value(sub_shape);
    SubShapeIDPair {
        body1_id: BodyID::new(a),
        sub_shape_id1,
        body2_id: BodyID::new(b),
        sub_shape_id2: SubShapeID::default(),
    }
}

fn manifold(num_points: usize) -> CachedManifold {
    let mut manifold = CachedManifold { next_with_same_body_pair: INVALID_MANIFOLD_HANDLE, ..Default::default() };
    manifold.contact_points.resize(num_points);
    manifold
}

/// Adds two bodies with one contact.
fn add(allocator: &mut ContactAllocator, a: u32, b: u32, num_points: usize) {
    let (pair_key, key) = (pair_key(a, b), key(a, b, 0));
    let first_cached_manifold = INVALID_MANIFOLD_HANDLE;
    let pair = CachedBodyPair { first_cached_manifold, ..Default::default() };
    let pair = allocator.create_body_pair(&pair_key, pair_key.get_hash(), &pair).unwrap();
    let kv = allocator.create_manifold(&key, key.get_hash(), &manifold(num_points)).unwrap();
    pair.set_first_cached_manifold(kv.handle());
}

/// Bodies 1 and 2 with 2 points, bodies 1 and 3 with 4 points, and a CCD contact of bodies 4 and 5.
fn example() -> ManifoldCaches {
    let caches = ManifoldCaches::new(10, 10);
    let write = caches.write(0);
    let mut allocator = write.get_contact_allocator();
    add(&mut allocator, 1, 2, 2);
    add(&mut allocator, 1, 3, 4);
    let ccd = key(4, 5, 0);
    assert!(allocator.find_or_create_manifold(&ccd, ccd.get_hash(), &CachedManifold::ccd_contact()).1);
    drop(write);
    caches.finalize(2, 3, None);
    caches
}

fn save(caches: &ManifoldCaches) -> Vec<u8> {
    let mut recorder = StateRecorder::default();
    caches.save_state(&mut recorder, &()).unwrap();
    recorder.get_data().to_vec()
}

fn restore(caches: &ManifoldCaches, data: &[u8], is_validating: bool) -> Result<(), ErrorKind> {
    let mut recorder = StateRecorder::default();
    recorder.write_all(data).unwrap();
    recorder.is_validating = is_validating;
    caches.restore_state(&mut recorder, &()).map_err(|e| e.kind())
}

// Offsets in the saved example
const NUM_MANIFOLDS: usize = 4 + 8 + 24;
const MANIFOLD: usize = NUM_MANIFOLDS + 4;
const NUM_POINTS: usize = MANIFOLD + 16;
const SECOND_PAIR: usize = NUM_POINTS + 2 + 24 + 2 * 28;

#[test]
fn damaged_state_is_an_error() {
    let caches = example();
    let saved = save(&caches);
    assert_eq!(saved.len(), SECOND_PAIR + 8 + 24 + 4 + 16 + 2 + 24 + 4 * 28 + 4 + 16);
    assert_eq!(restore(&caches, &saved, true), Ok(()));

    let check = |change: &dyn Fn(&mut Vec<u8>), expected| {
        let mut data = saved.clone();
        change(&mut data);
        assert_eq!(restore(&caches, &data, false), Err(expected));
        // The old contacts stay, and the cache is ready for the next step or another state
        assert_eq!(save(&caches), saved);
        assert_eq!(restore(&caches, &saved, false), Ok(()));
        assert_eq!(save(&caches), saved);
    };
    for length in 0..saved.len() {
        check(&|data| data.truncate(length), ErrorKind::UnexpectedEof);
    }
    let invalid = ErrorKind::InvalidData;
    for num_points in [0, 5, 255] {
        check(&|data| data[NUM_POINTS] = num_points, invalid);
    }
    check(&|data| data[NUM_POINTS + 1] = 1, invalid);
    // A bit that is no part of a body ID
    check(&|data| data[4 + 3] |= 0x80, invalid);
    // Another body in the manifold
    check(&|data| data[MANIFOLD] ^= 1, invalid);
    check(&|data| data[MANIFOLD + 8] ^= 1, invalid);
    // Bodies 1 and 2 two times
    check(&|data| data[SECOND_PAIR + 4] = 2, invalid);
    // The CCD contact is also a normal contact
    let ccd = saved.len() - 16;
    check(&|data| data[ccd..].copy_from_slice(&saved[MANIFOLD..][..16]), invalid);

    // One bit of a float is only wrong when it validates
    let mut data = saved.clone();
    data[4 + 8] ^= 1;
    assert_eq!(restore(&caches, &data, true), Err(invalid));
    assert_eq!(save(&caches), saved);
    assert_eq!(restore(&caches, &data, false), Ok(()));
    assert_eq!(save(&caches), data);
}

#[test]
fn random_damage_does_not_panic() {
    let caches = example();
    let saved = save(&caches);
    let mut random = Random::new(1);
    for _ in 0..20_000 {
        let mut data = saved.clone();
        for _ in 0..1 + random.bits() % 3 {
            data[random.bits() as usize % saved.len()] = random.bits() as u8;
        }
        if restore(&caches, &data, random.bits().is_multiple_of(2)).is_ok() {
            save(&caches);
            caches.finalize(0, 0, Some(&|_| ()));
        }
    }
    assert_eq!(restore(&caches, &saved, false), Ok(()));
    assert_eq!(save(&caches), saved);
}

#[test]
fn restore_without_space_is_an_error() {
    let large = ManifoldCaches::new(100, 100);
    let write = large.write(0);
    let mut allocator = write.get_contact_allocator();
    (1..=50).for_each(|b| add(&mut allocator, 0, b, 4));
    drop(write);
    large.finalize(50, 50, None);
    let small = ManifoldCaches::new(10, 10);
    assert_eq!(restore(&small, &save(&large), false), Err(ErrorKind::StorageFull));
    assert_eq!(restore(&small, &save(&example()), false), Ok(()));
}

#[test]
fn an_error_removes_the_earlier_parts() {
    let (caches, saved) = (ManifoldCaches::new(10, 10), save(&example()));
    let mut part = StateRecorder::default();
    part.write_all(&saved).unwrap();
    part.is_last_part = false;
    caches.restore_state(&mut part, &()).unwrap();
    assert!(!caches.were_bodies_in_contact(BodyID::new(1), BodyID::new(2)));
    // The second part has the same contacts
    assert_eq!(restore(&caches, &saved, false), Err(ErrorKind::InvalidData));
    assert_eq!(restore(&caches, &saved, false), Ok(()));
    assert!(caches.were_bodies_in_contact(BodyID::new(1), BodyID::new(2)));
}

#[test]
fn clear_removes_the_contacts_of_both_steps() {
    let caches = example();
    let write = caches.write(caches.step());
    add(&mut write.get_contact_allocator(), 6, 7, 1);
    drop(write);
    caches.clear();
    caches.finalize(0, 0, Some(&|_| panic!("a contact is left")));
    assert_eq!(save(&caches), [0; 8]);
}

#[test]
fn impulses_do_not_change_the_rest() {
    let caches = ManifoldCaches::new(10, 10);
    let (write, key) = (caches.write(0), key(1, 2, 3));
    let mut expected = manifold(2);
    let kv = write.get_contact_allocator().create_manifold(&key, key.get_hash(), &expected).unwrap();
    write.from_handle(kv.handle()).store_applied_impulses([1.0, 2.0], [3.0, 4.0], 5.0);
    expected.contact_points[0].non_penetration_lambda = 1.0;
    expected.contact_points[1].non_penetration_lambda = 2.0;
    (expected.friction_lambda, expected.angular_friction_lambda) = ([3.0, 4.0], 5.0);
    assert_eq!(kv.get(), expected);
}

/// Stops the other thread also when an assertion fails.
struct Done<'a>(&'a AtomicBool);

impl Drop for Done<'_> {
    fn drop(&mut self) {
        self.0.store(true, Relaxed);
    }
}

/// The steps of a simulation: 8 jobs find contacts and CCD hits, while another thread looks at the result of the last
/// step.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn threads_see_complete_contacts() {
    const THREADS: u32 = 8;
    const PAIRS: u32 = 400;
    const CCD: u32 = 48;
    let caches = ManifoldCaches::new(PAIRS, PAIRS + CCD);
    let num_points = |step: u32, b: u32| 1 + (step.wrapping_add(b) % 4) as usize;
    // Bodies 0 and `b` touch in every step, but not when `b` is a multiple of 5
    let touches = |b: u32| !b.is_multiple_of(5);
    let done = AtomicBool::new(false);
    thread::scope(|s| {
        s.spawn(|| {
            let mut random = Random::new(0);
            while caches.step() == 0 && !done.load(Relaxed) {
                thread::yield_now();
            }
            while !done.load(Relaxed) {
                let b = 1 + random.bits() % PAIRS;
                assert_eq!(caches.were_bodies_in_contact(BodyID::new(b), BodyID::new(0)), touches(b));
                if random.bits().is_multiple_of(64) {
                    assert_eq!(save(&caches)[..4], PAIRS.to_le_bytes());
                }
            }
        });
        let _done = Done(&done);
        for step in 0..5000 {
            assert_eq!(caches.step(), step);
            thread::scope(|s| {
                for t in 0..THREADS {
                    let caches = &caches;
                    s.spawn(move || {
                        let (write, read) = (caches.write(step), caches.read(step));
                        let mut allocator = write.get_contact_allocator();
                        for b in (1 + t..=PAIRS).step_by(THREADS as usize) {
                            if touches(b) {
                                add(&mut allocator, 0, b, num_points(step, b));
                            } else {
                                let first_cached_manifold = INVALID_MANIFOLD_HANDLE;
                                let pair = CachedBodyPair { first_cached_manifold, ..Default::default() };
                                let key = pair_key(0, b);
                                allocator.create_body_pair(&key, key.get_hash(), &pair).unwrap();
                            }
                        }
                        for b in 1..=PAIRS {
                            let key = key(0, b, 0);
                            let old = read.find_manifold(&key, key.get_hash());
                            assert_eq!(old.is_some(), step > 0 && touches(b));
                            if let Some(old) = old {
                                // Half of the contacts stay. Each thread adds another flag to the same word
                                old.add_flags(4 << t | u16::from(b % 2 == 0));
                                assert_eq!(old.contact_points().len(), num_points(step - 1, b));
                            }
                        }
                        // The second time it finds the contact
                        for (b, is_new) in (t..CCD).step_by(THREADS as usize).flat_map(|b| [(b, true), (b, false)]) {
                            let key = key(1000, 1001 + b, step);
                            let contact = CachedManifold::ccd_contact();
                            let (kv, created) = allocator.find_or_create_manifold(&key, key.get_hash(), &contact);
                            assert_eq!((kv.unwrap().key(), kv.unwrap().get()), (key, contact));
                            assert_eq!(created, is_new);
                        }
                        assert_eq!(allocator.errors, EPhysicsUpdateError::NONE);
                    });
                }
            });

            let removed = AtomicU32::new(0);
            let read = caches.read(step);
            let all_flags = |b| {
                let key = key(0, b, 0);
                read.find_manifold(&key, key.get_hash()).is_none_or(|kv| kv.flags() >> 2 == 0xff)
            };
            assert!((1..=PAIRS).all(all_flags), "a flag is lost");
            drop(read);
            let on_contact_removed = |key: &SubShapeIDPair| {
                assert!(key.body1_id == BodyID::new(1000) || !key.body2_id.get_index().is_multiple_of(2));
                removed.fetch_add(1, Relaxed);
            };
            let num_manifolds = PAIRS - PAIRS / 5 + CCD;
            caches.finalize(PAIRS, num_manifolds, Some(&on_contact_removed));
            assert_eq!(removed.load(Relaxed), if step == 0 { 0 } else { (PAIRS - PAIRS / 5) / 2 + CCD });
        }
    });
}

/// Steps that are so short that one ends while another thread goes from the number of the step to the lock.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn last_step_is_never_a_cleared_cache() {
    let (caches, done) = (ManifoldCaches::new(4, 4), AtomicBool::new(false));
    let step = || {
        add(&mut caches.write(caches.step()).get_contact_allocator(), 1, 2, 1);
        caches.finalize(1, 1, None);
    };
    step();
    thread::scope(|s| {
        for _ in 0..3 {
            s.spawn(|| {
                while !done.load(Relaxed) {
                    assert!(caches.were_bodies_in_contact(BodyID::new(1), BodyID::new(2)), "a contact is lost");
                }
            });
        }
        let _done = Done(&done);
        (0..200_000).for_each(|_| step());
    });
}

/// `clear` while another thread looks at the last step.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn clear_never_shows_an_incomplete_cache() {
    let (caches, done) = (ManifoldCaches::new(4, 4), AtomicBool::new(false));
    thread::scope(|s| {
        s.spawn(|| {
            while !done.load(Relaxed) {
                assert!(!caches.were_bodies_in_contact(BodyID::new(1), BodyID::new(2)));
                assert_eq!(save(&caches), [0; 8]);
            }
        });
        let _done = Done(&done);
        (0..200_000).for_each(|_| caches.clear());
    });
}

#[test]
fn copy_changes_only_the_link() {
    let caches = ManifoldCaches::new(10, 10);
    let key = |num_points: usize| key(1, 2, num_points as u32);
    let example = |num_points: usize, next_with_same_body_pair| {
        let mut manifold = CachedManifold {
            next_with_same_body_pair,
            contact_normal: Float3::new(1.0, 2.0, 3.0),
            friction_lambda: [4.0, 5.0],
            angular_friction_lambda: 6.0,
            ..manifold(num_points)
        };
        for (i, point) in (0_u8..).zip(manifold.contact_points.iter_mut()) {
            let v = f32::from(i) * 10.0;
            point.position1 = Float3::new(v, v + 1.0, v + 2.0);
            point.position2 = Float3::new(v + 3.0, v + 4.0, v + 5.0);
            point.non_penetration_lambda = v + 6.0;
        }
        manifold
    };
    let write = caches.write(0);
    let mut allocator = write.get_contact_allocator();
    for n in 0..=4 {
        allocator.create_manifold(&key(n), key(n).get_hash(), &example(n, 7)).unwrap();
    }
    drop(write);
    caches.finalize(0, 5, None);

    let (write, read) = (caches.write(1), caches.read(1));
    let mut allocator = write.get_contact_allocator();
    for n in 0..=4 {
        let old = read.find_manifold(&key(n), key(n).get_hash()).unwrap();
        let new = allocator.copy_manifold(old, key(n).get_hash(), 8).unwrap();
        assert_eq!((new.key(), new.get()), (key(n), example(n, 8)));
        assert_eq!(old.get(), example(n, 7));
    }
    assert_eq!(allocator.num_manifolds, 5);
}
