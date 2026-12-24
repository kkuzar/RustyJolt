// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Locks, wrong use of locks, panics of listeners and damaged states.
#![cfg(not(loom))]

use rustyjolt_math::*;
use rustyjolt_physics::physics_lock::{EPhysicsLockTypes, PhysicsLockContext};
use rustyjolt_physics::*;
use std::io::{ErrorKind, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex, Weak};
use std::thread;

struct OneLayer;

impl BroadPhaseLayerInterface for OneLayer {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

const DYNAMIC: EMotionType = EMotionType::Dynamic;
const RIGID: EBodyType = EBodyType::RigidBody;

fn body(motion_type: EMotionType) -> Body {
    let shape = SphereShape::new(1.0, None).unwrap();
    let settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion_type, ObjectLayer(0));
    Body::new(&settings, &OneLayer).unwrap()
}

fn manager(max_bodies: u32, num_locks: u32) -> BodyManager {
    BodyManager::new(max_bodies, num_locks, Arc::new(OneLayer))
}

/// Bodies in the world that sleep.
fn add(bodies: &BodyManager, n: usize) -> Vec<BodyID> {
    let add = |_| {
        let id = bodies.add_body(body(DYNAMIC)).ok().unwrap();
        bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, true);
        id
    };
    (0..n).map(add).collect()
}

fn activate(bodies: &BodyManager, ids: &[BodyID]) {
    bodies.activate_bodies(bodies.body_lock_interface().write_multi(ids).steps());
}

fn deactivate(bodies: &BodyManager, ids: &[BodyID]) {
    bodies.deactivate_bodies(bodies.body_lock_interface().write_multi(ids).steps());
}

fn remove_from_world(bodies: &BodyManager, id: BodyID) {
    deactivate(bodies, &[id]);
    bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, false);
}

/// The message of the panic.
fn message<R>(f: impl FnOnce() -> R) -> String {
    let error = catch_unwind(AssertUnwindSafe(f)).err().expect("no panic");
    error.downcast_ref::<String>().cloned().unwrap_or_else(|| (*error.downcast_ref::<&str>().unwrap()).into())
}

#[test]
fn old_ids_have_no_body() {
    let bodies = manager(2, 1);
    let old = add(&bodies, 1)[0];
    let locks = bodies.body_lock_interface();
    assert_eq!(locks.read(old).unwrap().body().get_id(), old);
    remove_from_world(&bodies, old);
    assert!(bodies.remove_bodies(&[old, old])[1].is_none());
    let new = add(&bodies, 1)[0];
    assert_eq!((new.get_index(), new.get_sequence_number()), (old.get_index(), old.get_sequence_number() + 1));

    // An index that was never in use, one that is too high, and the highest one
    let wrong = [old, BodyID::new(1), BodyID::new(100), BodyID::new(BodyID::MAX_BODY_INDEX), BodyID::INVALID];
    for id in wrong {
        assert!(locks.read(id).is_none() && locks.write(id).is_none());
        assert!(bodies.lock_all_bodies().body_mut(id).is_none());
        assert!(bodies.lock_all_bodies().bodies().try_get(id).is_none());
        assert!(bodies.remove_bodies(&[id])[0].is_none());
    }
    let (read, mut ids) = (locks.read_multi(&wrong), wrong.to_vec());
    assert!((0..wrong.len()).all(|i| read.body(i).is_none()));
    drop(read);
    ids.push(new);
    let mut write = locks.write_multi(&ids);
    assert!(
        (0..wrong.len()).all(|i| write.body(i).is_none() && write.two(i, 5).is_none() && write.two(5, i).is_none())
    );
    assert_eq!(write.body(5).unwrap().as_ref().get_id(), new);
    drop(write);
    bodies.destroy_bodies(&wrong);
    activate(&bodies, &wrong);
    deactivate(&bodies, &wrong);
    assert_eq!((bodies.get_num_bodies(), bodies.active_bodies().len(RIGID)), (1, 0));
}

#[test]
fn full_and_wrong_custom_ids() {
    let bodies = manager(2, 0);
    let id = |index, sequence_number| BodyID::with_sequence_number(index, sequence_number);
    assert!(bodies.add_body_with_custom_id(body(DYNAMIC), BodyID::INVALID).is_err());
    assert!(bodies.add_body_with_custom_id(body(DYNAMIC), id(2, 0)).is_err());
    assert!(bodies.add_body_with_custom_id(body(DYNAMIC), id(1, 255)).is_ok());
    assert!(bodies.add_body_with_custom_id(body(DYNAMIC), id(1, 3)).is_err());
    assert_eq!(bodies.add_body(body(DYNAMIC)).ok(), Some(id(0, 1)));
    // The body comes back and can be used later
    let back = bodies.add_body(body(DYNAMIC)).err().unwrap();
    bodies.destroy_bodies(&[id(1, 255)]);
    assert_eq!(bodies.add_body(back).ok(), Some(id(1, 0)));
    assert!(manager(0, 1).add_body(body(DYNAMIC)).is_err());
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn number_of_locks() {
    let threads = thread::available_parallelism().unwrap().get();
    assert_eq!(manager(1, 0).shards().len(), (2 * threads).next_power_of_two().min(64));
    assert_eq!(manager(1, u32::MAX).shards().len(), 64);
}

#[test]
fn two_bodies() {
    // 5 bodies in 1, 2 and 8 shards
    for num_locks in [1, 2, 8] {
        let bodies = manager(5, num_locks);
        let ids = add(&bodies, 5);
        let mut lock = bodies.body_lock_interface().write_multi(&ids);
        for i in 0..5 {
            for j in 0..5 {
                let two = lock.two(i, j).map(|two| two.map(|body| body.as_ref().get_id()));
                assert_eq!(two, (i != j).then(|| [ids[i], ids[j]]));
            }
        }
    }
}

type Calls<'a> = Vec<(&'static str, Box<dyn Fn() + 'a>)>;

/// All functions that lock.
fn locking_calls(bodies: &BodyManager) -> Calls<'_> {
    let id = BodyID::new(0);
    let locks = bodies.body_lock_interface();
    let active = bodies.active_bodies();
    vec![
        ("BodyManager::get_num_bodies", Box::new(|| _ = bodies.get_num_bodies())),
        ("BodyManager::get_body_ids", Box::new(|| _ = bodies.get_body_ids())),
        ("BodyManager::add_body", Box::new(|| _ = bodies.add_body(body(DYNAMIC)))),
        (
            "BodyManager::add_body_with_custom_id",
            Box::new(move || _ = bodies.add_body_with_custom_id(body(DYNAMIC), id)),
        ),
        ("BodyManager::remove_bodies", Box::new(move || _ = bodies.remove_bodies(&[id]))),
        ("BodyManager::destroy_bodies", Box::new(move || bodies.destroy_bodies(&[id]))),
        ("BodyManager::activate_bodies", Box::new(|| bodies.activate_bodies([]))),
        ("BodyManager::deactivate_bodies", Box::new(|| bodies.deactivate_bodies([]))),
        ("BodyManager::lock_all_bodies", Box::new(|| _ = bodies.lock_all_bodies())),
        ("BodyLockInterface::read", Box::new(move || _ = locks.read(id))),
        ("BodyLockInterface::write", Box::new(move || _ = locks.write(id))),
        ("BodyLockInterface::read_multi", Box::new(move || _ = locks.read_multi(&[id]))),
        ("BodyLockInterface::write_multi", Box::new(move || _ = locks.write_multi(&[id]))),
        (
            "ActiveBodies::set_motion_quality",
            Box::new(move || active.set_motion_quality(bodies.arrays(), id, EMotionQuality::LinearCast)),
        ),
    ]
}

/// Those that a job may call, but not a `BodyActivationListener`.
fn activating_calls(bodies: &BodyManager) -> Calls<'_> {
    let (active, arrays, id) = (bodies.active_bodies(), &**bodies.arrays(), BodyID::new(0));
    // The callbacks cannot lock, so without a body
    let cold = ColdShards::new(vec![Shard::new()]);
    vec![
        ("ActiveBodies::activate", Box::new(move || active.activate(Bodies::new(arrays, &cold), &[id]))),
        ("ActiveBodies::deactivate", Box::new(move || active.deactivate(arrays, &[id]))),
        ("ActiveBodies::get_active_bodies", Box::new(move || _ = active.get_active_bodies(RIGID))),
        ("ActiveBodies::set_listener", Box::new(move || active.set_listener(None))),
        ("ActiveBodies::get_listener", Box::new(move || _ = active.get_listener())),
    ]
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn locking_calls_in_a_step_panic() {
    let (bodies, other) = (manager(10, 1), manager(10, 1));
    let scope = bodies.lock_context().enter_step();
    for (name, call) in locking_calls(&bodies) {
        let message = message(call);
        assert!(
            message.starts_with(&format!("`{name}` locks")) && message.contains("PhysicsSystem::update"),
            "{message}"
        );
    }
    // A step may activate, use another system, and be in a step of that too
    activating_calls(&bodies).into_iter().for_each(|(_, call)| call());
    add(&other, 1);
    drop(other.lock_context().enter_step());
    locking_calls(&other).into_iter().for_each(|(_, call)| call());
    // The mark belongs to this thread
    thread::scope(|threads| _ = threads.spawn(|| add(&bodies, 1)));
    drop(scope);
    locking_calls(&bodies).into_iter().for_each(|(_, call)| call());
}

/// Calls everything from the listener.
struct Caller {
    bodies: Weak<BodyManager>,
    messages: Mutex<Vec<(String, String)>>,
}

impl BodyActivationListener for Caller {
    fn on_body_activated(&self, id: BodyID, user_data: u64) {
        let bodies = self.bodies.upgrade().unwrap();
        // These do not lock
        let active = bodies.active_bodies();
        assert_eq!(active.get(RIGID, active.len(RIGID) - 1), id);
        assert_eq!(bodies.arrays().get_user_data(id.get_index()), user_data);
        for (name, call) in locking_calls(&bodies).into_iter().chain(activating_calls(&bodies)) {
            self.messages.lock().unwrap().push((name.into(), message(call)));
        }
    }

    fn on_body_deactivated(&self, _: BodyID, _: u64) {
        panic!("listener");
    }
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn locking_calls_in_an_activation_listener_panic() {
    let bodies = Arc::new(manager(10, 1));
    let ids = add(&bodies, 3);
    let caller = Arc::new(Caller { bodies: Arc::downgrade(&bodies), messages: Mutex::default() });
    bodies.active_bodies().set_listener(Some(caller.clone()));
    activate(&bodies, &ids);
    let messages = caller.messages.lock().unwrap();
    assert_eq!(messages.len(), 3 * 19);
    for (name, message) in &*messages {
        assert!(message.starts_with(&format!("`{name}` locks")) && message.contains("BodyActivationListener"));
    }

    // A panic of the listener, also while the thread has bodies locked
    let lock = bodies.body_lock_interface().write_multi(&ids);
    assert_eq!(message(|| bodies.deactivate_bodies(lock.steps())), "listener");
    drop(lock);
    assert_eq!(bodies.active_bodies().get_active_bodies(RIGID), [ids[2], ids[1]]);
    let poison = || {
        let _lock = bodies.lock_all_bodies();
        panic!("with all locks");
    };
    assert_eq!(message(poison), "with all locks");
    bodies.active_bodies().set_listener(None);
    deactivate(&bodies, &ids);
    assert!(bodies.active_bodies().is_empty(RIGID));
    assert!(ids.iter().all(|&id| bodies.body_lock_interface().read(id).is_some()));
    add(&bodies, 7);
    assert_eq!(bodies.get_num_bodies(), 10);
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn wrong_order_of_locks() {
    use EPhysicsLockTypes::*;
    const ORDER: [EPhysicsLockTypes; 6] =
        [BroadPhaseQuery, PerBody, BodiesList, BroadPhaseUpdate, ConstraintsList, ActiveBodiesList];
    let (context, other) = (PhysicsLockContext::unique(), PhysicsLockContext::unique());
    for (i, first) in ORDER.into_iter().enumerate() {
        for (j, second) in ORDER.into_iter().enumerate() {
            let scope = context.lock(first);
            drop(other.lock(second));
            if j > i {
                drop(context.lock(second));
            } else {
                let expected = format!("this thread takes the lock `{second:?}` while it has `{first:?}`");
                assert!(message(|| context.lock(second)).starts_with(&expected));
            }
            drop(scope);
            drop(context.lock(second));
        }
    }

    // A second body needs a multi lock
    let bodies = manager(10, 8);
    let ids = add(&bodies, 2);
    let lock = bodies.body_lock_interface().read(ids[0]);
    assert!(message(|| bodies.body_lock_interface().read(ids[1])).contains("`PerBody` while it has `PerBody`"));
    assert!(message(|| bodies.add_body(body(DYNAMIC))).contains("`PerBody`"));
    assert!(message(|| bodies.add_body_with_custom_id(body(DYNAMIC), BodyID::new(5))).contains("`PerBody`"));
    assert!(message(|| bodies.destroy_bodies(&ids[1..])).contains("`PerBody`"));
    assert_eq!(bodies.get_num_bodies(), 2);
    drop(lock);
    assert!(bodies.body_lock_interface().read(ids[1]).is_some());
}

/// Each place of the list has the body that knows this place.
fn check_active(bodies: &BodyManager) {
    let ids = bodies.active_bodies().get_active_bodies(RIGID);
    for (place, id) in ids.iter().enumerate() {
        assert_eq!(bodies.arrays().get_index_in_active_bodies(id.get_index()), place as u32);
    }
    let is_active =
        |id: &BodyID| bodies.arrays().get_index_in_active_bodies(id.get_index()) != BodyArrays::INACTIVE_INDEX;
    assert_eq!(bodies.get_body_ids().iter().filter(|id| is_active(id)).count(), ids.len());
}

/// Counts the calls for each body, which must alternate.
struct Counter(Vec<Mutex<bool>>);

impl BodyActivationListener for Counter {
    fn on_body_activated(&self, id: BodyID, _: u64) {
        assert!(!std::mem::replace(&mut *self.0[id.get_index() as usize].lock().unwrap(), true));
    }

    fn on_body_deactivated(&self, id: BodyID, _: u64) {
        assert!(std::mem::replace(&mut *self.0[id.get_index() as usize].lock().unwrap(), false));
    }
}

/// Jobs of a step activate and deactivate, and others read the list.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn activation_from_several_threads() {
    let bodies = manager(64, 4);
    let ids = add(&bodies, 64);
    let counter = Arc::new(Counter((0..64).map(|_| Mutex::new(false)).collect()));
    bodies.active_bodies().set_listener(Some(counter.clone()));
    let mut lock = bodies.lock_all_bodies();
    let cold = lock.take_cold();
    thread::scope(|threads| {
        for t in 0..4 {
            let (bodies, ids, cold) = (&bodies, &ids, &cold);
            threads.spawn(move || {
                let _scope = bodies.lock_context().enter_step();
                let active = bodies.active_bodies();
                for i in 0..3000 {
                    let ids = [ids[(i * 7 + t) % 64], ids[(i * 13 + 5 * t) % 64]];
                    match (i + t) % 3 {
                        0 => active.deactivate(bodies.arrays(), &ids),
                        _ => active.activate(Bodies::new(bodies.arrays(), cold), &ids),
                    }
                    (0..active.len(RIGID)).for_each(|i| assert!(active.get(RIGID, i).get_index() < 64));
                }
            });
        }
    });
    lock.put_cold(cold);
    drop(lock);
    check_active(&bodies);
    for id in ids {
        let is_active = bodies.body_lock_interface().read(id).unwrap().body().is_active();
        assert_eq!(*counter.0[id.get_index() as usize].lock().unwrap(), is_active);
    }
}

/// Each thread has its own bodies, and all use the same few locks.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn bodies_from_several_threads() {
    let bodies = manager(40, 2);
    thread::scope(|threads| {
        for _ in 0..4 {
            threads.spawn(|| {
                for _ in 0..300 {
                    let ids = add(&bodies, 10);
                    let mut lock = bodies.body_lock_interface().write_multi(&ids);
                    (0..10).for_each(|i| assert_eq!(lock.body(i).unwrap().as_ref().get_id(), ids[i]));
                    bodies.activate_bodies(lock.steps());
                    drop(lock);
                    bodies.get_body_ids();
                    bodies.get_body_stats();
                    ids.iter().for_each(|&id| remove_from_world(&bodies, id));
                    assert!(bodies.remove_bodies(&ids).iter().all(Option::is_some));
                }
            });
        }
        threads.spawn(|| (0..300).for_each(|_| bodies.lock_all_bodies().take_put()));
    });
    assert_eq!(bodies.get_num_bodies(), 0);
    let mut indices: Vec<u32> = add(&bodies, 40).into_iter().map(BodyID::get_index).collect();
    rustyjolt_core::quick_sort(&mut indices, |a, b| a < b);
    assert!(indices.into_iter().eq(0..40));
}

trait TakePut {
    fn take_put(&mut self);
}

impl TakePut for BodiesLock<'_> {
    /// As a step does it.
    fn take_put(&mut self) {
        let cold = self.take_cold();
        self.put_cold(cold);
    }
}

fn save(bodies: &BodyManager) -> StateRecorder {
    let mut stream = StateRecorder::default();
    bodies.save_state(bodies.lock_all_bodies().bodies(), &mut stream, None).unwrap();
    stream
}

fn restore(bodies: &BodyManager, stream: &mut StateRecorder) -> Result<(), ErrorKind> {
    stream.rewind();
    bodies.restore_state(&mut bodies.lock_all_bodies(), stream).map_err(|error| error.kind())
}

fn recorder(bytes: &[u8]) -> StateRecorder {
    let mut stream = StateRecorder::default();
    stream.write_all(bytes).unwrap();
    stream
}

#[test]
fn damaged_states() {
    let bodies = manager(4, 2);
    let ids = add(&bodies, 3);
    let id = bodies.add_body(body(EMotionType::Static)).ok().unwrap();
    bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, true);
    activate(&bodies, &ids[..2]);
    let data = save(&bodies).get_data().to_vec();
    let size = data.len();
    for length in 0..size {
        assert_eq!(restore(&bodies, &mut recorder(&data[..length])), Err(ErrorKind::UnexpectedEof));
    }
    let changed = |at: usize, bytes: &[u8]| {
        let mut data = data.clone();
        data[at..at + bytes.len()].copy_from_slice(bytes);
        restore(&bodies, &mut recorder(&data))
    };
    let invalid = Err(ErrorKind::InvalidData);
    assert_eq!(changed(0, &[0xff; 4]), Err(ErrorKind::UnexpectedEof));
    // The first ID: invalid, too high, old
    assert_eq!(changed(4, &[0xff; 4]), invalid);
    assert_eq!(changed(4, &[100, 0, 0, 0]), invalid);
    assert_eq!(changed(4, &[0, 0, 0, 0]), invalid);
    assert_eq!(changed(8, &[2]), invalid);
    // The static body has only a position and a rotation
    let static_body = size - (3 * size_of::<Real>() + 16) - 1;
    assert_eq!(changed(static_body, &[1]), invalid);

    // Every bit: an error or a new state, but never a panic or a wrong list
    for i in 0..8 * size {
        let mut data = data.clone();
        data[i / 8] ^= 1 << (i % 8);
        _ = restore(&bodies, &mut recorder(&data));
        check_active(&bodies);
    }
    // One body twice, active or not in each part and before
    let one = (static_body - 4 - 4) / 3;
    let mut twice = [2_u32.to_le_bytes().as_slice(), &data[4..4 + one], &data[4..4 + one]].concat();
    for i in 0..8 {
        (twice[8], twice[8 + one]) = (i & 1, i >> 1 & 1);
        assert_eq!(restore(&bodies, &mut recorder(&data)), Ok(()));
        if i & 4 != 0 {
            deactivate(&bodies, &ids);
        }
        assert_eq!(restore(&bodies, &mut recorder(&twice)), Ok(()));
        check_active(&bodies);
    }
    assert_eq!(restore(&bodies, &mut recorder(&data)), Ok(()));
    assert_eq!(save(&bodies).get_data(), data);
}

#[test]
fn validation() {
    let bodies = manager(4, 2);
    let ids = add(&bodies, 3);
    activate(&bodies, &ids[..2]);
    let mut stream = save(&bodies);
    stream.is_validating = true;
    assert_eq!(restore(&bodies, &mut stream), Ok(()));
    bodies.arrays().set_linear_velocity(1, Vec3::new(0.0, 1.0, 0.0));
    assert_eq!(restore(&bodies, &mut stream), Err(ErrorKind::InvalidData));
    bodies.arrays().set_linear_velocity(1, Vec3::zero());
    deactivate(&bodies, &ids[..1]);
    assert_eq!(restore(&bodies, &mut stream), Err(ErrorKind::InvalidData));
    activate(&bodies, &ids[..1]);
    assert_eq!(restore(&bodies, &mut stream), Ok(()));
    // A body more
    add(&bodies, 1);
    assert_eq!(restore(&bodies, &mut stream), Err(ErrorKind::InvalidData));
}

/// Both ways to activate reset the timer and measure the movement from the new position, also when the body is active.
#[test]
fn activation_resets_the_sleep_timer() {
    let bodies = manager(1, 1);
    let ids = add(&bodies, 1);
    let arrays = bodies.arrays();
    for i in 1..5 {
        arrays.set_sleep_timer(0, 0.4);
        arrays.set_center_of_mass_position(0, RVec3::new(i as Real, 0.0, 0.0));
        if i % 2 == 0 {
            activate(&bodies, &ids);
        } else {
            bodies.active_bodies().activate(bodies.lock_all_bodies().bodies(), &ids);
        }
        let spheres = |arrays: &BodyArrays| [0, 1, 2].map(|s| arrays.get_sleep_sphere(0, s).get_center());
        let activated = (arrays.get_sleep_timer(0), spheres(arrays));
        #[cfg(feature = "double-precision")]
        assert_eq!(arrays.get_sleep_offset(0), arrays.get_center_of_mass_position(0));
        bodies.body_lock_interface().write(ids[0]).unwrap().body().as_step().reset_sleep_timer();
        assert_eq!(activated, (0.0, spheres(arrays)));
        assert_eq!(bodies.active_bodies().len(RIGID), 1);
    }
}

/// The active list and the broad phase never have an old ID.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_body_in_the_world_is_not_removed() {
    let bodies = manager(2, 1);
    let ids = add(&bodies, 2);
    let set_in_world = |v| bodies.arrays().set_flag(0, body_flags::IS_IN_BROAD_PHASE, v);
    let refuse = || {
        // A debug build panics as C++
        let removed = catch_unwind(AssertUnwindSafe(|| bodies.remove_bodies(&ids[..1])));
        assert!(if cfg!(debug_assertions) { removed.is_err() } else { removed.unwrap()[0].is_none() });
        assert_eq!(bodies.get_body_ids(), ids);
        assert!(bodies.body_lock_interface().read(ids[0]).is_some());
    };
    refuse();
    activate(&bodies, &ids);
    set_in_world(false);
    refuse();
    assert_eq!(bodies.active_bodies().get_active_bodies(RIGID), ids);
    deactivate(&bodies, &ids);
    bodies.destroy_bodies(&ids[..1]);
    assert_eq!(bodies.get_body_ids(), ids[1..]);
}

#[test]
fn activation_needs_the_broad_phase_and_deactivation_stops_the_body() {
    manager(1, 1).deactivate_bodies([body(EMotionType::Dynamic).as_mut().as_step()]); // It has no ID
    let bodies = manager(1, 1);
    let ids = add(&bodies, 1);
    let arrays = bodies.arrays();
    arrays.set_flag(0, body_flags::IS_IN_BROAD_PHASE, false);
    activate(&bodies, &ids);
    assert!(bodies.active_bodies().is_empty(RIGID));
    arrays.set_flag(0, body_flags::IS_IN_BROAD_PHASE, true);
    activate(&bodies, &ids);
    arrays.set_island_index(0, 3);
    arrays.set_linear_velocity(0, Vec3::one());
    arrays.set_angular_velocity(0, Vec3::one());
    deactivate(&bodies, &ids);
    assert_eq!(arrays.get_island_index(0), BodyArrays::INACTIVE_INDEX);
    assert_eq!([arrays.get_linear_velocity(0), arrays.get_angular_velocity(0)], [Vec3::zero(); 2]);
}
