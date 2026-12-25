// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! The arrays, the events and the contact listener.

#[path = "../examples/scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use rustyjolt_ffi::*;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Mutex, Weak};

const ONE: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };

fn vec3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3 { x, y, z }
}

fn empty_world(num_threads: u32) -> World {
    World::new(WorldSettings {
        broad_phase_layers: vec![0, 1],
        colliding_layers: vec![LayerPair { layer1: 0, layer2: 1 }, LayerPair { layer1: 1, layer2: 1 }],
        num_threads,
        max_bodies: 1024,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        persisted_events: true,
    })
    .unwrap()
}

fn body(shape: &Arc<Shape>, motion_type: MotionType, x: f64, y: f64, z: f64) -> BodySettings {
    BodySettings {
        shape: shape.clone(),
        motion_type,
        object_layer: u16::from(motion_type != MotionType::Static),
        position: RVec3 { x, y, z },
        rotation: ONE,
        linear_velocity: Vec3::default(),
        angular_velocity: Vec3::default(),
        friction: 0.2,
        restitution: 0.0,
        gravity_factor: 1.0,
        is_sensor: false,
        allow_sleeping: true,
        user_data: 7,
        collision_group: None,
        mass: None,
        linear_damping: 0.05,
        angular_damping: 0.05,
        freedom: Freedom::default(),
        linear_cast: false,
        enhanced_internal_edge_removal: false,
    }
}

fn sphere() -> Arc<Shape> {
    Arc::new(Shape::sphere(0.5).unwrap())
}

/// With a floor, which is the first body.
fn world(num_threads: u32) -> (World, u64) {
    let world = empty_world(num_threads);
    let floor = Arc::new(Shape::new_box(vec3(50.0, 1.0, 50.0), 0.05).unwrap());
    let ids = world.create_and_add_bodies(vec![body(&floor, MotionType::Static, 0.0, -1.0, 0.0)], false).unwrap();
    (world, ids[0])
}

/// The pile of `scene_hashes`.
fn pile(num_threads: u32) -> (World, Vec<u64>) {
    let (world, _) = world(num_threads);
    let shapes = [
        sphere(),
        Arc::new(Shape::new_box(vec3(0.5, 0.25, 0.375), 0.05).unwrap()),
        Arc::new(Shape::capsule(0.5, 0.25).unwrap()),
    ];
    let bodies = (0..250_u32).map(|i| {
        let (x, y, z) = (i % 5, i / 25, i / 5 % 5);
        let (x, y) = (f64::from(x) + 0.125 * f64::from(y % 3), 1.0 + 1.5 * f64::from(y));
        BodySettings { user_data: 0, ..body(&shapes[i as usize % 3], MotionType::Dynamic, x, y, z.into()) }
    });
    let ids = world.create_and_add_bodies(bodies.collect(), true).unwrap();
    world.add_impulse(ids[249], vec3(1000.0, 0.0, -500.0)).unwrap();
    world.optimize_broad_phase().unwrap();
    (world, ids)
}

fn is_invalid(result: Result<(), JoltError>) {
    assert!(matches!(result, Err(JoltError::InvalidArgument { .. })), "{result:?}");
}

/// An array of entries with an ID, a position if there is one, and more numbers.
fn bytes(entries: &[(u64, Option<RVec3>, &[f32])]) -> Vec<u8> {
    let mut bytes = Vec::new();
    for (id, position, numbers) in entries {
        bytes.extend(id.to_le_bytes());
        for v in position.iter().flat_map(|p| [p.x, p.y, p.z]) {
            match position_size() {
                Ok(4) => bytes.extend((v as f32).to_le_bytes()),
                _ => bytes.extend(v.to_le_bytes()),
            }
        }
        bytes.extend(numbers.iter().flat_map(|v| v.to_le_bytes()));
    }
    bytes
}

/// The same bytes as [`World::active_bodies`] gives, from [`World::body_state`].
fn bytes_of_states(world: &World, ids: &[u64]) -> Vec<u8> {
    let entry = |&id| {
        let s = world.body_state(id).unwrap();
        let (q, v, w) = (s.rotation, s.linear_velocity, s.angular_velocity);
        let numbers = [q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z];
        let mut entry = bytes(&[(id, Some(s.position), &numbers)]);
        let flags = u32::from(s.is_active) + 2 * u32::from(s.is_added);
        entry.splice(8..8, flags.to_le_bytes());
        entry
    };
    ids.iter().flat_map(entry).collect()
}

#[test]
fn arrays_of_bodies() {
    let expected = scene_hashes::hash_of_active_bodies(1);
    for num_threads in [1, 4] {
        let (world, ids) = pile(num_threads);
        for _ in 0..100 {
            world.step(1.0 / 60.0, 1).unwrap();
        }
        let active = world.active_bodies().unwrap();
        let size = 52 + 3 * position_size().unwrap() as usize;
        assert!(active.len() > 200 * size);
        let without_number = active.chunks(size).flat_map(|entry| [&entry[..4], &entry[8..]].concat());
        let without_number: Vec<u8> = without_number.collect();
        let hash = without_number
            .iter()
            .fold(0xcbf2_9ce4_8422_2325_u64, |hash, &byte| (hash ^ u64::from(byte)).wrapping_mul(0x100_0000_01b3));
        assert_eq!(hash, expected);

        // Some sleep, one is not in the world
        world.deactivate_body(ids[3]).unwrap();
        world.remove_body(ids[4]).unwrap();
        let some = [ids[9], ids[3], ids[4], ids[9]];
        assert_eq!(world.bodies(&bytes(&some.map(|id| (id, None, &[][..])))), Ok(bytes_of_states(&world, &some)));
        let active: Vec<_> = ids.iter().copied().filter(|&id| world.body_state(id).unwrap().is_active).collect();
        assert_eq!(world.active_bodies(), Ok(bytes_of_states(&world, &active)));
    }
}

/// The arrays do the same as the functions for one body.
#[test]
fn arrays_of_changes() {
    let run = |use_arrays: bool| {
        let (world, ids) = pile(2);
        for step in 0..60 {
            let position = |id: u64| RVec3 { x: 20.0, y: 1.0 + 0.25 * step as f64, z: f64::from(id as u8) };
            let turned = Quat { x: 0.0, y: 0.6, z: 0.0, w: 0.8 };
            let force = |id: u64| vec3(50.0, 9000.0, f32::from(id as u8));
            let speed = |id: u64| (vec3(1.0, 2.0, f32::from(id as u8)), vec3(0.0, 3.0, 0.0));
            if use_arrays {
                let moved = ids[..5].iter().map(|&id| (id, Some(position(id)), &[0.0, 0.6, 0.0, 0.8][..]));
                world.set_transforms(&bytes(&moved.collect::<Vec<_>>()), false).unwrap();
                let entries = ids[5..20].iter().map(|&id| (id, force(id)));
                let entries: Vec<_> = entries.map(|(id, f)| bytes(&[(id, None, &[f.x, f.y, f.z])])).collect();
                world.add_forces(&entries.concat()).unwrap();
                let entries = ids[20..30].iter().map(|&id| (id, speed(id)));
                let entries = entries.map(|(id, (v, w))| bytes(&[(id, None, &[v.x, v.y, v.z, w.x, w.y, w.z])]));
                world.set_velocities(&entries.collect::<Vec<_>>().concat()).unwrap();
            } else {
                for &id in &ids[..5] {
                    world.set_position_and_rotation(id, position(id), turned, false).unwrap();
                }
                for &id in &ids[5..20] {
                    world.add_force(id, force(id)).unwrap();
                }
                for &id in &ids[20..30] {
                    world.set_velocity(id, speed(id).0, speed(id).1).unwrap();
                }
            }
            world.step(1.0 / 60.0, 1).unwrap();
        }
        world.state_hash().unwrap()
    };
    assert_eq!(run(true), run(false));
}

#[test]
fn move_kinematic() {
    let (world, floor) = world(1);
    let settings = body(&sphere(), MotionType::Kinematic, 0.0, 5.0, 0.0);
    let id = world.create_and_add_bodies(vec![settings], false).unwrap()[0];
    let target = |x| bytes(&[(id, Some(RVec3 { x, y: 5.0, z: 0.0 }), &[0.0, 0.0, 0.0, 1.0])]);
    world.move_kinematic(&target(2.0), 0.5).unwrap();
    world.step(0.5, 1).unwrap();
    assert_eq!(world.body_state(id).unwrap().position.x, 2.0);
    // Too far: 500 m/s
    world.move_kinematic(&target(1.0e12), 1.0e-6).unwrap();
    let velocity = world.body_state(id).unwrap().linear_velocity;
    assert!((velocity.x - 500.0).abs() < 0.01, "{velocity:?}");
    for delta_time in [0.0, -1.0, f32::NAN, 2.0, 1.0e-7] {
        is_invalid(world.move_kinematic(&target(0.0), delta_time));
    }
    is_invalid(world.move_kinematic(&bytes(&[(floor, Some(RVec3::default()), &[0.0, 0.0, 0.0, 1.0])]), 0.1));
}

#[test]
fn wrong_arrays() {
    let (world, floor) = world(1);
    let two = [1.0, 3.0].map(|y| body(&sphere(), MotionType::Dynamic, 0.0, y, 0.0));
    let ids = world.create_and_add_bodies(two.to_vec(), true).unwrap();
    let hash = world.state_hash();
    let id = bytes(&[(ids[0], None, &[])]);
    assert_eq!(world.bodies(&[]), Ok(vec![]));

    // Each length but the right one
    let at = Some(RVec3::default());
    let transform = bytes(&[(ids[0], at, &[0.0, 0.0, 0.0, 1.0])]);
    let velocity = bytes(&[(ids[0], None, &[0.0; 6])]);
    let force = bytes(&[(ids[0], None, &[0.0; 3])]);
    for length in 1..80 {
        let part = |bytes: &[u8]| bytes.iter().copied().cycle().take(length).collect::<Vec<u8>>();
        if length % id.len() != 0 {
            is_invalid(world.bodies(&part(&id)).map(|_| ()));
        }
        if length % transform.len() != 0 {
            is_invalid(world.set_transforms(&part(&transform), true));
            is_invalid(world.move_kinematic(&part(&transform), 0.1));
        }
        if length % velocity.len() != 0 {
            is_invalid(world.set_velocities(&part(&velocity)));
        }
        if length % force.len() != 0 {
            is_invalid(world.add_forces(&part(&force)));
        }
    }

    // The last entry is wrong, and the first one does not change either
    fn entry(id: u64, numbers: &[f32]) -> (u64, Option<RVec3>, &[f32]) {
        (id, None, numbers)
    }
    let moved = (ids[0], at, &[0.0, 0.0, 0.0, 1.0][..]);
    is_invalid(world.set_transforms(&bytes(&[moved, (ids[1], at, &[0.0; 4])]), true));
    let far = Some(RVec3 { x: 2.0e12, y: 0.0, z: 0.0 });
    is_invalid(world.set_transforms(&bytes(&[moved, (ids[1], far, &[0.0, 0.0, 0.0, 1.0])]), true));
    is_invalid(world.move_kinematic(&bytes(&[moved, (floor, at, &[0.0, 0.0, 0.0, 1.0])]), 0.1));
    is_invalid(world.set_velocities(&bytes(&[entry(ids[0], &[1.0; 6]), (ids[1], None, &[f32::NAN; 6])])));
    is_invalid(world.add_forces(&bytes(&[entry(ids[0], &[1.0; 3]), (ids[1], None, &[f32::MAX; 3])])));
    // The mass is 524 kg: each force is allowed, but not the sum
    let half = [3.0e7, 0.0, 0.0];
    is_invalid(world.add_forces(&bytes(&[entry(ids[0], &half), entry(ids[0], &half)])));
    for wrong in [0, ids[0] + 9, ids[0] ^ 1 << 32, u64::MAX] {
        let results = [
            world.bodies(&bytes(&[entry(ids[0], &[]), (wrong, None, &[])])).map(|_| ()),
            world.set_transforms(&bytes(&[moved, (wrong, at, &[0.0, 0.0, 0.0, 1.0])]), true),
            world.move_kinematic(&bytes(&[moved, (wrong, at, &[0.0, 0.0, 0.0, 1.0])]), 0.1),
            world.set_velocities(&bytes(&[entry(ids[0], &[1.0; 6]), (wrong, None, &[1.0; 6])])),
            world.add_forces(&bytes(&[entry(ids[0], &[1.0; 3]), (wrong, None, &[1.0; 3])])),
        ];
        assert!(results.iter().all(|r| *r == Err(JoltError::NoSuchBody)), "{results:?}");
    }
    let no_layer = BodySettings { object_layer: 9, ..two[0].clone() };
    is_invalid(world.create_and_add_bodies(vec![two[0].clone(), no_layer], true).map(|_| ()));
    assert_eq!(world.create_and_add_bodies(vec![two[0].clone(); 1022], true), Err(JoltError::TooManyBodies));
    assert_eq!(world.state_hash(), hash);
    assert_eq!(world.create_and_add_bodies(vec![two[0].clone(); 1021], true).unwrap().len(), 1021);
    assert_eq!(world.create_and_add_bodies(vec![], true), Ok(vec![]));
}

/// The events without the number of the world.
fn events(world: &World) -> Vec<Event> {
    let mut events = world.take_events().unwrap();
    let low = |id: &mut u64| *id &= u64::from(u32::MAX);
    for event in &mut events {
        match event {
            Event::ContactAdded { contact } | Event::ContactPersisted { contact } => {
                low(&mut contact.body1);
                low(&mut contact.body2);
            }
            Event::ContactRemoved { body1, body2, .. } => {
                low(body1);
                low(body2);
            }
            Event::BodyActivated { id, .. } | Event::BodyDeactivated { id, .. } => low(id),
        }
    }
    events
}

#[test]
fn events_do_not_depend_on_threads() {
    let run = |num_threads| {
        let (world, _) = pile(num_threads);
        let step = |i: u32| {
            world.step(1.0 / 60.0, 1 + i % 3).unwrap();
            events(&world)
        };
        (0..400).map(step).collect::<Vec<_>>()
    };
    let expected = run(1);
    assert_eq!(run(4), expected);
    let num = |kind: fn(&Event) -> bool| expected.iter().flatten().filter(|event| kind(event)).count();
    assert!(num(|e| matches!(e, Event::BodyActivated { .. })) >= 250, "some wake up again");
    assert!(num(|e| matches!(e, Event::BodyDeactivated { .. })) > 0);
    assert!(num(|e| matches!(e, Event::ContactAdded { .. })) > 250);
    assert!(num(|e| matches!(e, Event::ContactRemoved { .. })) > 100);
    assert!(num(|e| matches!(e, Event::ContactPersisted { .. })) > 10_000);
}

#[test]
fn events_of_one_sphere() {
    let (world, floor) = world(1);
    assert_eq!(world.take_events(), Ok(vec![]));
    let settings = BodySettings { user_data: u64::MAX, ..body(&sphere(), MotionType::Dynamic, 1.0, 0.505, 2.0) };
    let id = world.create_and_add_bodies(vec![settings], true).unwrap()[0];
    world.step(1.0 / 60.0, 1).unwrap();
    let events = world.take_events().unwrap();
    let [Event::ContactAdded { contact }, Event::BodyActivated { id: activated, user_data }] = &events[..] else {
        panic!("{events:?}");
    };
    assert_eq!((*activated, *user_data), (id, u64::MAX));
    assert_eq!((contact.body1, contact.body2), (floor, id));
    assert_eq!((contact.user_data1, contact.user_data2), (7, u64::MAX));
    assert_eq!((contact.points1.len(), contact.points2.len()), (1, 1));
    assert!((contact.normal.y - 1.0).abs() < 1.0e-5 && contact.points1[0].y.abs() < 1.0e-5);
    assert!((contact.points1[0].x - 1.0).abs() < 1.0e-5 && (contact.points1[0].z - 2.0).abs() < 1.0e-5);
    assert_eq!(world.take_events(), Ok(vec![]));

    // Only the last step, but all changes after it
    world.step(1.0 / 60.0, 1).unwrap();
    world.step(1.0 / 60.0, 1).unwrap();
    world.remove_body(id).unwrap();
    let events = world.take_events().unwrap();
    assert!(
        matches!(events[..], [Event::ContactPersisted { .. }, Event::BodyDeactivated { user_data: u64::MAX, .. }]),
        "{events:?}"
    );
    world.step(1.0 / 60.0, 1).unwrap();
    let (sub_shape1, sub_shape2) = (contact.sub_shape1, contact.sub_shape2);
    let removed = Event::ContactRemoved { body1: floor, body2: id, sub_shape1, sub_shape2 };
    assert_eq!(world.take_events(), Ok(vec![removed]));
}

/// The events of one body and of one contact are in the order in which they happened.
#[test]
fn order_of_events() {
    let (world, floor) = world(4);
    // Falls 0.1 m and bounces about 3 times in a second
    let ball = BodySettings { restitution: 1.0, ..body(&sphere(), MotionType::Dynamic, 0.0, 0.6, 0.0) };
    let id = world.create_and_add_bodies(vec![ball], true).unwrap()[0];
    world.take_events().unwrap();
    world.deactivate_body(id).unwrap();
    world.activate_body(id).unwrap();
    let user_data = 7;
    let expected = [Event::BodyDeactivated { id, user_data }, Event::BodyActivated { id, user_data }];
    assert_eq!(world.take_events().unwrap(), expected);

    world.step(1.0, 64).unwrap();
    let mut is_touching = false;
    let mut num_added = 0;
    for event in world.take_events().unwrap() {
        match event {
            Event::ContactAdded { contact } => {
                assert_eq!((contact.body1, contact.body2, is_touching), (floor, id, false));
                is_touching = true;
                num_added += 1;
            }
            Event::ContactPersisted { .. } => assert!(is_touching),
            Event::ContactRemoved { .. } => assert!(std::mem::take(&mut is_touching)),
            _ => panic!("{event:?}"),
        }
    }
    assert!(num_added > 1, "{num_added}");
}

/// A listener with functions, which counts its calls.
struct Listener<V, A> {
    num_calls: AtomicU32,
    validate: V,
    adjust: A,
}

impl<V, A> ContactListener for Listener<V, A>
where
    V: Fn(Contact) -> Result<bool, JoltError> + Send + Sync,
    A: Fn(Contact, ContactSettings) -> Result<ContactSettings, JoltError> + Send + Sync,
{
    fn validate(&self, contact: Contact) -> Result<bool, JoltError> {
        self.num_calls.fetch_add(1, Relaxed);
        (self.validate)(contact)
    }

    fn adjust(&self, contact: Contact, settings: ContactSettings) -> Result<ContactSettings, JoltError> {
        self.num_calls.fetch_add(1, Relaxed);
        (self.adjust)(contact, settings)
    }
}

fn listener<V, A>(validate: V, adjust: A) -> Arc<Listener<V, A>> {
    Arc::new(Listener { num_calls: AtomicU32::new(0), validate, adjust })
}

fn hash_after_steps(world: &World) -> u64 {
    for _ in 0..120 {
        world.step(1.0 / 60.0, 1).unwrap();
    }
    world.state_hash().unwrap()
}

#[test]
fn listener_without_changes() {
    let expected = hash_after_steps(&pile(1).0);
    for num_threads in [1, 4] {
        let same = listener(|_| Ok(true), |_, settings| Ok(settings));
        let (world, _) = pile(num_threads);
        // The floor is layer 0 and the bodies are layer 1
        world.set_contact_listener(Some(same.clone()), vec![]).unwrap();
        world.step(1.0 / 60.0, 1).unwrap();
        assert_eq!(same.num_calls.load(Relaxed), 0);
        let (world, _) = pile(num_threads);
        world.set_contact_listener(Some(same.clone()), vec![1]).unwrap();
        assert_eq!(hash_after_steps(&world), expected);
        assert!(same.num_calls.load(Relaxed) > 1000);
        is_invalid(world.set_contact_listener(Some(same.clone()), vec![0, 2]));

        world.set_contact_listener(None, vec![]).unwrap();
        assert_eq!(Arc::strong_count(&same), 1 + 1, "only the first world has it");
    }
}

#[test]
fn listener_decides() {
    let height = |listener: Arc<dyn ContactListener>| {
        let (world, _) = world(2);
        let id =
            world.create_and_add_bodies(vec![body(&sphere(), MotionType::Dynamic, 0.0, 0.6, 0.0)], true).unwrap()[0];
        world.set_contact_listener(Some(listener), vec![0]).unwrap();
        hash_after_steps(&world);
        world.body_state(id).unwrap().position.y
    };
    assert!(height(listener(|_| Ok(false), |_, settings| Ok(settings))) < -5.0);
    let sensor = listener(|_| Ok(true), |_, settings| Ok(ContactSettings { is_sensor: true, ..settings }));
    assert!(height(sensor) < -5.0);
}

/// The belt is body 1 or body 2, and moves the box with 2 m/s to +x.
#[test]
fn conveyor_belt() {
    for belt_is_first in [true, false] {
        let world = empty_world(2);
        let belt = BodySettings {
            user_data: 1,
            ..body(&Arc::new(Shape::new_box(vec3(50.0, 1.0, 50.0), 0.05).unwrap()), MotionType::Static, 0.0, -1.0, 0.0)
        };
        let cube = Arc::new(Shape::new_box(vec3(0.5, 0.5, 0.5), 0.05).unwrap());
        let cube = BodySettings { user_data: 2, ..body(&cube, MotionType::Dynamic, 0.0, 0.5, 0.0) };
        let mut bodies = vec![belt, cube];
        if !belt_is_first {
            bodies.reverse();
        }
        let ids = world.create_and_add_bodies(bodies, true).unwrap();
        let (belt, cube) = if belt_is_first { (ids[0], ids[1]) } else { (ids[1], ids[0]) };
        let is_same = move |c: &Contact, id1, id2| {
            (c.body1, c.user_data1, c.body2, c.user_data2)
                == (id1, u64::from(id1 != belt) + 1, id2, u64::from(id2 != belt) + 1)
        };
        let listener = listener(
            move |contact: Contact| {
                assert!(is_same(&contact, cube, belt), "the dynamic body is first: {contact:?}");
                assert!(contact.normal.y < -0.9, "{contact:?}");
                Ok(true)
            },
            move |contact: Contact, settings| {
                assert!(is_same(&contact, ids[0], ids[1]), "the lower ID is first: {contact:?}");
                let (sign, scales) = if belt_is_first { (-1.0, [1.0, 0.5]) } else { (1.0, [0.5, 1.0]) };
                assert!(contact.normal.y * sign < -0.9, "{contact:?}");
                // The velocity of body 2 minus that of body 1
                Ok(ContactSettings {
                    friction: 1.0,
                    linear_surface_velocity: vec3(2.0 * sign, 0.0, 0.0),
                    inv_mass_scale1: scales[0],
                    inv_mass_scale2: scales[1],
                    ..settings
                })
            },
        );
        world.set_contact_listener(Some(listener), vec![0]).unwrap();
        hash_after_steps(&world);
        let velocity = world.body_state(cube).unwrap().linear_velocity;
        assert!((velocity.x - 2.0).abs() < 0.05, "{velocity:?}");
    }
}

/// Two equal spheres hit each other, and one of them is 100 times heavier in the contact.
#[test]
fn mass_scales() {
    for heavy in [0, 1] {
        let world = empty_world(1);
        world.set_gravity(Vec3::default()).unwrap();
        let spheres = [-1.0_f32, 1.0].map(|x| BodySettings {
            linear_velocity: vec3(-3.0 * x, 0.0, 0.0),
            user_data: u64::from(x > 0.0),
            ..body(&sphere(), MotionType::Dynamic, x.into(), 0.0, 0.0)
        });
        let ids = world.create_and_add_bodies(spheres.to_vec(), true).unwrap();
        let listener = listener(
            |_| Ok(true),
            move |contact: Contact, settings| {
                let scale = |user_data| if user_data == heavy { 0.1 } else { 10.0 };
                Ok(ContactSettings {
                    inv_mass_scale1: scale(contact.user_data1),
                    inv_mass_scale2: scale(contact.user_data2),
                    ..settings
                })
            },
        );
        world.set_contact_listener(Some(listener), vec![1]).unwrap();
        hash_after_steps(&world);
        // Both have nearly the velocity of the heavy one
        let expected = if heavy == 0 { 3.0 } else { -3.0 };
        for id in ids {
            let velocity = world.body_state(id).unwrap().linear_velocity;
            assert!((velocity.x - expected).abs() < 0.4, "{velocity:?}");
        }
    }
}

/// Real changes that depend only on the contact.
#[test]
fn listener_does_not_depend_on_threads() {
    let run = |num_threads| {
        let (world, _) = pile(num_threads);
        let place = |id: u64| id as u32 & 0x7f_ffff;
        let has_sensor = Arc::new(AtomicBool::new(false));
        let sensor = has_sensor.clone();
        let listener = listener(
            move |c: Contact| Ok((place(c.body1) + place(c.body2)) % 11 != 0),
            move |c: Contact, settings| {
                let is_sensor = place(c.body1) == 9;
                sensor.fetch_or(is_sensor, Relaxed);
                let scale = |id| [0.1, 0.5, 1.0, 10.0][place(id) as usize % 4];
                Ok(ContactSettings {
                    friction: (c.penetration_depth.abs() * 10.0).sqrt() % 1.0,
                    restitution: 0.1 * (place(c.body2) % 5) as f32,
                    inv_mass_scale1: scale(c.body1),
                    inv_mass_scale2: scale(c.body2),
                    is_sensor,
                    linear_surface_velocity: vec3(c.normal.y, 0.0, 0.5),
                    ..settings
                })
            },
        );
        world.set_contact_listener(Some(listener), vec![0, 1]).unwrap();
        let hash = hash_after_steps(&world);
        assert!(has_sensor.load(Relaxed));
        hash
    };
    let hash = run(1);
    assert_eq!(hash, run(4));
    assert_ne!(hash, hash_after_steps(&pile(1).0));
}

/// When a step has the last copy of a listener, its `drop` is in the step.
#[test]
fn listener_that_is_dropped_in_the_step() {
    struct Last(Arc<World>, Arc<Mutex<Option<Result<Vec3, JoltError>>>>);
    impl Drop for Last {
        fn drop(&mut self) {
            *self.1.lock().unwrap() = Some(self.0.gravity());
        }
    }
    impl ContactListener for Last {
        fn validate(&self, _contact: Contact) -> Result<bool, JoltError> {
            // Allowed: this does not wait for the step
            std::thread::scope(|s| s.spawn(|| self.0.set_contact_listener(None, vec![])).join().unwrap())?;
            Ok(true)
        }

        fn adjust(&self, _contact: Contact, settings: ContactSettings) -> Result<ContactSettings, JoltError> {
            Ok(settings)
        }
    }
    let world = Arc::new(world(1).0);
    let fall = body(&sphere(), MotionType::Dynamic, 0.0, 0.45, 0.0);
    world.create_and_add_bodies(vec![fall], true).unwrap();
    let result = Arc::new(Mutex::new(None));
    world.set_contact_listener(Some(Arc::new(Last(world.clone(), result.clone()))), vec![1]).unwrap();
    world.step(1.0 / 60.0, 1).unwrap();
    assert_eq!(*result.lock().unwrap(), Some(Err(JoltError::Busy)));
    assert!(world.gravity().is_ok());
}

#[test]
fn listener_and_sensor() {
    let run = |listener: Option<Arc<dyn ContactListener>>| {
        let (world, _) = world(1);
        let sensor = BodySettings { is_sensor: true, ..body(&sphere(), MotionType::Static, 0.0, 0.5, 0.0) };
        let ball = BodySettings { object_layer: 1, ..body(&sphere(), MotionType::Dynamic, 0.1, 1.5, 0.0) };
        world.create_and_add_bodies(vec![sensor, ball], true).unwrap();
        let has_listener = listener.is_some();
        world.set_contact_listener(listener, vec![1]).unwrap();
        let results: Vec<_> = (0..60).map(|_| world.step(1.0 / 60.0, 1)).collect();
        let is_error = |r: &Result<(), JoltError>| matches!(r, Err(JoltError::Callback { flags: 0, .. }));
        assert_eq!(results.iter().any(is_error), has_listener);
        world.state_hash()
    };
    let solid = listener(|_| Ok(true), |_, settings| Ok(ContactSettings { is_sensor: false, ..settings }));
    assert_eq!(run(Some(solid)), run(None));
}

/// An error of the listener does not hide that the step is not complete.
#[test]
fn error_with_flags() {
    let world = World::new(WorldSettings {
        broad_phase_layers: vec![0, 1],
        colliding_layers: vec![LayerPair { layer1: 0, layer2: 1 }],
        num_threads: 1,
        max_bodies: 1024,
        max_body_pairs: 4096,
        max_contact_constraints: 2,
        persisted_events: false,
    })
    .unwrap();
    let floor = Arc::new(Shape::new_box(vec3(50.0, 1.0, 50.0), 0.05).unwrap());
    let mut bodies = vec![body(&floor, MotionType::Static, 0.0, -1.0, 0.0)];
    bodies.extend((0..20).map(|i| body(&sphere(), MotionType::Dynamic, 2.0 * f64::from(i), 0.45, 0.0)));
    world.create_and_add_bodies(bodies, true).unwrap();
    let step = || world.step(1.0 / 60.0, 1);
    let Err(JoltError::StepIncomplete { flags: expected }) = step() else { panic!("it is complete") };
    world.set_contact_listener(Some(listener(|_| Err(JoltError::NoSuchBody), |_, s| Ok(s))), vec![1]).unwrap();
    let mut results = (0..20).map(|_| step());
    assert!(results.any(|r| matches!(r, Err(JoltError::Callback { flags, .. }) if flags == expected && flags != 0)));
}

/// One of the errors comes out of the step, which ends as without a listener.
#[test]
fn listener_with_errors() {
    let expected = hash_after_steps(&pile(1).0);
    let wrong = |f: fn(ContactSettings) -> ContactSettings| listener(|_| Ok(true), move |_, s| Ok(f(s)));
    let listeners: Vec<Arc<dyn ContactListener>> = vec![
        listener(|_| Err(JoltError::NoSuchBody), |_, _| Err(JoltError::NoSuchBody)),
        wrong(|s| ContactSettings { friction: f32::NAN, ..s }),
        wrong(|s| ContactSettings { friction: -1.0, ..s }),
        wrong(|s| ContactSettings { restitution: 11.0, ..s }),
        wrong(|s| ContactSettings { inv_mass_scale1: 0.0, ..s }),
        wrong(|s| ContactSettings { inv_mass_scale1: 11.0, ..s }),
        wrong(|s| ContactSettings { inv_mass_scale2: 0.01, ..s }),
        wrong(|s| ContactSettings { inv_mass_scale2: f32::INFINITY, ..s }),
        wrong(|s| ContactSettings { linear_surface_velocity: vec3(2.0e5, 0.0, 0.0), ..s }),
        wrong(|s| ContactSettings { angular_surface_velocity: vec3(0.0, 51.0, 0.0), ..s }),
    ];
    for listener in listeners {
        let (world, _) = pile(4);
        world.set_contact_listener(Some(listener), vec![0, 1]).unwrap();
        let results: Vec<_> = (0..120).map(|_| world.step(1.0 / 60.0, 1)).collect();
        assert!(results.iter().any(|r| matches!(r, Err(JoltError::Callback { .. }))));
        assert!(results.iter().all(|r| matches!(r, Ok(()) | Err(JoltError::Callback { .. }))), "{results:?}");
        assert_eq!(world.state_hash(), Ok(expected));
        world.set_contact_listener(None, vec![]).unwrap();
        world.step(1.0 / 60.0, 1).unwrap();
    }
}

/// Each function of a world gives an error in the listener, also of another world and while other threads change bodies.
#[test]
fn listener_uses_a_world() {
    let other = Arc::new(world(1).0);
    let settings = body(&sphere(), MotionType::Dynamic, 0.0, 0.6, 0.0);
    let world = Arc::new_cyclic(|weak: &Weak<World>| {
        let (world, _) = world(4);
        let weak = weak.clone();
        let use_world = move |id: u64| {
            let mine = weak.upgrade().unwrap();
            for world in [&*mine, &other] {
                let id_bytes = id.to_le_bytes();
                let transform = bytes(&[(id, Some(RVec3::default()), &[0.0, 0.0, 0.0, 1.0])]);
                let zero = Vec3::default();
                let results = [
                    world.step(0.01, 1),
                    world.optimize_broad_phase(),
                    world.gravity().map(|_| ()),
                    world.set_gravity(zero),
                    world.state_hash().map(|_| ()),
                    world.create_body(settings.clone()).map(|_| ()),
                    world.create_and_add_bodies(vec![settings.clone()], true).map(|_| ()),
                    world.add_body(id, true),
                    world.remove_body(id),
                    world.destroy_body(id),
                    world.body_state(id).map(|_| ()),
                    world.set_position_and_rotation(id, RVec3::default(), ONE, true),
                    world.set_velocity(id, zero, zero),
                    world.add_force(id, zero),
                    world.add_impulse(id, zero),
                    world.activate_body(id),
                    world.deactivate_body(id),
                    world.take_events().map(|_| ()),
                    world.set_contact_listener(None, vec![]),
                    world.active_bodies().map(|_| ()),
                    world.bodies(&id_bytes).map(|_| ()),
                    world.set_transforms(&transform, true),
                    world.move_kinematic(&transform, 0.1),
                    world.set_velocities(&bytes(&[(id, None, &[0.0; 6])])),
                    world.add_forces(&bytes(&[(id, None, &[0.0; 3])])),
                    empty_world_result(),
                ];
                assert!(results.iter().all(|r| *r == Err(JoltError::Busy)), "{results:?}");
            }
            Err(JoltError::Busy)
        };
        let adjust = use_world.clone();
        let listener = listener(
            move |c: Contact| use_world(c.body1).map(|()| true),
            move |c: Contact, s| adjust(c.body2).map(|()| s),
        );
        world.set_contact_listener(Some(listener), vec![1]).unwrap();
        world
    });
    std::thread::scope(|scope| {
        for t in 0..4 {
            let world = &world;
            scope.spawn(move || {
                for i in 0..50 {
                    let x = 2.0 * f64::from(t);
                    let settings = body(&sphere(), MotionType::Dynamic, x, 0.45, f64::from(i % 5));
                    let ids = world.create_and_add_bodies(vec![settings], true).unwrap();
                    let result = world.step(1.0 / 60.0, 1);
                    assert!(matches!(result, Ok(()) | Err(JoltError::Callback { .. })), "{result:?}");
                    world.remove_body(ids[0]).unwrap();
                    world.destroy_body(ids[0]).unwrap();
                }
            });
        }
    });
    world.set_contact_listener(None, vec![]).unwrap();
}

fn empty_world_result() -> Result<(), JoltError> {
    World::new(WorldSettings {
        broad_phase_layers: vec![0],
        colliding_layers: vec![],
        num_threads: 1,
        max_bodies: 1,
        max_body_pairs: 1,
        max_contact_constraints: 1,
        persisted_events: false,
    })
    .map(|_| ())
}

/// With scales of 0 and 1 this gave an infinite velocity: a small sphere between two large ones, and a listener that changes
/// which body is the heavy one.
#[test]
fn infinite_mass_is_refused() {
    let run = |scales: [f32; 2]| {
        let world = empty_world(1);
        world.set_gravity(Vec3::default()).unwrap();
        let sphere = |radius, y, linear_velocity| BodySettings {
            linear_velocity,
            ..body(&Arc::new(Shape::sphere(radius).unwrap()), MotionType::Dynamic, 0.0, y, 0.0)
        };
        let still = Vec3::default();
        let spheres =
            [sphere(20.0, 0.0, still), sphere(1.0e-4, 20.3, vec3(0.0, -354.0, -354.0)), sphere(20.0, 38.8, still)];
        let ids = world.create_and_add_bodies(spheres.to_vec(), true).unwrap();
        let num_calls = AtomicU32::new(0);
        let listener = listener(
            |_| Ok(true),
            move |_, settings| {
                let is_first = 0b0101_1000 >> (num_calls.fetch_add(1, Relaxed) % 8) & 1 == 1;
                let [a, b] = scales;
                let (inv_mass_scale1, inv_mass_scale2) = if is_first { (a, b) } else { (b, a) };
                Ok(ContactSettings { inv_mass_scale1, inv_mass_scale2, ..settings })
            },
        );
        world.set_contact_listener(Some(listener), vec![1]).unwrap();
        let results: Vec<_> = (0..12).map(|_| world.step(4.0e-6, 4)).collect();
        for id in ids {
            let velocity = world.body_state(id).unwrap().linear_velocity;
            assert!([velocity.x, velocity.y, velocity.z].iter().all(|v| v.is_finite()), "{velocity:?}");
        }
        results
    };
    assert!(run([0.0, 1.0]).iter().all(|r| matches!(r, Err(JoltError::Callback { .. }))));
    assert!(run([0.1, 10.0]).iter().all(Result::is_ok));
}

/// The limits of the settings at the same time, with the greatest speeds.
#[test]
fn corners_of_the_contact_settings() {
    let shapes = [
        Shape::sphere(1.0e-4),
        Shape::sphere(62.0),
        Shape::new_box(vec3(49.0, 49.0, 49.0), 0.05),
        Shape::new_box(vec3(200.0, 1.0e-4, 1.0e5), 0.0),
        Shape::capsule(0.1, 1.0e-4),
    ]
    .map(|shape| Arc::new(shape.unwrap()));
    let heights = [1.0e-4, 62.0, 49.0, 1.0e-4, 0.1];
    let scales = [0.1, 0.5, 1.0, 10.0];
    for case in 0..32_usize {
        let settings = move |old: ContactSettings| ContactSettings {
            friction: 10.0,
            restitution: if case & 1 == 0 { 0.0 } else { 10.0 },
            inv_mass_scale1: scales[case >> 1 & 3],
            inv_mass_scale2: scales[case >> 3 & 3],
            linear_surface_velocity: vec3(1.0e5, -1.0e5, 1.0e5),
            angular_surface_velocity: vec3(-50.0, 50.0, 50.0),
            ..old
        };
        for (shape, height) in shapes.iter().zip(heights) {
            let world = empty_world(1);
            world.set_gravity(vec3(1.0e5, -1.0e5, 1.0e5)).unwrap();
            let listener = listener(|_| Ok(true), move |_, old| Ok(settings(old)));
            world.set_contact_listener(Some(listener), vec![1]).unwrap();
            let create = |motion_type, y| BodySettings {
                gravity_factor: 10.0,
                linear_velocity: vec3(500.0, -500.0, 500.0),
                angular_velocity: vec3(47.0, 47.0, -47.0),
                ..body(shape, motion_type, 0.0, y * height, 0.0)
            };
            let bodies = [
                create(MotionType::Kinematic, 0.0),
                create(MotionType::Dynamic, 1.95),
                create(MotionType::Dynamic, 3.9),
            ];
            let ids = world.create_and_add_bodies(bodies.to_vec(), true).unwrap();
            for (delta_time, collision_steps) in [(1.0, 1), (1.0e-6, 1), (1.0, 64), (1.0 / 60.0, 1)] {
                world.step(delta_time, collision_steps).unwrap();
                for &id in &ids {
                    let s = world.body_state(id).unwrap();
                    let (p, v, w) = (s.position, s.linear_velocity, s.angular_velocity);
                    let numbers = [v.x, v.y, v.z, w.x, w.y, w.z, s.rotation.w].map(f64::from);
                    let is_finite = numbers.into_iter().chain([p.x, p.y, p.z]).all(f64::is_finite);
                    assert!(is_finite, "case {case}, height {height}: {s:?}");
                }
            }
        }
    }
}

/// 200 fast small balls between walls of 2 cm, which also hit each other. The balls with odd numbers have `linear_cast`.
fn fast_balls(num_threads: u32, listener: Option<Arc<dyn ContactListener>>) -> (World, Vec<u64>, Vec<Vec<Event>>) {
    let world = empty_world(num_threads);
    world.set_gravity(Vec3::default()).unwrap();
    let wall = |size: Vec3| Arc::new(Shape::new_box(size, 0.0).unwrap());
    let (x, y, z) = (wall(vec3(0.01, 5.0, 5.0)), wall(vec3(5.0, 0.01, 5.0)), wall(vec3(5.0, 5.0, 0.01)));
    let walls = [-5.0, 5.0].map(|p| {
        let wall = |shape, x, y, z| body(shape, MotionType::Static, x, y, z);
        vec![wall(&x, p, 0.0, 0.0), wall(&y, 0.0, p, 0.0), wall(&z, 0.0, 0.0, p)]
    });
    world.create_and_add_bodies(walls.concat(), false).unwrap();
    let ball = Arc::new(Shape::sphere(0.1).unwrap());
    let balls = (0..200_u16).map(|i| {
        let place = |n: u16| f64::from(n % 6) * 1.5 - 3.75;
        let speed = |n: u16| f32::from(i * n % 17) * 25.0 - 200.0;
        BodySettings {
            linear_velocity: vec3(speed(3), speed(5), speed(7)),
            linear_cast: i % 2 == 1,
            restitution: 1.0,
            allow_sleeping: false,
            ..body(&ball, MotionType::Dynamic, place(i), place(i / 6), place(i / 36))
        }
    });
    let ids = world.create_and_add_bodies(balls.collect(), true).unwrap();
    world.set_contact_listener(listener, vec![1]).unwrap();
    let steps = (0..100).map(|i| {
        world.step(1.0 / 60.0, 1 + i % 2).unwrap();
        events(&world)
    });
    let steps = steps.collect();
    world.set_contact_listener(None, vec![]).unwrap();
    (world, ids, steps)
}

/// The number of balls that left the walls, with an even and with an odd number.
fn num_outside(world: &World, ids: &[u64]) -> [usize; 2] {
    let is_outside = |&&id: &&u64| {
        let p = world.body_state(id).unwrap().position;
        [p.x, p.y, p.z].iter().any(|v| v.abs() > 5.0)
    };
    [0, 1].map(|first| ids.iter().skip(first).step_by(2).filter(is_outside).count())
}

#[test]
fn linear_cast() {
    let (world, ids, steps) = fast_balls(1, None);
    let [without, with] = num_outside(&world, &ids);
    assert!(without > 90 && with == 0, "{without} and {with} balls are outside");
    let hash = world.state_hash();
    for num_threads in [2, 4] {
        let (world, _, other_steps) = fast_balls(num_threads, None);
        assert_eq!(world.state_hash(), hash);
        assert!(steps == other_steps, "the events depend on the threads");
    }
    // For each contact the events are possible
    let mut touching = std::collections::BTreeSet::new();
    let mut num_added = 0;
    for event in steps.iter().flatten() {
        match event {
            Event::ContactAdded { contact: c } => {
                assert!(touching.insert((c.body1, c.body2, c.sub_shape1, c.sub_shape2)), "{c:?}");
                num_added += 1;
            }
            Event::ContactPersisted { contact: c } => {
                assert!(touching.contains(&(c.body1, c.body2, c.sub_shape1, c.sub_shape2)), "{c:?}");
            }
            Event::ContactRemoved { body1, body2, sub_shape1, sub_shape2 } => {
                assert!(touching.remove(&(*body1, *body2, *sub_shape1, *sub_shape2)), "{event:?}");
            }
            Event::BodyActivated { .. } | Event::BodyDeactivated { .. } => {}
        }
    }
    assert!(num_added > 1000, "{num_added}");
}

/// A ball that touches a wall and flies into it: when the listener does not want the contact, the hit asks it again.
#[test]
fn linear_cast_calls_twice() {
    let calls = Arc::new(Mutex::new(vec![]));
    let run = |is_wanted| {
        let world = empty_world(1);
        world.set_gravity(Vec3::default()).unwrap();
        let wall = Arc::new(Shape::new_box(vec3(0.1, 5.0, 5.0), 0.0).unwrap());
        let wall = body(&wall, MotionType::Static, 0.61, 0.0, 0.0);
        let linear_velocity = vec3(100.0, 0.0, 0.0);
        let ball =
            BodySettings { linear_cast: true, linear_velocity, ..body(&sphere(), MotionType::Dynamic, 0.0, 0.0, 0.0) };
        world.create_and_add_bodies(vec![wall, ball], true).unwrap();
        let [validated, adjusted] = [calls.clone(), calls.clone()];
        let validate = move |contact: Contact| {
            validated.lock().unwrap().push(("validate", contact.body1 + contact.body2));
            Ok(is_wanted)
        };
        let adjust = move |contact: Contact, settings| {
            adjusted.lock().unwrap().push(("adjust", contact.body1 + contact.body2));
            Ok(ContactSettings { is_sensor: true, ..settings })
        };
        world.set_contact_listener(Some(listener(validate, adjust)), vec![1]).unwrap();
        world.step(1.0 / 60.0, 1).unwrap();
        let calls = std::mem::take(&mut *calls.lock().unwrap());
        assert!(calls.iter().all(|call| call.1 == calls[0].1));
        calls.iter().map(|call| call.0).collect::<Vec<_>>()
    };
    assert_eq!(run(false), ["validate"; 2]);
    assert_eq!(run(true), ["validate", "adjust", "validate", "adjust"]);
}

/// Ball 1 flies to ball 2, but a wall stops ball 2 before: there is an event, and ball 1 keeps its velocity.
#[test]
fn hit_that_did_not_happen() {
    let run = |has_wall: bool| {
        let world = empty_world(1);
        world.set_gravity(Vec3::default()).unwrap();
        let ball = |x, y, linear_velocity| BodySettings {
            linear_velocity,
            linear_cast: true,
            linear_damping: 0.0,
            ..body(&sphere(), MotionType::Dynamic, x, y, 0.0)
        };
        let wall = Arc::new(Shape::new_box(vec3(0.3, 0.05, 0.5), 0.0).unwrap());
        let mut bodies = vec![ball(0.0, 0.0, vec3(100.0, 0.0, 0.0)), ball(1.0, -0.9, vec3(0.0, 100.0, 0.0))];
        if has_wall {
            bodies.push(body(&wall, MotionType::Static, 1.0, -0.3, 0.0));
        }
        let ids = world.create_and_add_bodies(bodies, true).unwrap();
        world.step(1.0 / 60.0, 1).unwrap();
        let is_hit = |event: &Event| matches!(event, Event::ContactAdded { contact } if [contact.body1, contact.body2] == ids[..2]);
        assert!(world.take_events().unwrap().iter().any(is_hit));
        world.body_state(ids[0]).unwrap().linear_velocity
    };
    assert_eq!(run(true), vec3(100.0, 0.0, 0.0));
    assert!(run(false).y > 1.0);
}

#[test]
fn listener_and_linear_cast() {
    let same = || listener(|_| Ok(true), |_, settings| Ok(settings));
    let (world, _, _) = fast_balls(4, None);
    let hash = world.state_hash();
    let (world, _, _) = fast_balls(4, Some(same()));
    assert_eq!(world.state_hash(), hash);

    let outside = |listener: Arc<dyn ContactListener>| {
        let (world, ids, _) = fast_balls(2, Some(listener));
        num_outside(&world, &ids)[1]
    };
    assert!(outside(listener(|_| Ok(false), |_, settings| Ok(settings))) > 90);
    assert!(outside(listener(|_| Ok(true), |_, settings| Ok(ContactSettings { is_sensor: true, ..settings }))) > 90);

    // Answers that depend only on the contact give equal runs
    let run = |num_threads| {
        let change = |contact: Contact, settings| {
            let inv_mass_scale1 = if contact.sub_shape1 ^ contact.body1 as u32 & 1 == 0 { 0.5 } else { 2.0 };
            Ok(ContactSettings { friction: 1.0, inv_mass_scale1, ..settings })
        };
        let (world, _, steps) = fast_balls(num_threads, Some(listener(|_| Ok(true), change)));
        (world.state_hash(), steps)
    };
    let expected = run(1);
    assert!(run(4) == expected && expected.0 != hash);
}
