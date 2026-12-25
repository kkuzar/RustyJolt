// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The interface against the engine without it, and wrong input.

#[path = "../examples/scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use rustyjolt_ffi::*;
use std::sync::Arc;

fn settings(num_threads: u32) -> WorldSettings {
    WorldSettings {
        broad_phase_layers: vec![0, 1],
        colliding_layers: vec![LayerPair { layer1: 0, layer2: 1 }, LayerPair { layer1: 1, layer2: 1 }],
        num_threads,
        max_bodies: 1024,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        persisted_events: false,
    }
}

fn body(shape: &Arc<Shape>, motion_type: MotionType, position: [f64; 3]) -> BodySettings {
    let [x, y, z] = position;
    BodySettings {
        shape: shape.clone(),
        motion_type,
        object_layer: u16::from(motion_type != MotionType::Static),
        position: RVec3 { x, y, z },
        rotation: Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        linear_velocity: Vec3::default(),
        angular_velocity: Vec3::default(),
        friction: 0.2,
        restitution: 0.0,
        gravity_factor: 1.0,
        is_sensor: false,
        allow_sleeping: true,
        user_data: 0,
        collision_group: None,
    }
}

fn vec3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3 { x, y, z }
}

fn sphere() -> Arc<Shape> {
    Arc::new(Shape::sphere(0.5).unwrap())
}

fn world(num_threads: u32, floor_size: f32) -> World {
    let world = World::new(settings(num_threads)).unwrap();
    let floor = Arc::new(Shape::new_box(vec3(floor_size, 1.0, floor_size), 0.05).unwrap());
    let floor = world.create_body(body(&floor, MotionType::Static, [0.0, -1.0, 0.0])).unwrap();
    world.add_body(floor, false).unwrap();
    world
}

fn run(world: World) -> u64 {
    world.optimize_broad_phase().unwrap();
    for _ in 0..600 {
        world.step(1.0 / 60.0, 1).unwrap();
    }
    world.state_hash().unwrap()
}

fn hello_world(num_threads: u32) -> u64 {
    let world = world(num_threads, 100.0);
    let id = world.create_body(body(&sphere(), MotionType::Dynamic, [0.0, 2.0, 0.0])).unwrap();
    world.add_body(id, true).unwrap();
    world.set_velocity(id, vec3(0.0, -5.0, 0.0), Vec3::default()).unwrap();
    run(world)
}

fn pile(num_threads: u32) -> u64 {
    let world = world(num_threads, 50.0);
    let shapes = [
        sphere(),
        Arc::new(Shape::new_box(vec3(0.5, 0.25, 0.375), 0.05).unwrap()),
        Arc::new(Shape::capsule(0.5, 0.25).unwrap()),
    ];
    let mut last = 0;
    for i in 0..250_u32 {
        let (x, y, z) = (i % 5, i / 25, i / 5 % 5);
        let position = [f64::from(x) + 0.125 * f64::from(y % 3), 1.0 + 1.5 * f64::from(y), z.into()];
        last = world.create_body(body(&shapes[i as usize % 3], MotionType::Dynamic, position)).unwrap();
        world.add_body(last, true).unwrap();
    }
    world.add_impulse(last, vec3(1000.0, 0.0, -500.0)).unwrap();
    run(world)
}

#[test]
fn same_hash_as_the_engine() {
    let expected = scene_hashes::hashes(1);
    for num_threads in [1, 4] {
        assert_eq!(scene_hashes::hashes(num_threads), expected);
        let num_threads = num_threads as u32;
        assert_eq!([("helloWorld", hello_world(num_threads)), ("pile", pile(num_threads))], expected[..2]);
    }
}

#[test]
fn wrong_ids_and_order() {
    let world = World::new(settings(1)).unwrap();
    let hash = world.state_hash().unwrap();
    let id = world.create_body(body(&sphere(), MotionType::Dynamic, [0.0; 3])).unwrap();
    assert!(matches!(world.remove_body(id), Err(JoltError::InvalidArgument { .. })));
    world.add_body(id, true).unwrap();
    assert!(matches!(world.add_body(id, true), Err(JoltError::InvalidArgument { .. })));
    assert!(matches!(world.destroy_body(id), Err(JoltError::InvalidArgument { .. })));
    assert!(world.body_state(id).unwrap().is_active);
    world.deactivate_body(id).unwrap();
    assert!(!world.body_state(id).unwrap().is_active);
    world.remove_body(id).unwrap();
    world.destroy_body(id).unwrap();
    assert_eq!(world.state_hash(), Ok(hash));

    // Destroyed, never used, with the bit of the broad phase, invalid, too large
    let new = world.create_body(body(&sphere(), MotionType::Dynamic, [0.0; 3])).unwrap();
    assert_ne!(new, id);
    for id in [
        id,
        0,
        5,
        new + 1,
        new | 1 << 31,
        new | u64::from(u32::MAX),
        new ^ 1 << 32,
        new & u64::from(u32::MAX),
        u64::MAX,
    ] {
        let rotation = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };
        let zero = Vec3::default();
        let results = [
            world.add_body(id, true),
            world.remove_body(id),
            world.destroy_body(id),
            world.body_state(id).map(|_| ()),
            world.set_position_and_rotation(id, RVec3::default(), rotation, true),
            world.set_velocity(id, zero, zero),
            world.add_force(id, zero),
            world.add_impulse(id, zero),
            world.activate_body(id),
            world.deactivate_body(id),
        ];
        assert!(results.iter().all(|r| *r == Err(JoltError::NoSuchBody)), "{id:#x}: {results:?}");
    }
}

#[test]
fn wrong_numbers() {
    let is_invalid = |r: Result<(), JoltError>| assert!(matches!(r, Err(JoltError::InvalidArgument { .. })), "{r:?}");
    let world = world(2, 10.0);
    let id = world.create_body(body(&sphere(), MotionType::Dynamic, [0.0, 3.0, 0.0])).unwrap();
    world.add_body(id, true).unwrap();
    let hash = world.state_hash().unwrap();
    let zero = Vec3::default();
    let one = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };

    for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX] {
        is_invalid(world.step(v, 1));
        is_invalid(world.set_gravity(vec3(0.0, v, 0.0)));
        is_invalid(world.set_velocity(id, vec3(v, 0.0, 0.0), zero));
        is_invalid(world.set_velocity(id, zero, vec3(0.0, 0.0, v)));
        is_invalid(world.add_force(id, vec3(v, 0.0, 0.0)));
        is_invalid(world.add_impulse(id, vec3(v, 0.0, 0.0)));
        is_invalid(world.set_position_and_rotation(id, RVec3 { x: v.into(), y: 0.0, z: 0.0 }, one, true));
        is_invalid(world.set_position_and_rotation(id, RVec3::default(), Quat { w: v, ..one }, true));
        is_invalid(Shape::sphere(v).map(|_| ()));
        is_invalid(Shape::new_box(vec3(1.0, v, 1.0), 0.05).map(|_| ()));
        is_invalid(Shape::new_box(vec3(1.0, 1.0, 1.0), v).map(|_| ()));
        is_invalid(Shape::capsule(v, 1.0).map(|_| ()));
        is_invalid(Shape::capsule(1.0, v).map(|_| ()));
        let good = || body(&sphere(), MotionType::Dynamic, [0.0; 3]);
        for settings in [
            BodySettings { position: RVec3 { x: 0.0, y: v.into(), z: 0.0 }, ..good() },
            BodySettings { rotation: Quat { x: v, ..one }, ..good() },
            BodySettings { linear_velocity: vec3(v, 0.0, 0.0), ..good() },
            BodySettings { angular_velocity: vec3(v, 0.0, 0.0), ..good() },
            BodySettings { friction: v, ..good() },
            BodySettings { restitution: v, ..good() },
            BodySettings { gravity_factor: v, ..good() },
            BodySettings { shape: Arc::new(Shape::sphere(65.0).unwrap()), ..good() },
        ] {
            is_invalid(world.create_body(settings).map(|_| ()));
        }
    }
    is_invalid(world.step(-1.0, 1));
    is_invalid(world.step(1.0e-7, 1));
    is_invalid(world.step(1.0e-5, 64));
    is_invalid(world.step(0.01, 0));
    is_invalid(world.step(0.01, u32::MAX));
    is_invalid(world.set_position_and_rotation(id, RVec3::default(), Quat { w: 0.5, ..one }, true));
    is_invalid(Shape::sphere(0.0).map(|_| ()));
    is_invalid(Shape::sphere(-1.0).map(|_| ()));
    is_invalid(Shape::capsule(0.0, 1.0).map(|_| ()));
    let no_layer = BodySettings { object_layer: 2, ..body(&sphere(), MotionType::Dynamic, [0.0; 3]) };
    is_invalid(world.create_body(no_layer).map(|_| ()));
    assert_eq!(world.state_hash(), Ok(hash), "an error changes nothing");

    // A very light body: a small impulse gives a high speed. Forces add up
    let light = Arc::new(Shape::sphere(1.0e-4).unwrap());
    let light = world.create_body(body(&light, MotionType::Dynamic, [5.0, 5.0, 5.0])).unwrap();
    world.add_body(light, true).unwrap();
    is_invalid(world.add_impulse(light, vec3(1.0, 0.0, 0.0)));
    is_invalid(world.add_force(light, vec3(1.0, 0.0, 0.0)));
    let force = vec3(3.0e-4, 0.0, 0.0);
    world.add_force(light, force).unwrap();
    is_invalid(world.add_force(light, force));
}

/// The limits of all numbers at the same time.
#[test]
fn corners_of_the_limits() {
    let shapes = [
        Shape::sphere(1.0e-4),
        Shape::sphere(62.0),
        Shape::sphere(1.0e5),
        Shape::new_box(vec3(1.0e-4, 1.0e-4, 1.0e-4), 1.0e-4),
        Shape::new_box(vec3(1.0e-4, 1.0e5, 1.0e-4), 0.0),
        Shape::new_box(vec3(1.0e-4, 0.1, 1.0e-4), 0.0),
        Shape::new_box(vec3(4.9, 5.0e3, 4.9), 0.05),
        Shape::new_box(vec3(200.0, 1.0e-4, 1.0e5), 0.0),
        Shape::new_box(vec3(49.0, 49.0, 49.0), 0.05),
        Shape::new_box(vec3(1.0e5, 1.0e5, 1.0e5), 0.05),
        Shape::capsule(1.0e5, 1.0e-4),
        Shape::capsule(0.1, 1.0e-4),
        Shape::capsule(1.0e-4, 62.0),
    ]
    .map(|shape| Arc::new(shape.unwrap()));
    let heights = [1.0e-4, 62.0, 1.0e5, 1.0e-4, 1.0e5, 0.1, 5.0e3, 1.0e-4, 49.0, 1.0e5, 1.0e5, 0.1, 62.0];
    let max = 1.0e5;
    let mut num_dynamic = 0;
    for case in 0..64 {
        let is = |bit: u32| case >> bit & 1 != 0;
        let sign = |bit| if is(bit) { 1.0 } else { -1.0 };
        for (shape, height) in shapes.iter().zip(heights) {
            let world = world(1, 1.0e5);
            world.set_gravity(vec3(max * sign(0), -max, max)).unwrap();
            let far = if is(5) { 1.0e12 } else { 0.0 };
            let factor = if is(1) { 10.0 } else { 0.0 };
            let create = |motion_type, y: f64| {
                let settings = BodySettings {
                    friction: factor,
                    restitution: if is(2) { 10.0 } else { 0.0 },
                    gravity_factor: 10.0 * sign(3),
                    linear_velocity: vec3(max, -max, max),
                    angular_velocity: vec3(max, max * sign(0), max),
                    ..body(shape, motion_type, [far, y, -far])
                };
                let id = world.create_body(settings).ok()?;
                world.add_body(id, true).unwrap();
                Some(id)
            };
            // The lowest touches the floor, and each touches the next
            let ids = [
                create(MotionType::Dynamic, 0.99 * height),
                create(MotionType::Dynamic, 2.9 * height),
                create(MotionType::Kinematic, 4.8 * height),
            ];
            num_dynamic += usize::from(ids[0].is_some());
            for (delta_time, collision_steps) in [(1.0, 1), (1.0e-6, 1), (1.0, 64), (1.0 / 60.0, 1)] {
                for id in ids.into_iter().flatten() {
                    // Powers of 2, from above the limit to the greatest force and impulse that are allowed
                    let pushes =
                        || (80..=175).rev().map(|i| f32::from_bits(i << 23) * sign(4)).map(|f| vec3(f, -f.abs(), f));
                    let too_much = pushes().next().unwrap();
                    let is_refused = world.add_force(id, too_much).is_err() && world.add_impulse(id, too_much).is_err();
                    assert!(is_refused || Some(id) == ids[2], "only the kinematic body has no limit");
                    assert!(pushes().any(|f| world.add_force(id, f).is_ok()));
                    assert!(pushes().any(|f| world.add_impulse(id, f).is_ok()));
                }
                world.step(delta_time, collision_steps).unwrap();
                for id in ids.into_iter().flatten() {
                    let s = world.body_state(id).unwrap();
                    let (p, q, v, w) = (s.position, s.rotation, s.linear_velocity, s.angular_velocity);
                    let numbers = [q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z].map(f64::from);
                    let is_finite = numbers.into_iter().chain([p.x, p.y, p.z]).all(f64::is_finite);
                    assert!(is_finite, "case {case}, height {height}: {s:?}");
                }
            }
        }
    }
    assert_eq!(num_dynamic, 64 * 9, "the others are too heavy or too long");
}

/// An ID of one world is no body in another.
#[test]
fn ids_of_two_worlds() {
    let worlds = [World::new(settings(1)).unwrap(), World::new(settings(1)).unwrap()];
    let ids = [0, 1].map(|i| {
        let id = worlds[i].create_body(body(&sphere(), MotionType::Dynamic, [0.0; 3])).unwrap();
        worlds[i].add_body(id, true).unwrap();
        id
    });
    assert_ne!(ids[0], ids[1]);
    let hash = worlds[1].state_hash().unwrap();
    assert_eq!(worlds[0].state_hash(), Ok(hash), "the hash does not have the number of the world");
    assert_eq!(worlds[1].set_velocity(ids[0], vec3(1.0, 0.0, 0.0), Vec3::default()), Err(JoltError::NoSuchBody));
    assert_eq!(worlds[1].body_state(ids[0]), Err(JoltError::NoSuchBody));
    assert_eq!(worlds[1].remove_body(ids[0]), Err(JoltError::NoSuchBody));
    assert_eq!(worlds[1].state_hash(), Ok(hash));
    worlds[1].body_state(ids[1]).unwrap();
}

/// Changes of a body that is not in the world do not wake it up, and it can be destroyed.
#[test]
fn changes_before_the_body_is_added() {
    let world = World::new(settings(1)).unwrap();
    let hash = world.state_hash().unwrap();
    let id = world.create_body(body(&sphere(), MotionType::Dynamic, [0.0; 3])).unwrap();
    world.set_velocity(id, vec3(1.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0)).unwrap();
    world.add_force(id, vec3(1.0, 0.0, 0.0)).unwrap();
    world.add_impulse(id, vec3(1.0, 0.0, 0.0)).unwrap();
    world.activate_body(id).unwrap();
    let state = world.body_state(id).unwrap();
    assert!(!state.is_active && !state.is_added && state.linear_velocity.x > 1.0);
    world.step(1.0 / 60.0, 1).unwrap();
    assert_eq!(world.body_state(id).unwrap().position, RVec3::default());
    world.destroy_body(id).unwrap();
    world.step(1.0 / 60.0, 1).unwrap();
    assert_eq!(world.state_hash(), Ok(hash));
}

#[test]
fn wrong_settings_of_the_world() {
    let good = || settings(1);
    for settings in [
        WorldSettings { broad_phase_layers: vec![], ..good() },
        WorldSettings { broad_phase_layers: vec![0; 1025], ..good() },
        WorldSettings { broad_phase_layers: vec![0, 254], ..good() },
        WorldSettings { colliding_layers: vec![LayerPair { layer1: 0, layer2: 2 }], ..good() },
        WorldSettings { num_threads: 65, ..good() },
        WorldSettings { max_bodies: 0, ..good() },
        WorldSettings { max_bodies: u32::MAX, ..good() },
        WorldSettings { max_body_pairs: u32::MAX, ..good() },
        WorldSettings { max_contact_constraints: u32::MAX, ..good() },
    ] {
        assert!(matches!(World::new(settings), Err(JoltError::InvalidArgument { .. })));
    }
    // The limits themselves work
    let world = World::new(WorldSettings {
        broad_phase_layers: (0..1024).map(|i| i % 254).collect(),
        colliding_layers: vec![],
        num_threads: 0,
        max_bodies: 1_000_000,
        max_body_pairs: 1_000_000,
        max_contact_constraints: 250_000,
        persisted_events: false,
    })
    .unwrap();
    world.step(1.0 / 60.0, 1).unwrap();
}

#[test]
fn full_limits() {
    let world =
        World::new(WorldSettings { max_bodies: 1, max_body_pairs: 0, max_contact_constraints: 0, ..settings(1) });
    let world = world.unwrap();
    let id = world.create_body(body(&sphere(), MotionType::Dynamic, [0.0; 3])).unwrap();
    assert_eq!(world.create_body(body(&sphere(), MotionType::Dynamic, [0.0; 3])), Err(JoltError::TooManyBodies));
    world.add_body(id, true).unwrap();
    world.step(1.0 / 60.0, 1).unwrap();

    let world = World::new(WorldSettings { max_body_pairs: 0, max_contact_constraints: 0, ..settings(1) }).unwrap();
    for x in 0..200 {
        let id = world.create_body(body(&sphere(), MotionType::Dynamic, [0.5 * f64::from(x), 0.0, 0.0])).unwrap();
        world.add_body(id, true).unwrap();
    }
    assert!(matches!(world.step(1.0 / 60.0, 1), Err(JoltError::StepIncomplete { .. })));
}

/// Steps, reads and changes at the same time: nothing hangs, and a destroyed body is an error.
#[test]
fn many_threads() {
    let world = world(4, 20.0);
    std::thread::scope(|scope| {
        for t in 0..4 {
            let world = &world;
            scope.spawn(move || {
                for i in 0..100 {
                    let position = [f64::from(t), 1.0 + f64::from(i % 7), 0.0];
                    let id = world.create_body(body(&sphere(), MotionType::Dynamic, position)).unwrap();
                    world.add_body(id, true).unwrap();
                    world.step(1.0 / 60.0, 1).unwrap();
                    world.add_impulse(id, vec3(1.0, 0.0, 0.0)).unwrap();
                    world.body_state(id).unwrap();
                    world.remove_body(id).unwrap();
                    world.destroy_body(id).unwrap();
                    assert_eq!(world.body_state(id), Err(JoltError::NoSuchBody));
                }
            });
        }
    });
}

/// Sizes at and over the limits give a body or an error, not a panic.
#[test]
fn extreme_shapes() {
    let sizes = [1.0e-40, 1.0e-20, 0.9e-4, 1.0e-4, 1.0e-3, 1.0, 100.0, 1.0e5, 1.1e5, 1.0e12];
    let world = world(2, 1.0e5);
    let mut num_bodies = 0;
    for a in sizes {
        for b in sizes {
            let shapes = [
                Shape::sphere(a),
                Shape::new_box(vec3(a, b, a), 0.05),
                Shape::new_box(vec3(a, a, b), 0.0),
                Shape::capsule(a, b),
            ];
            for shape in shapes.into_iter().flatten().map(Arc::new) {
                for motion_type in [MotionType::Static, MotionType::Kinematic, MotionType::Dynamic] {
                    let Ok(id) = world.create_body(body(&shape, motion_type, [0.0, 1.0, 0.0])) else { continue };
                    world.add_body(id, true).unwrap();
                    _ = world.add_impulse(id, vec3(1.0, 1.0, 1.0));
                    _ = world.add_force(id, vec3(1.0, 1.0, 1.0));
                    world.step(1.0 / 60.0, 1).unwrap();
                    world.body_state(id).unwrap();
                    world.remove_body(id).unwrap();
                    world.destroy_body(id).unwrap();
                    num_bodies += 1;
                }
            }
        }
    }
    assert!(num_bodies > 100);
}
