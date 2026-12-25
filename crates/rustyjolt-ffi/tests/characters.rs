// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Characters.

#[path = "../examples/character_hashes.rs"]
#[allow(dead_code)]
mod character_hashes;

use rustyjolt::core::hash_bytes;
use rustyjolt::math::std_max;
use rustyjolt_ffi::*;
use std::sync::{Arc, Mutex};

const ONE: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };
const DELTA_TIME: f32 = 1.0 / 60.0;

fn vec3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3 { x, y, z }
}

fn rvec3(x: f64, y: f64, z: f64) -> RVec3 {
    RVec3 { x, y, z }
}

fn box_shape(x: f32, y: f32, z: f32) -> Arc<Shape> {
    Arc::new(Shape::new_box(vec3(x, y, z), 0.05).unwrap())
}

fn body(shape: Arc<Shape>, motion_type: MotionType, position: RVec3) -> BodySettings {
    BodySettings {
        shape,
        motion_type,
        object_layer: u16::from(motion_type != MotionType::Static),
        position,
        rotation: ONE,
        linear_velocity: Vec3::default(),
        angular_velocity: Vec3::default(),
        friction: 0.2,
        restitution: 0.0,
        gravity_factor: 1.0,
        is_sensor: false,
        allow_sleeping: true,
        user_data: 0,
        collision_group: None,
        mass: None,
        linear_damping: 0.05,
        angular_damping: 0.05,
        freedom: Freedom::default(),
        linear_cast: false,
        enhanced_internal_edge_removal: false,
    }
}

fn add(world: &World, settings: BodySettings) -> u64 {
    world.create_and_add_bodies(vec![settings], true).unwrap()[0]
}

/// A world with a floor.
fn world(num_threads: u32) -> Arc<World> {
    let world = World::new(WorldSettings {
        broad_phase_layers: vec![0, 1],
        colliding_layers: vec![LayerPair { layer1: 0, layer2: 1 }, LayerPair { layer1: 1, layer2: 1 }],
        num_threads,
        max_bodies: 1024,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        persisted_events: false,
    })
    .unwrap();
    add(&world, body(box_shape(50.0, 1.0, 50.0), MotionType::Static, rvec3(0.0, -1.0, 0.0)));
    Arc::new(world)
}

/// A capsule with its bottom at 0.
fn capsule(half_height: f32) -> Arc<Shape> {
    let capsule = Arc::new(Shape::capsule(half_height, 0.3).unwrap());
    Arc::new(Shape::moved(capsule, vec3(0.0, half_height + 0.3, 0.0), None).unwrap())
}

fn base(x: f64, y: f64, z: f64) -> CharacterBaseSettings {
    CharacterBaseSettings {
        shape: capsule(0.5),
        object_layer: 1,
        position: rvec3(x, y, z),
        rotation: ONE,
        up: None,
        max_slope_angle: 0.87266463,
        support_height: None,
        enhanced_internal_edge_removal: false,
        user_data: 0,
    }
}

fn virtual_settings(base: CharacterBaseSettings) -> CharacterVirtualSettings {
    CharacterVirtualSettings {
        base,
        mass: 70.0,
        max_strength: 100.0,
        padding: 0.02,
        predictive_contact_distance: 0.1,
        penetration_recovery_speed: 1.0,
        collides_with_characters: true,
        inner_body_layer: None,
    }
}

fn walker(world: &Arc<World>, x: f64, y: f64, z: f64) -> CharacterVirtual {
    CharacterVirtual::new(world.clone(), virtual_settings(base(x, y, z))).unwrap()
}

fn body_character(world: &Arc<World>, base: CharacterBaseSettings) -> Result<Character, JoltError> {
    Character::new(world.clone(), CharacterSettings { base, mass: 80.0, friction: 0.2, gravity_factor: 1.0 })
}

/// One update with the velocity that the player wants, and with gravity.
fn walk(walker: &CharacterVirtual, x: f32, z: f32, settings: Option<ExtendedUpdateSettings>) {
    let state = walker.state().unwrap();
    let y = if state.ground.state == GroundState::OnGround { 0.0 } else { state.linear_velocity.y };
    walker.set_linear_velocity(vec3(x, y - 0.1635, z)).unwrap();
    walker.extended_update(DELTA_TIME, settings).unwrap();
}

#[track_caller]
fn is_invalid<T>(result: Result<T, JoltError>) {
    assert!(matches!(result, Err(JoltError::InvalidArgument { .. })), "{:?}", result.err());
}

fn add_stairs(world: &World) {
    for i in 0..12_u8 {
        let height = 0.125 * f32::from(if i < 6 { i + 1 } else { 12 - i });
        let position = rvec3(2.25 + 0.5 * f64::from(i), height.into(), 0.0);
        add(world, body(box_shape(0.25, height, 2.0), MotionType::Static, position));
    }
}

/// The scene of `character_hashes`.
fn scene(num_threads: u32) -> [(&'static str, u64); 2] {
    let world = world(num_threads);
    add_stairs(&world);
    let corners = [[-10.0, -5.0], [-10.0, 10.0], [18.0, -5.0], [18.0, 10.0]];
    let vertices: Vec<_> = corners.iter().flat_map(|&[x, z]| [x, 0.015625_f32, z]).flat_map(f32::to_le_bytes).collect();
    let indices: Vec<_> = [0, 1, 2, 2, 1, 3].into_iter().flat_map(u32::to_le_bytes).collect();
    let mesh = Arc::new(Shape::mesh(&vertices, &indices).unwrap());
    add(&world, body(mesh, MotionType::Static, RVec3::default()));
    let cube = box_shape(0.5, 0.5, 0.5);
    let heavy = BodySettings {
        mass: Some(20.0),
        linear_damping: 0.5,
        angular_damping: 1.0,
        ..body(cube, MotionType::Dynamic, rvec3(10.0, 0.5, 0.25))
    };
    let freedom = Freedom { turn_x: false, turn_z: false, ..Freedom::default() };
    add(&world, BodySettings { position: rvec3(3.0, 0.5, 4.25), freedom, ..heavy.clone() });
    add(&world, heavy);
    let small = Arc::new(Shape::sphere(0.125).unwrap());
    add(&world, body(small, MotionType::Dynamic, rvec3(1.0, 0.15625, 0.125)));
    let plate = body(box_shape(0.125, 0.0625, 0.5), MotionType::Dynamic, rvec3(9.0, 0.09375, 0.125));
    add(&world, plate);
    let ball = body(Arc::new(Shape::sphere(0.1).unwrap()), MotionType::Dynamic, rvec3(0.0, 1.0, 20.0));
    let linear_velocity = vec3(10.0, 0.0, -100.0);
    let (linear_cast, enhanced_internal_edge_removal) = (true, true);
    add(
        &world,
        BodySettings { linear_velocity, restitution: 0.5, linear_cast, enhanced_internal_edge_removal, ..ball },
    );

    let first = CharacterVirtualSettings {
        max_strength: 500.0,
        inner_body_layer: Some(1),
        ..virtual_settings(CharacterBaseSettings { support_height: Some(0.1), ..base(0.0, 0.0, 0.0) })
    };
    let first = CharacterVirtual::new(world.clone(), first).unwrap();
    let without_edges = |base| CharacterBaseSettings { enhanced_internal_edge_removal: true, ..base };
    let second = CharacterVirtualSettings {
        mass: 90.0,
        padding: 0.03,
        predictive_contact_distance: 0.15,
        penetration_recovery_speed: 0.75,
        ..virtual_settings(without_edges(base(9.0, 0.15625, 0.125)))
    };
    let second = CharacterVirtual::new(world.clone(), second).unwrap();
    let pusher =
        CharacterSettings { base: without_edges(base(0.0, 0.0, 4.0)), mass: 60.0, friction: 0.5, gravity_factor: 1.25 };
    let pusher = Character::new(world.clone(), pusher).unwrap();
    let id = pusher.body_id().unwrap();
    world.optimize_broad_phase().unwrap();

    let settings =
        ExtendedUpdateSettings { max_angle_to_step: 1.25, step_down_extra: 0.125, ..ExtendedUpdateSettings::default() };
    let mut bytes = Vec::new();
    let mut is_on_ground = false;
    let (mut highest, mut met) = (0.0, false);
    for step in 0..400 {
        for (walker, speed) in [(&first, 3.0), (&second, -2.5)] {
            walk(walker, speed, 0.0, Some(settings));
            if step == 200 {
                assert_eq!(walker.set_shape(capsule(0.2), 0.03), Ok(true));
            }
            bytes.extend(walker.state_hash().unwrap().to_le_bytes());
            highest = std_max(highest, walker.state().unwrap().position.y);
            met |= walker.contacts().unwrap().iter().any(|contact| contact.character.is_some());
        }
        if is_on_ground {
            let y = world.body_state(id).unwrap().linear_velocity.y;
            world.set_velocity(id, vec3(2.0, y, 0.0), Vec3::default()).unwrap();
        }
        world.step(DELTA_TIME, 1).unwrap();
        let ground = pusher.update_ground(0.05).unwrap();
        is_on_ground = ground.state == GroundState::OnGround;
        bytes.extend([ground.normal.x, ground.normal.y, ground.normal.z].into_iter().flat_map(f32::to_le_bytes));
    }
    assert!((1.4..1.6).contains(&highest) && met, "{highest} {met}");
    assert!(world.body_state(id).unwrap().position.x > 5.0);
    [("characters", world.state_hash().unwrap()), ("walk", hash_bytes(&bytes, 0xcbf2_9ce4_8422_2325))]
}

#[test]
fn same_hashes_as_the_engine() {
    let expected = character_hashes::hashes(1);
    assert_eq!([scene(1), scene(4)], [expected; 2]);
}

#[test]
fn stairs_need_the_extended_update() {
    let height = |settings: Option<ExtendedUpdateSettings>| {
        let world = world(1);
        add_stairs(&world);
        let walker = walker(&world, 0.0, 0.0, 0.0);
        let mut highest = 0.0;
        for _ in 0..200 {
            walk(&walker, 3.0, 0.0, settings);
            highest = std_max(highest, walker.state().unwrap().position.y);
        }
        highest
    };
    let default = ExtendedUpdateSettings::default();
    assert!((1.4..1.6).contains(&height(None)));
    assert!(height(Some(ExtendedUpdateSettings { step_up: 0.0, ..default })) < 0.2);
    assert!(height(Some(ExtendedUpdateSettings { step_up: 0.05, ..default })) < 0.2);
}

/// Without `stick_to_floor` the character is in the air on its way down.
#[test]
fn stick_to_floor() {
    let steps_in_air = |stick_to_floor| {
        let world = world(1);
        add_stairs(&world);
        let walker = walker(&world, 5.0, 1.6, 0.0);
        let settings = ExtendedUpdateSettings { stick_to_floor, ..ExtendedUpdateSettings::default() };
        for _ in 0..30 {
            walk(&walker, 0.0, 0.0, Some(settings));
        }
        let is_in_air = |_: &u32| {
            walk(&walker, 3.0, 0.0, Some(settings));
            walker.state().unwrap().ground.state == GroundState::InAir
        };
        (0..60).filter(is_in_air).count()
    };
    assert_eq!(steps_in_air(0.5), 0);
    assert!(steps_in_air(0.0) > 10);
}

#[test]
fn ground_states() {
    let world = world(1);
    // The slopes have 37° and 53°: sine 0.6 and 0.8. The half angles have simple numbers.
    let (cos, sin) = (0.948_683_3, 0.316_227_77);
    let slope = |x, z, w| BodySettings {
        rotation: Quat { z, w, ..ONE },
        user_data: 5,
        ..body(box_shape(4.0, 0.5, 4.0), MotionType::Static, rvec3(x, 0.0, 0.0))
    };
    let flat = add(&world, slope(-20.0, sin, cos));
    let steep = add(&world, slope(20.0, 0.447_213_6, 0.894_427_2));
    let fall = |x, max_slope_angle| {
        let base = CharacterBaseSettings { max_slope_angle, ..base(x, 3.0, 0.0) };
        let walker = CharacterVirtual::new(world.clone(), virtual_settings(base)).unwrap();
        assert_eq!(walker.state().unwrap().ground.state, GroundState::InAir);
        while walker.state().unwrap().ground.state == GroundState::InAir {
            walk(&walker, 0.0, 0.0, None);
        }
        walker.state().unwrap().ground
    };
    let ground = fall(-20.0, 0.87);
    assert_eq!((ground.state, ground.body, ground.user_data), (GroundState::OnGround, Some(flat), 5));
    assert!((ground.normal.y - 0.8).abs() < 1.0e-3 && (ground.normal.x + 0.6).abs() < 1.0e-3, "{ground:?}");
    let ground = fall(20.0, 0.87);
    assert_eq!((ground.state, ground.body), (GroundState::OnSteepGround, Some(steep)));
    assert_eq!(fall(20.0, 1.0).state, GroundState::OnGround);

    // Without a contact that can carry it
    let base = CharacterBaseSettings { support_height: Some(-1.0), ..base(0.0, 0.0, 0.0) };
    let walker = CharacterVirtual::new(world.clone(), virtual_settings(base)).unwrap();
    walk(&walker, 0.0, 0.0, None);
    assert_eq!(walker.state().unwrap().ground.state, GroundState::NotSupported);

    let character = body_character(&world, self::base(-20.0, 3.0, 0.0)).unwrap();
    assert_eq!(character.update_ground(0.05).unwrap().state, GroundState::InAir);
    let ground = (0..200).find_map(|_| {
        world.step(DELTA_TIME, 1).unwrap();
        Some(character.update_ground(0.05).unwrap()).filter(|ground| ground.state != GroundState::InAir)
    });
    let ground = ground.unwrap();
    assert_eq!((ground.state, ground.body, ground.user_data), (GroundState::OnGround, Some(flat), 5));
}

/// Another direction of the gravity.
#[test]
fn up() {
    let world = world(1);
    world.set_gravity(vec3(-9.81, 0.0, 0.0)).unwrap();
    add(&world, body(box_shape(1.0, 50.0, 50.0), MotionType::Static, rvec3(-1.0, 60.0, 0.0)));
    let (sin, cos) = (0.5_f32.sqrt(), 0.5_f32.sqrt());
    let base = CharacterBaseSettings {
        up: Some(vec3(1.0, 0.0, 0.0)),
        rotation: Quat { x: 0.0, y: 0.0, z: -sin, w: cos },
        support_height: Some(0.3),
        ..base(0.5, 30.0, 0.0)
    };
    let walker = CharacterVirtual::new(world.clone(), virtual_settings(base)).unwrap();
    for _ in 0..60 {
        walker.set_linear_velocity(vec3(-2.0, 1.0, 0.0)).unwrap();
        walker.extended_update(DELTA_TIME, None).unwrap();
    }
    let state = walker.state().unwrap();
    assert_eq!(state.ground.state, GroundState::OnGround);
    assert!(state.position.x.abs() < 0.03 && (state.position.y - 31.0).abs() < 0.05, "{state:?}");
}

/// A platform carries the character.
#[test]
fn moving_ground() {
    let world = world(1);
    let platform = add(&world, body(box_shape(2.0, 0.5, 2.0), MotionType::Kinematic, rvec3(0.0, 0.5, 0.0)));
    let walker = walker(&world, 0.0, 1.0, 0.0);
    walk(&walker, 0.0, 0.0, None);
    assert_eq!(walker.state().unwrap().ground.body, Some(platform));
    world.set_velocity(platform, vec3(2.0, 0.0, 0.0), Vec3::default()).unwrap();
    assert_eq!(walker.state().unwrap().ground.velocity.x, 0.0);
    for _ in 0..60 {
        walker.update_ground_velocity().unwrap();
        let velocity = walker.state().unwrap().ground.velocity;
        assert_eq!(velocity.x, 2.0);
        walk(&walker, velocity.x, 0.0, None);
        world.step(DELTA_TIME, 1).unwrap();
    }
    let x = walker.state().unwrap().position.x;
    assert!((x - world.body_state(platform).unwrap().position.x).abs() < 0.05 && x > 1.9, "{x}");
}

/// It pushes a light box, but not a heavy one, and sees a sensor.
#[test]
fn contacts() {
    let world = world(1);
    let cube = box_shape(0.5, 0.5, 0.5);
    let new = |z, mass| {
        let settings = body(cube.clone(), MotionType::Dynamic, rvec3(1.0, 0.5, z));
        add(&world, BodySettings { mass: Some(mass), friction: 0.0, user_data: 9, ..settings })
    };
    let boxes = [new(0.0, 1.0), new(5.0, 1.0e6)];
    let sensor = body(box_shape(0.2, 0.2, 0.2), MotionType::Static, rvec3(0.0, 0.3, 0.0));
    let sensor = add(&world, BodySettings { is_sensor: true, ..sensor });
    let walkers = [walker(&world, 0.0, 0.0, 0.0), walker(&world, 0.0, 0.0, 5.0)];
    let mut touched = [false; 2];
    for step in 0..60 {
        for (i, walker) in walkers.iter().enumerate() {
            walk(walker, 1.0, 0.0, None);
            let contacts = walker.contacts().unwrap();
            if step == 0 {
                let found = contacts.iter().find(|contact| contact.body == Some(sensor));
                assert_eq!(found.map(|contact| contact.is_sensor), (i == 0).then_some(true));
            }
            if let Some(contact) = contacts.iter().find(|contact| contact.body == Some(boxes[i])) {
                assert!(contact.normal.x < -0.99 && contact.user_data == 9 && !contact.is_sensor, "{contact:?}");
                touched[i] = true;
            }
        }
        world.step(DELTA_TIME, 1).unwrap();
    }
    assert_eq!(touched, [true; 2]);
    let x = boxes.map(|id| world.body_state(id).unwrap().position.x);
    assert!(x[0] > 1.3 && x[1] < 1.01, "{x:?}");
}

/// A body that moves pushes a character that stands still, but only in the update of the character.
#[test]
fn bodies_push_a_character() {
    let world = world(1);
    let cube = body(box_shape(0.5, 0.5, 0.5), MotionType::Kinematic, rvec3(-1.0, 0.6, 0.0));
    let cube = BodySettings { linear_velocity: vec3(1.0, 0.0, 0.0), ..cube };
    let id = add(&world, cube);
    let walker = walker(&world, 0.0, 0.0, 0.0);
    let x = || walker.state().unwrap().position.x;
    for _ in 0..60 {
        let before = x();
        world.step(DELTA_TIME, 1).unwrap();
        assert_eq!(x(), before);
        walk(&walker, 0.0, 0.0, None);
    }
    assert!((x() - 0.8).abs() < 0.05, "{}", x());

    // It carries the body: they do not touch each other
    walker.set_ignored_bodies(vec![id]).unwrap();
    for _ in 0..30 {
        walk(&walker, -2.0, 0.0, None);
        assert!(walker.contacts().unwrap().iter().all(|contact| contact.body != Some(id)));
    }
    assert!((x() + 0.2).abs() < 0.05, "{}", x());
    walker.set_ignored_bodies(vec![]).unwrap();
    walk(&walker, 0.0, 0.0, None);
    assert!(walker.contacts().unwrap().iter().any(|contact| contact.body == Some(id)));
    assert_eq!(walker.set_ignored_bodies(vec![id, 5]), Err(JoltError::NoSuchBody));
}

/// A sensor is no ground, also when the character turns, jumps to another place or ducks in it.
#[test]
fn in_a_trigger() {
    let world = world(1);
    let trigger = body(box_shape(5.0, 5.0, 5.0), MotionType::Static, rvec3(0.0, 10.0, 0.0));
    let trigger = add(&world, BodySettings { is_sensor: true, ..trigger });
    // Its lower end is inside, so that the normal of the contact with the top or the side can point up
    for y in [5.5, 10.0, 14.9] {
        let walker = walker(&world, 0.0, y, 0.0);
        let turned = Quat { x: 0.0, y: 0.6, z: 0.0, w: 0.8 };
        let has_sensor = || walker.contacts().unwrap().iter().any(|contact| contact.body == Some(trigger));
        let is_in_air = || walker.state().unwrap().ground.state == GroundState::InAir;
        let moves: [&dyn Fn(); 4] = [
            &|| walker.set_rotation(turned).unwrap(),
            &|| walker.set_position_and_rotation(rvec3(0.1, y, 0.0), turned).unwrap(),
            &|| assert_eq!(walker.set_shape(capsule(0.2), 0.03), Ok(true)),
            &|| assert_eq!(walker.set_shape(capsule(0.5), 0.03), Ok(true)),
        ];
        for (i, change) in moves.iter().enumerate() {
            walker.set_linear_velocity(Vec3::default()).unwrap();
            walker.update(DELTA_TIME).unwrap();
            assert!(is_in_air() && has_sensor(), "{y} {i}");
            change();
            assert!(is_in_air() && has_sensor() == (i == 0), "{y} {i}");
        }
        assert_eq!(walker.state().unwrap().rotation, turned);
    }
}

/// With and without `collides_with_characters`, and in the order of their numbers.
#[test]
fn characters_and_characters() {
    let world = world(1);
    let run = |collides_with_characters| {
        let new = |x| {
            let base = CharacterBaseSettings { user_data: 3, ..base(x, 0.0, 0.0) };
            let settings = CharacterVirtualSettings { collides_with_characters, ..virtual_settings(base) };
            CharacterVirtual::new(world.clone(), settings).unwrap()
        };
        let walkers = [new(0.0), new(2.0)];
        let ids = [0, 1].map(|i| walkers[i].id().unwrap());
        assert_eq!(ids[1], ids[0] + 1);
        let mut others = vec![];
        for _ in 0..90 {
            walk(&walkers[0], 2.0, 0.0, None);
            walk(&walkers[1], 0.0, 0.0, None);
            let contacts = walkers[1].contacts().unwrap();
            others.extend(contacts.iter().filter_map(|c| c.character.map(|id| (id, c.body, c.user_data))));
        }
        assert!(others.iter().all(|other| *other == (ids[0], None, 3)), "{others:?}");
        (!others.is_empty(), [0, 1].map(|i| walkers[i].state().unwrap().position.x))
    };
    // The first one pushes the second
    let (has_contact, x) = run(true);
    assert!(has_contact && x[1] - x[0] > 0.55 && x[1] > 2.1, "{x:?}");
    let (has_contact, x) = run(false);
    assert!(!has_contact && x[0] > 2.5 && x[1] == 2.0, "{x:?}");
    // The two of the first run are gone
    let last = walker(&world, 0.0, 0.0, 0.0);
    for _ in 0..90 {
        walk(&last, 2.0, 0.0, None);
    }
    assert!(last.state().unwrap().position.x > 2.5);
}

#[test]
fn duck() {
    let world = world(1);
    let ceiling = body(box_shape(2.0, 0.5, 2.0), MotionType::Static, rvec3(0.0, 1.7, 0.0));
    add(&world, ceiling);
    let settings = virtual_settings(CharacterBaseSettings { shape: capsule(0.2), ..base(0.0, 0.0, 0.0) });
    let settings = CharacterVirtualSettings { inner_body_layer: Some(1), ..settings };
    let walker = CharacterVirtual::new(world.clone(), settings).unwrap();
    walk(&walker, 0.0, 0.0, None);
    // The top of the inner body
    let top = |x| {
        let filter = QueryFilter { object_layers: vec![1], ignored_bodies: vec![] };
        world.cast_ray(rvec3(x, 10.0, 0.0), vec3(0.0, -10.0, 0.0), Some(filter)).unwrap().unwrap().point.y
    };
    let hash = walker.state_hash();
    assert_eq!(walker.set_shape(capsule(0.5), 0.03), Ok(false));
    assert_eq!(walker.state_hash(), hash);
    assert!((top(0.0) - 1.02).abs() < 0.03, "{}", top(0.0));
    walker.set_position_and_rotation(rvec3(10.0, 0.0, 0.0), ONE).unwrap();
    assert_eq!(walker.state().unwrap().ground.state, GroundState::OnGround, "it finds its contacts");
    assert_eq!(walker.set_shape(capsule(0.5), 0.03), Ok(true));
    assert!((top(10.0) - 1.64).abs() < 0.03, "{}", top(10.0));

    let character = CharacterBaseSettings { shape: capsule(0.2), ..base(0.0, 0.0, 1.0) };
    let character = body_character(&world, character).unwrap();
    assert_eq!(character.set_shape(capsule(0.5), 0.03), Ok(false));
    world.set_position_and_rotation(character.body_id().unwrap(), rvec3(20.0, 0.0, 0.0), ONE, true).unwrap();
    assert_eq!(character.set_shape(capsule(0.5), 0.03), Ok(true));
}

/// Nobody but the character removes its body.
#[test]
fn body_of_a_character() {
    let world = world(1);
    let hash = world.state_hash();
    let settings = virtual_settings(CharacterBaseSettings { user_data: 8, ..base(0.0, 0.0, 0.0) });
    let settings = CharacterVirtualSettings { inner_body_layer: Some(1), ..settings };
    let walker = CharacterVirtual::new(world.clone(), settings).unwrap();
    let character = body_character(&world, CharacterBaseSettings { user_data: 8, ..base(5.0, 0.0, 0.0) }).unwrap();
    let ids = [walker.inner_body_id().unwrap().unwrap(), character.body_id().unwrap()];
    for id in ids {
        is_invalid(world.remove_body(id));
        is_invalid(world.destroy_body(id));
        let state = world.body_state(id).unwrap();
        assert!(state.is_added && state.user_data == 8);
    }
    for _ in 0..30 {
        walk(&walker, 1.0, 0.0, None);
    }
    let [inner, outer] = [world.body_state(ids[0]).unwrap().position, walker.state().unwrap().position];
    assert!((inner.x - outer.x).abs() < 1.0e-6 && inner.x > 0.4);
    drop((walker, character));
    for id in ids {
        assert_eq!(world.body_state(id), Err(JoltError::NoSuchBody));
    }
    assert_eq!(world.state_hash(), hash);

    // No place for the body
    let ids: Vec<_> =
        (0..1023).map(|i| add(&world, body(capsule(0.5), MotionType::Static, rvec3(i.into(), 50.0, 0.0)))).collect();
    let base = base(0.0, 0.0, 0.0);
    assert_eq!(body_character(&world, base.clone()).err(), Some(JoltError::TooManyBodies));
    let settings = || CharacterVirtualSettings { inner_body_layer: Some(1), ..virtual_settings(base.clone()) };
    assert_eq!(CharacterVirtual::new(world.clone(), settings()).err(), Some(JoltError::TooManyBodies));
    world.remove_body(ids[0]).unwrap();
    world.destroy_body(ids[0]).unwrap();
    CharacterVirtual::new(world.clone(), settings()).unwrap();
}

#[test]
fn wrong_input() {
    let world = world(1);
    let hash = world.state_hash();
    let good = || base(0.0, 0.0, 0.0);
    let plane = Arc::new(Shape::plane(vec3(0.0, 1.0, 0.0), 0.0, 10.0).unwrap());
    let changes: [fn(&mut CharacterBaseSettings); 11] = [
        |s| s.object_layer = 2,
        |s| s.position.x = f64::NAN,
        |s| s.rotation.w = 0.5,
        |s| s.up = Some(Vec3::default()),
        |s| s.up = Some(vec3(0.0, 2.0, 0.0)),
        |s| s.up = Some(vec3(0.0, f32::NAN, 0.0)),
        |s| s.max_slope_angle = -0.1,
        |s| s.max_slope_angle = 1.6,
        |s| s.max_slope_angle = f32::NAN,
        |s| s.support_height = Some(f32::NAN),
        |s| s.support_height = Some(1.1e5),
    ];
    for change in changes {
        let mut base = good();
        change(&mut base);
        is_invalid(body_character(&world, base.clone()).map(|_| ()));
        is_invalid(CharacterVirtual::new(world.clone(), virtual_settings(base)).map(|_| ()));
    }
    let with_plane = CharacterBaseSettings { shape: plane.clone(), ..good() };
    is_invalid(body_character(&world, with_plane.clone()).map(|_| ()));
    is_invalid(CharacterVirtual::new(world.clone(), virtual_settings(with_plane)).map(|_| ()));

    let changes: [fn(&mut CharacterVirtualSettings); 14] = [
        |s| s.mass = -1.0,
        |s| s.mass = 1.1e4,
        |s| s.mass = f32::NAN,
        |s| s.max_strength = -1.0,
        |s| s.max_strength = 1.1e5,
        |s| s.padding = 0.0,
        |s| s.padding = 11.0,
        |s| s.padding = f32::NAN,
        |s| s.predictive_contact_distance = 0.0,
        |s| s.predictive_contact_distance = 11.0,
        |s| s.penetration_recovery_speed = 1.1,
        |s| s.penetration_recovery_speed = -0.1,
        |s| s.inner_body_layer = Some(2),
        // An inner body has a volume
        |s| {
            s.inner_body_layer = Some(1);
            s.base.shape =
                Arc::new(Shape::triangle(Vec3::default(), vec3(1.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0), 0.0).unwrap());
        },
    ];
    for change in changes {
        let mut settings = virtual_settings(good());
        change(&mut settings);
        is_invalid(CharacterVirtual::new(world.clone(), settings).map(|_| ()));
    }
    let settings = CharacterSettings { base: good(), mass: 80.0, friction: 0.2, gravity_factor: 1.0 };
    for bad in [
        CharacterSettings { mass: 0.0, ..settings.clone() },
        CharacterSettings { mass: f32::NAN, ..settings.clone() },
        CharacterSettings { friction: -1.0, ..settings.clone() },
        CharacterSettings { gravity_factor: 11.0, ..settings.clone() },
    ] {
        is_invalid(Character::new(world.clone(), bad).map(|_| ()));
    }

    let walker = walker(&world, 0.0, 0.0, 0.0);
    let state = walker.state();
    let default = ExtendedUpdateSettings::default();
    for x in [f32::NAN, f32::INFINITY, -0.1, 1001.0] {
        is_invalid(walker.update(x));
        is_invalid(walker.extended_update(x, None));
        is_invalid(walker.set_shape(capsule(0.2), x));
        for settings in [
            ExtendedUpdateSettings { stick_to_floor: x, ..default },
            ExtendedUpdateSettings { step_up: x, ..default },
            ExtendedUpdateSettings { min_step_forward: x, ..default },
            ExtendedUpdateSettings { step_forward_test: x, ..default },
            ExtendedUpdateSettings { max_angle_to_step: x, ..default },
            ExtendedUpdateSettings { step_down_extra: x, ..default },
        ] {
            is_invalid(walker.extended_update(DELTA_TIME, Some(settings)));
        }
    }
    is_invalid(walker.update(0.9e-4));
    // A game that pauses
    let paused = walker.state_hash();
    walker.update(0.0).unwrap();
    walker.extended_update(0.0, None).unwrap();
    assert_eq!(walker.state_hash(), paused);
    is_invalid(walker.set_rotation(Quat { w: 0.5, ..ONE }));
    is_invalid(walker.set_shape(plane.clone(), 0.03));
    is_invalid(walker.set_linear_velocity(vec3(0.0, 1.1e5, 0.0)));
    is_invalid(walker.set_position_and_rotation(rvec3(0.0, 1.1e12, 0.0), ONE));
    is_invalid(walker.set_position_and_rotation(RVec3::default(), Quat { w: 0.5, ..ONE }));
    assert_eq!(walker.state(), state);
    assert_eq!(world.state_hash(), hash);
    let character = body_character(&world, good()).unwrap();
    is_invalid(character.update_ground(f32::NAN));
    is_invalid(character.update_ground(-1.0));
    is_invalid(character.set_shape(plane, 0.03));
}

type Call = Box<dyn Fn() -> Result<(), JoltError> + Send + Sync>;

/// A listener that uses characters.
struct Listener(Vec<Call>, Mutex<Vec<Result<(), JoltError>>>, Mutex<Option<CharacterVirtual>>);

impl ContactListener for Listener {
    fn validate(&self, _: Contact) -> Result<bool, JoltError> {
        self.1.lock().unwrap().extend(self.0.iter().map(|call| call()));
        // The last reference goes here
        drop(self.2.lock().unwrap().take());
        Ok(true)
    }

    fn adjust(&self, _: Contact, settings: ContactSettings) -> Result<ContactSettings, JoltError> {
        Ok(settings)
    }
}

#[test]
fn busy_in_a_listener() {
    let world = world(4);
    let inner = |x| CharacterVirtualSettings { inner_body_layer: Some(1), ..virtual_settings(base(x, 0.0, 0.0)) };
    let walker = Arc::new(CharacterVirtual::new(world.clone(), inner(0.0)).unwrap());
    let character = Arc::new(body_character(&world, base(5.0, 0.0, 0.0)).unwrap());
    let last = CharacterVirtual::new(world.clone(), inner(10.0)).unwrap();
    let last_id = last.inner_body_id().unwrap().unwrap();
    fn call<T: Send + Sync + 'static, R: 'static>(object: &Arc<T>, f: fn(&T) -> Result<R, JoltError>) -> Call {
        let object = object.clone();
        Box::new(move || f(&object).map(|_| ()))
    }
    let shared_world = Arc::new(world.clone());
    let calls = vec![
        call(&walker, CharacterVirtual::id),
        call(&walker, CharacterVirtual::inner_body_id),
        call(&walker, CharacterVirtual::state),
        call(&walker, CharacterVirtual::contacts),
        call(&walker, CharacterVirtual::state_hash),
        call(&walker, CharacterVirtual::update_ground_velocity),
        call(&walker, |w| w.set_linear_velocity(Vec3::default())),
        call(&walker, |w| w.set_position_and_rotation(RVec3::default(), ONE)),
        call(&walker, |w| w.set_rotation(ONE)),
        call(&walker, |w| w.set_ignored_bodies(vec![])),
        call(&walker, |w| w.set_shape(capsule(0.2), 0.03)),
        call(&walker, |w| w.update(DELTA_TIME)),
        call(&walker, |w| w.extended_update(DELTA_TIME, None)),
        call(&character, |c| c.update_ground(0.05)),
        call(&character, |c| c.set_shape(capsule(0.2), 0.03)),
        call(&shared_world, |world| CharacterVirtual::new(world.clone(), virtual_settings(base(0.0, 0.0, 0.0)))),
        call(&shared_world, |world| body_character(world, base(0.0, 0.0, 0.0))),
    ];
    add(&world, body(Arc::new(Shape::sphere(0.5).unwrap()), MotionType::Dynamic, rvec3(20.0, 0.4, 0.0)));
    let listener = Arc::new(Listener(calls, Mutex::default(), Mutex::new(Some(last))));
    world.set_contact_listener(Some(listener.clone()), vec![1]).unwrap();
    world.step(DELTA_TIME, 1).unwrap();
    world.set_contact_listener(None, vec![]).unwrap();
    let results = std::mem::take(&mut *listener.1.lock().unwrap());
    assert!(results.len() >= 17 && results.iter().all(|result| *result == Err(JoltError::Busy)), "{results:?}");
    // The step removed the body of the last one
    assert_eq!(world.body_state(last_id), Err(JoltError::NoSuchBody));
    walker.update(DELTA_TIME).unwrap();
}

/// A box hangs on each character. The rope stays at its place when the character ducks, and ends with it.
#[test]
fn constraint_of_a_character() {
    let world = world(1);
    let (low, high) = (capsule(0.2), capsule(0.5));
    let base = |x| CharacterBaseSettings { shape: high.clone(), ..base(x, 5.0, 0.0) };
    let settings = CharacterVirtualSettings { inner_body_layer: Some(1), ..virtual_settings(base(0.0)) };
    let walker = CharacterVirtual::new(world.clone(), settings).unwrap();
    let character = body_character(&world, base(5.0)).unwrap();
    let ids = [walker.inner_body_id().unwrap().unwrap(), character.body_id().unwrap()];
    let ropes = [0, 1].map(|i| {
        let point1 = rvec3(5.0 * i as f64, 5.0, 0.0);
        let hanging = add(&world, body(box_shape(0.1, 0.1, 0.1), MotionType::Dynamic, RVec3 { y: 3.0, ..point1 }));
        let kind = ConstraintKind::Point(PointSettings { point1, point2: None });
        let settings = ConstraintSettings {
            kind,
            body1: Some(ids[i]),
            body2: Some(hanging),
            is_local: false,
            is_enabled: true,
            priority: 0,
            num_velocity_steps: 0,
            num_position_steps: 0,
        };
        (world.add_constraint(settings).unwrap(), hanging)
    });
    world.set_gravity(Vec3::default()).unwrap();
    assert_eq!(walker.set_shape(low.clone(), 0.03), Ok(true));
    assert_eq!(character.set_shape(low, 0.03), Ok(true));
    (0..30).for_each(|_| world.step(DELTA_TIME, 1).unwrap());
    for (i, (_, hanging)) in ropes.into_iter().enumerate() {
        let position = world.body_state(hanging).unwrap().position;
        assert!((position.y - 3.0).abs() < 1.0e-3 && (position.x - 5.0 * i as f64).abs() < 1.0e-3, "{position:?}");
    }
    drop((walker, character));
    for ((rope, hanging), id) in ropes.into_iter().zip(ids) {
        assert_eq!(world.constraint_state(rope), Err(JoltError::NoSuchConstraint));
        assert_eq!(world.body_state(id), Err(JoltError::NoSuchBody));
        world.remove_body(hanging).unwrap();
        world.destroy_body(hanging).unwrap();
    }
}

/// Two threads use one character, and others step: nothing hangs or panics, and each call works or gives `Busy`.
#[test]
fn several_threads() {
    let world = world(2);
    let shared = walker(&world, 0.0, 0.0, 0.0);
    let num_done = Mutex::new([0; 2]);
    std::thread::scope(|scope| {
        for t in 0..4_u8 {
            let (world, shared, num_done) = (&world, &shared, &num_done);
            scope.spawn(move || {
                for i in 0..100 {
                    let result = shared.extended_update(DELTA_TIME, None);
                    assert!(matches!(result, Ok(()) | Err(JoltError::Busy)), "{result:?}");
                    num_done.lock().unwrap()[usize::from(result.is_err())] += 1;
                    let settings = virtual_settings(base(f64::from(t) + 3.0, 0.0, 0.0));
                    let own = CharacterVirtualSettings { inner_body_layer: Some(1), ..settings };
                    let own = CharacterVirtual::new(world.clone(), own).unwrap();
                    let position = rvec3(3.0, 0.5 + f64::from(i % 3), 0.0);
                    let id = add(world, body(box_shape(0.5, 0.5, 0.5), MotionType::Dynamic, position));
                    walk(&own, 1.0, 0.0, None);
                    world.step(DELTA_TIME, 1).unwrap();
                    own.contacts().unwrap();
                    world.remove_body(id).unwrap();
                    world.destroy_body(id).unwrap();
                }
            });
        }
    });
    let [num_done, num_busy] = *num_done.lock().unwrap();
    assert!(num_done > 0 && num_done + num_busy == 400);
}
