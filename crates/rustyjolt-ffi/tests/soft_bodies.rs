// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Soft bodies.

#[path = "../examples/soft_body_hashes.rs"]
#[allow(dead_code)]
mod soft_body_hashes;

use rustyjolt::core::hash_bytes;
use rustyjolt_ffi::*;
use std::sync::{Arc, Mutex};

const ONE: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };
const DELTA_TIME: f32 = 1.0 / 60.0;
const SIMPLE: FaceConstraints = FaceConstraints {
    compliance: 1.0e-4,
    shear_compliance: 1.0e-4,
    bend_type: BendType::None,
    bend_compliance: 0.0,
    long_range_attachment: LongRangeAttachment::None,
    long_range_factor: 1.0,
};

fn rvec3(x: f64, y: f64, z: f64) -> RVec3 {
    RVec3 { x, y, z }
}

fn body(shape: Shape, motion_type: MotionType, position: RVec3) -> BodySettings {
    BodySettings {
        shape: Arc::new(shape),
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
fn world(num_threads: u32) -> World {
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
    let floor = Shape::new_box(Vec3 { x: 50.0, y: 1.0, z: 50.0 }, 0.05).unwrap();
    add(&world, body(floor, MotionType::Static, rvec3(0.0, -1.0, 0.0)));
    world
}

fn floats(numbers: &[[f32; 4]]) -> Vec<u8> {
    numbers.iter().flatten().copied().flat_map(f32::to_le_bytes).collect()
}

fn indices<const N: usize>(faces: &[[u32; N]]) -> Vec<u8> {
    faces.iter().flatten().copied().flat_map(u32::to_le_bytes).collect()
}

/// Indices and a compliance.
fn constraints<const N: usize>(all: &[([u32; N], f32)]) -> Vec<u8> {
    all.iter().flat_map(|(vertices, c)| [indices(&[*vertices]), c.to_le_bytes().to_vec()].concat()).collect()
}

/// `n * n` vertices in the plane of X and Z.
fn grid(n: u8, spacing: f32, first_mass: f32, mass: f32) -> (Vec<[f32; 4]>, Vec<[u32; 3]>) {
    let place = |i: u8| spacing * (f32::from(i) - 0.5 * f32::from(n - 1));
    let row = |z: u8| (0..n).map(move |x| [place(x), 0.0, place(z), if x == 0 && z == 0 { first_mass } else { mass }]);
    let vertices = (0..n).flat_map(row).collect();
    let n = u32::from(n);
    let square = |i: u32| [[i, i + n, i + n + 1], [i, i + n + 1, i + 1]];
    (vertices, (0..n - 1).flat_map(|z| (0..n - 1).flat_map(move |x| square(z * n + x))).collect())
}

fn from_faces(
    (vertices, faces): (Vec<[f32; 4]>, Vec<[u32; 3]>),
    constraints: Option<FaceConstraints>,
) -> Result<SoftBodySharedSettings, JoltError> {
    SoftBodySharedSettings::new(&floats(&vertices), &indices(&faces), &[], &[], constraints)
}

fn soft(shared: SoftBodySharedSettings, position: RVec3) -> SoftBodySettings {
    SoftBodySettings {
        shared: Arc::new(shared),
        object_layer: 1,
        position,
        rotation: ONE,
        num_iterations: 5,
        linear_damping: 0.1,
        friction: 0.2,
        restitution: 0.0,
        gravity_factor: 1.0,
        pressure: 0.0,
        vertex_radius: 0.0,
        allow_sleeping: true,
        faces_double_sided: false,
        user_data: 0,
        collision_group: None,
    }
}

fn add_soft(world: &World, settings: SoftBodySettings) -> u64 {
    let id = world.create_soft_body(settings).unwrap();
    world.add_body(id, true).unwrap();
    id
}

/// The positions and velocities.
fn vertices(world: &World, id: u64) -> Vec<[f32; 6]> {
    let bytes = world.soft_body_vertices(id).unwrap();
    let numbers: Vec<_> = bytes.as_chunks().0.iter().map(|&bytes| f32::from_le_bytes(bytes)).collect();
    numbers.as_chunks().0.to_vec()
}

fn to_bytes(vertices: &[[f32; 6]]) -> Vec<u8> {
    vertices.iter().flatten().copied().flat_map(f32::to_le_bytes).collect()
}

fn box_ball() -> (Vec<[f32; 4]>, Vec<[u32; 3]>) {
    let vertices = (0..8_u8).map(|i| {
        let [x, y, z] = [i & 1, i >> 1 & 1, i >> 2].map(|bit| f32::from(bit) - 0.5);
        [x, y, z, 1.0]
    });
    let squares = [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]];
    (vertices.collect(), squares.iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect())
}

/// The scene of `soft_body_hashes`.
fn scene(num_threads: u32) -> [(&'static str, u64); 2] {
    let world = world(num_threads);
    add(&world, body(Shape::sphere(1.0).unwrap(), MotionType::Static, rvec3(0.0, 1.0, 0.0)));
    let cloth = FaceConstraints {
        compliance: 1.0e-5,
        shear_compliance: 1.0e-4,
        bend_type: BendType::Distance,
        bend_compliance: 1.0e-3,
        ..SIMPLE
    };
    let flag = FaceConstraints {
        compliance: 2.0e-4,
        bend_type: BendType::Dihedral,
        long_range_attachment: LongRangeAttachment::AlongEdges,
        long_range_factor: 1.0625,
        ..cloth
    };
    let cloth = from_faces(grid(25, 0.125, 0.125, 0.125), Some(cloth)).unwrap();
    let flag = from_faces(grid(10, 0.25, 0.0, 0.25), Some(flag)).unwrap();
    let ball = from_faces(box_ball(), Some(SIMPLE)).unwrap();
    let rope: Vec<_> = (0..12_u8).map(|i| [0.25 * f32::from(i), 0.0, 0.0, if i == 0 { 0.0 } else { 0.5 }]).collect();
    let edges: Vec<_> = (0..11).map(|i| ([i, i + 1], 1.0e-5)).collect();
    let rope = SoftBodySharedSettings::new(&floats(&rope), &[], &constraints(&edges), &[], None).unwrap();
    let corners = [[0.0, 0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 1.0], [0.0, 1.0, 0.0, 1.0], [0.0, 0.0, 1.0, 1.0]];
    let edges = constraints(&[([0, 1], 1.0e-3), ([0, 2], 1.0e-3), ([0, 3], 1.0e-3)]);
    let volumes = constraints(&[([0, 1, 2, 3], 1.0e-4)]);
    let tetrahedron = SoftBodySharedSettings::new(&floats(&corners), &[], &edges, &volumes, None).unwrap();
    let ids = [
        SoftBodySettings {
            vertex_radius: 0.03,
            friction: 0.5,
            linear_damping: 0.25,
            ..soft(cloth, rvec3(0.0, 2.5, 0.0))
        },
        SoftBodySettings {
            rotation: Quat { x: 0.6, y: 0.0, z: 0.0, w: 0.8 },
            allow_sleeping: false,
            user_data: 7,
            ..soft(flag, rvec3(6.0, 4.0, 0.0))
        },
        SoftBodySettings { pressure: 250.0, restitution: 0.5, num_iterations: 8, ..soft(ball, rvec3(-5.0, 2.0, 0.0)) },
        SoftBodySettings {
            gravity_factor: 1.25,
            faces_double_sided: true,
            ..soft(SoftBodySharedSettings::cube(4, 0.25).unwrap(), rvec3(-5.0, 4.0, 0.25))
        },
        soft(rope, rvec3(0.0, 4.0, 5.0)),
        soft(tetrahedron, rvec3(-10.0, 2.0, 0.0)),
    ]
    .map(|settings| add_soft(&world, settings));
    world.optimize_broad_phase().unwrap();

    let mut bytes = vec![];
    for step in 0..300 {
        if step == 100 {
            world.set_soft_body_masses(ids[1], &floats(&[[0.25; 4]; 25]), true).unwrap();
        }
        if step == 150 {
            let mut all = vertices(&world, ids[0]);
            all.iter_mut().for_each(|v| v[4] += 4.0);
            world.set_soft_body_vertices(ids[0], &to_bytes(&all), true).unwrap();
        }
        if step == 200 {
            world.set_soft_body_pressure(ids[2], 100.0, true).unwrap();
        }
        world.step(DELTA_TIME, 1).unwrap();
        if step == 80 {
            // The cloth lies on the sphere, and the corner of the flag holds
            let top = world.body_state(ids[0]).unwrap().position.y;
            let highest = vertices(&world, ids[0])
                .iter()
                .fold(-9.0_f64, |y, v| if f64::from(v[1]) > y { v[1].into() } else { y });
            assert!((top + highest - 2.03).abs() < 0.05, "{top} {highest}");
            assert_eq!(vertices(&world, ids[1])[0][3..], [0.0; 3]);
        }
        if step % 10 == 9 {
            ids.iter().for_each(|&id| bytes.extend(world.soft_body_vertices(id).unwrap()));
        }
    }
    assert_eq!(world.body_state(ids[1]).unwrap().user_data, 7);
    [("softBodies", world.state_hash().unwrap()), ("vertices", hash_bytes(&bytes, 0xcbf2_9ce4_8422_2325))]
}

#[test]
fn same_hashes_as_the_engine() {
    let expected = soft_body_hashes::hashes(1);
    assert_eq!([scene(1), scene(4)], [expected; 2]);
}

/// With more gas in it the ball is bigger, and a pinned vertex stays or moves with its velocity.
#[test]
fn pressure_and_pinned_vertices() {
    let world = world(1);
    world.set_gravity(Vec3::default()).unwrap();
    let ball = soft(from_faces(box_ball(), Some(SIMPLE)).unwrap(), rvec3(0.0, 5.0, 0.0));
    let id = add_soft(&world, SoftBodySettings { allow_sleeping: false, ..ball });
    let size = || {
        (0..120).for_each(|_| world.step(DELTA_TIME, 1).unwrap());
        vertices(&world, id).iter().map(|v| v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sum::<f32>()
    };
    let without = size();
    assert!((without - 6.0).abs() < 0.01, "{without}");
    world.set_soft_body_pressure(id, 2000.0, true).unwrap();
    let with = size();
    assert!(with > without + 0.1, "{with}");
    world.set_soft_body_pressure(id, 0.0, true).unwrap();
    assert!(size() < without + 0.05);

    // Vertex 0 stops when it gets pinned
    let mut all = vertices(&world, id);
    all.iter_mut().for_each(|v| v[3] = 1.0);
    world.set_soft_body_vertices(id, &to_bytes(&all), true).unwrap();
    let mut masses = [1.0; 8];
    masses[0] = 0.0;
    let bytes: Vec<_> = masses.iter().copied().flat_map(f32::to_le_bytes).collect();
    world.set_soft_body_masses(id, &bytes, true).unwrap();
    let x = || world.body_state(id).unwrap().position.x + f64::from(vertices(&world, id)[0][0]);
    let start = x();
    size();
    assert!((x() - start).abs() < 1.0e-4);
    let mut all = vertices(&world, id);
    all[0][3] = 0.5;
    world.set_soft_body_vertices(id, &to_bytes(&all), true).unwrap();
    size();
    assert!((x() - start - 1.0).abs() < 1.0e-2, "{}", x() - start);
}

/// The functions for all bodies.
#[test]
fn as_other_bodies() {
    let world = world(1);
    let new = |position| {
        let cloth = from_faces(grid(5, 0.5, 1.0, 1.0), Some(SIMPLE)).unwrap();
        world.create_soft_body(soft(cloth, position)).unwrap()
    };
    // The state has the time of the last step with an active body
    let first = new(rvec3(1.0, 3.0, 2.0));
    world.add_body(first, true).unwrap();
    world.step(DELTA_TIME, 1).unwrap();
    world.remove_body(first).unwrap();
    world.destroy_body(first).unwrap();
    let hash = world.state_hash();
    let id = new(rvec3(1.0, 3.0, 2.0));
    assert!(!world.body_state(id).unwrap().is_added);
    world.add_body(id, true).unwrap();
    let state = world.body_state(id).unwrap();
    assert!(state.is_added && state.is_active && state.position == rvec3(1.0, 3.0, 2.0) && state.rotation == ONE);
    assert_eq!(world.active_soft_bodies(), Ok(vec![id]));
    assert_eq!(world.active_bodies(), Ok(vec![]));
    assert_eq!(world.bodies(&id.to_le_bytes()).unwrap().len(), 52 + 3 * position_size().unwrap() as usize);

    // A ray finds both sides of the faces, and the normal is that of the front, which is above
    let ray = |y, direction| {
        let filter = QueryFilter { object_layers: vec![1], ignored_bodies: vec![] };
        world.cast_ray(rvec3(1.1, y, 2.2), Vec3 { x: 0.0, y: direction, z: 0.0 }, Some(filter)).unwrap()
    };
    let hit = ray(5.0, -10.0).unwrap();
    assert!(hit.id == id && (hit.fraction - 0.2).abs() < 1.0e-5 && hit.normal.y > 0.99, "{hit:?}");
    let hit = ray(1.0, 10.0).unwrap();
    assert!(hit.id == id && (hit.fraction - 0.2).abs() < 1.0e-5 && hit.normal.y > 0.99, "{hit:?}");

    // Its velocity is that of its vertices
    let velocity = Vec3 { x: 5.0, y: 0.0, z: 0.0 };
    world.set_velocity(id, velocity, Vec3::default()).unwrap();
    world.add_impulse(id, velocity).unwrap();
    world.step(DELTA_TIME, 1).unwrap();
    assert!(world.body_state(id).unwrap().linear_velocity.x.abs() < 1.0e-3);
    // The force is for the whole body of 25 kg
    world.add_force(id, Vec3 { x: 25.0 * 60.0, y: 0.0, z: 0.0 }).unwrap();
    world.step(DELTA_TIME, 1).unwrap();
    let speed = world.body_state(id).unwrap().linear_velocity.x;
    assert!((speed - 1.0).abs() < 0.05, "{speed}");

    let turned = Quat { x: 0.0, y: 0.6, z: 0.0, w: 0.8 };
    world.set_position_and_rotation(id, rvec3(5.0, 4.0, 0.0), turned, true).unwrap();
    assert_eq!(world.body_state(id).unwrap().rotation, turned);
    let origin = vec![0; 3 * position_size().unwrap() as usize];
    let place = [id.to_le_bytes().to_vec(), origin, floats(&[[0.0, 0.0, 0.0, 1.0]])].concat();
    let result = world.move_kinematic(&place, 0.1);
    assert!(matches!(&result, Err(JoltError::InvalidArgument { text }) if text.contains("soft")), "{result:?}");
    let constraint = ConstraintSettings {
        kind: ConstraintKind::Point(PointSettings { point1: rvec3(5.0, 4.0, 0.0), point2: None }),
        body1: None,
        body2: Some(id),
        is_local: false,
        is_enabled: true,
        priority: 0,
        num_velocity_steps: 0,
        num_position_steps: 0,
    };
    let result = world.add_constraint(constraint);
    assert!(matches!(&result, Err(JoltError::InvalidArgument { text }) if text.contains("soft")), "{result:?}");
    // It falls and sleeps, and says so
    let mut slept = false;
    for _ in 0..2000 {
        world.step(DELTA_TIME, 1).unwrap();
        let sleeps = |event: &Event| matches!(event, Event::BodyDeactivated { id: slept, .. } if *slept == id);
        slept |= world.take_events().unwrap().iter().any(sleeps);
    }
    let state = world.body_state(id).unwrap();
    assert!(slept && !state.is_active && state.position.y.abs() < 0.1, "{state:?}");
    assert_eq!(world.active_soft_bodies(), Ok(vec![]));
    world.set_soft_body_pressure(id, 0.0, false).unwrap();
    assert_eq!(world.active_soft_bodies(), Ok(vec![]));
    world.set_soft_body_pressure(id, 0.0, true).unwrap();
    assert_eq!(world.active_soft_bodies(), Ok(vec![id]));

    world.remove_body(id).unwrap();
    world.destroy_body(id).unwrap();
    assert_eq!(world.soft_body_vertices(id), Err(JoltError::NoSuchBody));
    assert_eq!(world.state_hash(), hash);
}

/// A shape hits only the front of the faces, or both sides.
#[test]
fn faces_double_sided() {
    let hits = |faces_double_sided| {
        let world = world(1);
        let cloth = from_faces(grid(5, 0.5, 1.0, 1.0), None).unwrap();
        add_soft(&world, SoftBodySettings { faces_double_sided, ..soft(cloth, rvec3(0.0, 3.0, 0.0)) });
        [5.0, 1.0].map(|y| {
            let ball = Arc::new(Shape::sphere(0.1).unwrap());
            let direction = Vec3 { x: 0.0, y: if y > 3.0 { -3.0 } else { 3.0 }, z: 0.0 };
            let filter = QueryFilter { object_layers: vec![1], ignored_bodies: vec![] };
            world.cast_shape(ball, rvec3(0.1, y, 0.2), direction, None, Some(filter)).unwrap().is_some()
        })
    };
    assert_eq!([hits(false), hits(true)], [[true, false], [true, true]]);
}

#[test]
fn cube() {
    let cube = SoftBodySharedSettings::cube(3, 0.5).unwrap();
    assert_eq!(cube.faces().unwrap().len(), 6 * 2 * 4 * 12);
    let world = world(1);
    let id = add_soft(&world, soft(cube, rvec3(0.0, 1.0, 0.0)));
    let all = vertices(&world, id);
    assert!(all.len() == 27 && all[0] == [-0.5, -0.5, -0.5, 0.0, 0.0, 0.0]);
    (0..200).for_each(|_| world.step(DELTA_TIME, 1).unwrap());
    let y = world.body_state(id).unwrap().position.y;
    assert!((y - 0.5).abs() < 0.1, "{y}");
}

/// The force of a step has a limit for each vertex, also when the masses change after it.
#[test]
fn force_limit() {
    let world = world(1);
    let heavy = from_faces(grid(5, 0.5, 0.0, 2.0), None).unwrap();
    let id = add_soft(&world, soft(heavy, rvec3(0.0, 9.0, 0.0)));
    // 25 vertices, the lightest has 2 kg
    let max = 1.0e5 * 25.0 * 2.0;
    let x = |x: f32| Vec3 { x, y: 0.0, z: 0.0 };
    for bad in [f32::MAX, 1.001 * max] {
        is_invalid(world.add_force(id, x(bad)));
        is_invalid(world.add_forces(&[&id.to_le_bytes()[..], &floats(&[[bad, 0.0, 0.0, 0.0]])[..12]].concat()));
    }
    is_invalid(world.add_impulse(id, x(f32::MAX)));
    world.add_force(id, x(0.6 * max)).unwrap();
    is_invalid(world.add_force(id, x(0.6 * max)));

    let masses = |light: f32| -> Vec<u8> {
        let mass = |i| {
            if i == 0 {
                0.0
            } else if i == 7 {
                light
            } else {
                2.0
            }
        };
        (0..25).flat_map(|i| f32::to_le_bytes(mass(i))).collect()
    };
    is_invalid(world.set_soft_body_masses(id, &masses(1.0), true));
    world.set_soft_body_masses(id, &masses(1.25), true).unwrap();
    world.step(DELTA_TIME, 1).unwrap();
    assert!(vertices(&world, id).iter().flatten().all(|x| x.is_finite()));
    // The step used the force
    world.set_soft_body_masses(id, &masses(0.01), true).unwrap();
    is_invalid(world.add_force(id, x(1.001e5 * 25.0 * 0.01)));
    world.add_force(id, x(0.999e5 * 25.0 * 0.01)).unwrap();
}

/// A cloth falls through a box of its group.
#[test]
fn collision_group() {
    let filter = Arc::new(GroupFilter::new(2, vec![SubGroupPair { sub_group1: 0, sub_group2: 1 }]).unwrap());
    let group = |group, sub_group| Some(CollisionGroup { filter: filter.clone(), group, sub_group });
    for (other, is_through) in [(group(1, 1), true), (group(2, 1), false), (None, false)] {
        let world = world(1);
        let cloth = from_faces(grid(9, 0.25, 1.0, 1.0), None).unwrap();
        let cloth = soft(cloth, rvec3(0.0, 3.0, 0.0));
        is_invalid(world.create_soft_body(SoftBodySettings { collision_group: group(1, 2), ..cloth.clone() }));
        let id = add_soft(&world, SoftBodySettings { collision_group: group(1, 0), ..cloth });
        let table = Shape::new_box(Vec3 { x: 1.5, y: 0.5, z: 1.5 }, 0.05).unwrap();
        add(&world, BodySettings { collision_group: other, ..body(table, MotionType::Static, rvec3(0.0, 1.0, 0.0)) });
        (0..180).for_each(|_| world.step(DELTA_TIME, 1).unwrap());
        assert_eq!(world.body_state(id).unwrap().position.y < 0.5, is_through);
    }
}

/// A cloth that hangs at a corner.
#[test]
fn long_range_attachment() {
    let length = |long_range_attachment| {
        let world = world(1);
        let cloth = FaceConstraints { compliance: 1.0e-3, long_range_attachment, ..SIMPLE };
        let cloth = from_faces(grid(15, 0.25, 0.0, 1.0), Some(cloth)).unwrap();
        let id = add_soft(&world, SoftBodySettings { num_iterations: 1, ..soft(cloth, rvec3(0.0, 20.0, 0.0)) });
        (0..300).for_each(|_| world.step(DELTA_TIME, 1).unwrap());
        let all = vertices(&world, id);
        let from_pin = |v: &[f32; 6]| (0..3).map(|i| (v[i] - all[0][i]) * (v[i] - all[0][i])).sum::<f32>().sqrt();
        all.iter().map(from_pin).fold(0.0, |max, x| if x > max { x } else { max })
    };
    let [without, straight, edges] =
        [LongRangeAttachment::None, LongRangeAttachment::Straight, LongRangeAttachment::AlongEdges].map(length);
    // The diagonal of the cloth
    let diagonal = 14.0 * 0.25 * 2.0_f32.sqrt();
    assert!(straight < 1.01 * diagonal && edges < 1.05 * diagonal, "{straight} {edges}");
    assert!(without > 1.06 * diagonal, "{without}");
}

/// The largest bodies that are allowed: none takes minutes.
#[test]
fn slowest() {
    let slow = |name: &str, num_vertices: u32, edges: &[[u32; 2]]| {
        let place = |i: u32| [i % 100, i / 100 % 100, i / 10000].map(|x| 0.5 * f32::from(x as u8));
        let vertices: Vec<_> = (0..num_vertices).map(|i| [place(i)[0], place(i)[1], place(i)[2], 1.0]).collect();
        let edges: Vec<_> = edges.iter().map(|&edge| (edge, 0.0)).collect();
        let start = std::time::Instant::now();
        SoftBodySharedSettings::new(&floats(&vertices), &[], &constraints(&edges), &[], None).unwrap();
        println!("{name}: {:?}", start.elapsed());
        assert!(start.elapsed().as_secs() < 60);
    };
    slow("alone", 10_000, &[]);
    let pairs: Vec<_> = (0..7000).map(|i| [2 * i, 2 * i + 1]).collect();
    slow("pairs", 14_000, &pairs);
    // Each with the next `n`, so with 2 `n`
    let ring = |num_vertices, n| -> Vec<[u32; 2]> {
        (0..num_vertices).flat_map(|i| (1..=n).map(move |k| [i, (i + k) % num_vertices])).collect()
    };
    slow("256 connections", 1520, &ring(1520, 128));
    slow("100 connections", 9900, &ring(9900, 50));
    slow("30 connections", 100_000, &ring(100_000, 15));
}

/// As many vertices as possible.
#[test]
fn largest() {
    let world = world(4);
    let start = std::time::Instant::now();
    let cube = SoftBodySharedSettings::cube(46, 0.05).unwrap();
    println!("cube: {:?}", start.elapsed());
    let id = add_soft(&world, soft(cube, rvec3(0.0, 3.0, 0.0)));
    world.step(DELTA_TIME, 1).unwrap();
    assert_eq!(vertices(&world, id).len(), 97336);
    let cloth = FaceConstraints {
        bend_type: BendType::Dihedral,
        long_range_attachment: LongRangeAttachment::AlongEdges,
        ..SIMPLE
    };
    let cloth = from_faces(grid(250, 0.05, 0.0, 1.0), Some(cloth)).unwrap();
    println!("cloth: {:?}", start.elapsed());
    add_soft(&world, soft(cloth, rvec3(0.0, 9.0, 0.0)));
    world.step(DELTA_TIME, 1).unwrap();
    println!("steps: {:?}", start.elapsed());
    assert!(start.elapsed().as_secs() < 60);
}

#[track_caller]
fn is_invalid<T>(result: Result<T, JoltError>) {
    assert!(matches!(result, Err(JoltError::InvalidArgument { .. })), "{:?}", result.err());
}

#[test]
fn wrong_input() {
    let new = |v: &[[f32; 4]], f: &[[u32; 3]], e: &[([u32; 2], f32)], t: &[([u32; 4], f32)], c| {
        SoftBodySharedSettings::new(&floats(v), &indices(f), &constraints(e), &constraints(t), c).map(|_| ())
    };
    let good = [[0.0, 0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 1.0], [0.0, 1.0, 0.0, 1.0], [0.0, 0.0, 1.0, 1.0]];
    let with = |vertex| [good[0], good[1], good[2], vertex];
    let all = |v: [[f32; 4]; 4]| {
        let faces = [[0, 1, 2], [1, 0, 3]];
        new(
            &v,
            &faces,
            &[([0, 3], 0.0)],
            &[([0, 1, 2, 3], 0.0)],
            Some(FaceConstraints { bend_type: BendType::Distance, ..SIMPLE }),
        )
    };
    all(good).unwrap();
    all(with([0.0, 0.0, 1.0, 0.0])).unwrap();
    for bad in [
        [f32::NAN, 0.0, 0.0, 1.0],
        [0.0, 1.1e3, 0.0, 1.0],
        [0.0, 0.0, 1.0, -1.0],
        [0.0, 0.0, 1.0, f32::NAN],
        [0.0, 0.0, 1.0, 1.0e-7],
        [0.0, 0.0, 1.0, 1.1e6],
        // Equal to vertex 0
        [0.0, 0.0, 0.0, 1.0],
        // Equal to vertex 2, which is on the other side of the edge
        [0.0, 1.0, 0.0, 1.0],
    ] {
        is_invalid(all(with(bad)));
    }
    is_invalid(new(&[], &[], &[], &[], None));
    is_invalid(new(&good, &[[0, 1, 4]], &[], &[], None));
    is_invalid(new(&good, &[[0, 1, 1]], &[], &[], None));
    is_invalid(new(&good, &[[0, 1, 2]; 17], &[], &[], None));
    is_invalid(new(&good, &[], &[([0, 4], 0.0)], &[], None));
    is_invalid(new(&good, &[], &[([2, 2], 0.0)], &[], None));
    is_invalid(new(&good, &[], &[], &[([0, 1, 2, 4], 0.0)], None));
    is_invalid(new(&good, &[], &[], &[([0, 1, 2, 0], 0.0)], None));
    for x in [f32::NAN, -1.0, 1.1e6] {
        is_invalid(new(&good, &[], &[([0, 1], x)], &[], None));
        is_invalid(new(&good, &[], &[], &[([0, 1, 2, 3], x)], None));
        for bad in [
            FaceConstraints { compliance: x, ..SIMPLE },
            FaceConstraints { shear_compliance: x, ..SIMPLE },
            FaceConstraints { bend_compliance: x, ..SIMPLE },
            FaceConstraints { long_range_factor: x, ..SIMPLE },
        ] {
            is_invalid(new(&good, &[[0, 1, 2]], &[], &[], Some(bad)));
        }
    }
    // An attachment needs faces
    let attached = Some(FaceConstraints { long_range_attachment: LongRangeAttachment::AlongEdges, ..SIMPLE });
    is_invalid(new(&good, &[], &[([0, 1], 0.0)], &[], attached));
    // Too many connections or pieces
    let many = |n: u16| -> Vec<_> { (0..n).map(|i| [f32::from(i % 200), f32::from(i / 200), 0.0, 1.0]).collect() };
    let star = |n: u32| -> Vec<_> { (1..=n).map(|i| ([0, i], 0.0)).collect() };
    new(&many(257), &[], &star(256), &[], None).unwrap();
    is_invalid(new(&many(258), &[], &star(257), &[], None));
    is_invalid(new(&many(10_001), &[], &[], &[], None));
    let next = |i: u32| (1..=128).map(move |k| ([i, (i + k) % 1530], 0.0));
    is_invalid(new(&many(1530), &[], &(0..1530).flat_map(next).collect::<Vec<_>>(), &[], None));
    is_invalid(SoftBodySharedSettings::new(&[0; 17], &[], &[], &[], None));
    is_invalid(SoftBodySharedSettings::new(&floats(&good), &[0; 11], &[], &[], None));
    is_invalid(SoftBodySharedSettings::new(&vec![0; 1_600_016], &[], &[], &[], None));
    for (size, spacing) in [(0, 0.1), (1, 0.1), (47, 0.1), (u32::MAX, 0.1), (2, 0.0), (2, 11.0), (2, f32::NAN)] {
        is_invalid(SoftBodySharedSettings::cube(size, spacing));
    }

    let world = world(1);
    let id = add_soft(&world, soft(SoftBodySharedSettings::cube(2, 1.0).unwrap(), rvec3(0.0, 2.0, 0.0)));
    let hash = world.state_hash();
    let changes: [fn(&mut SoftBodySettings); 13] = [
        |s| s.object_layer = 2,
        |s| s.position.x = f64::NAN,
        |s| s.rotation.w = 0.5,
        |s| s.num_iterations = 0,
        |s| s.num_iterations = 101,
        |s| s.linear_damping = -1.0,
        |s| s.friction = 11.0,
        |s| s.restitution = f32::NAN,
        |s| s.gravity_factor = -11.0,
        |s| s.pressure = -1.0,
        |s| s.pressure = 1.1e6,
        |s| s.vertex_radius = -0.1,
        |s| s.vertex_radius = f32::NAN,
    ];
    for change in changes {
        let mut settings = soft(SoftBodySharedSettings::cube(2, 1.0).unwrap(), RVec3::default());
        change(&mut settings);
        is_invalid(world.create_soft_body(settings));
    }
    // The pressure is only for closed bodies, and must fit to the volume and the masses
    let (corners, faces) = box_ball();
    let ball = |faces: &[[u32; 3]], pressure| {
        let ball = from_faces((corners.clone(), faces.to_vec()), None).unwrap();
        world.create_soft_body(SoftBodySettings { pressure, ..soft(ball, RVec3::default()) }).map(|_| ())
    };
    is_invalid(ball(&faces[1..], 1.0));
    is_invalid(ball(&faces.iter().map(|&[a, b, c]| [a, c, b]).collect::<Vec<_>>(), 1.0));
    is_invalid(ball(&faces, 1.0e6));
    ball(&faces, 1.0e5).unwrap();
    let cube = SoftBodySharedSettings::cube(2, 1.0).unwrap();
    let cube = world.create_soft_body(SoftBodySettings { pressure: 1.0e5, ..soft(cube, RVec3::default()) }).unwrap();
    is_invalid(world.set_soft_body_masses(cube, &floats(&[[0.1; 4]; 2]), true));
    is_invalid(world.set_soft_body_pressure(cube, 1.0e6, true));
    world.set_soft_body_pressure(cube, 1.0e4, true).unwrap();
    world.set_soft_body_masses(cube, &floats(&[[0.1; 4]; 2]), true).unwrap();

    let all = vertices(&world, id);
    is_invalid(world.set_soft_body_vertices(id, &to_bytes(&all[1..]), true));
    is_invalid(world.set_soft_body_vertices(id, &[0; 25], true));
    for (i, x) in [(0, f32::NAN), (1, 1.1e5), (3, f32::INFINITY), (4, 1.1e5)] {
        let mut all = all.clone();
        all[7][i] = x;
        is_invalid(world.set_soft_body_vertices(id, &to_bytes(&all), true));
    }
    is_invalid(world.set_soft_body_masses(id, &floats(&[[1.0; 4]]), true));
    is_invalid(world.set_soft_body_masses(id, &floats(&[[1.0; 4], [1.0, 1.0, 1.0, -1.0]]), true));
    is_invalid(world.set_soft_body_pressure(id, f32::NAN, true));
    assert_eq!(world.state_hash(), hash);

    // It is lowered to 500 m/s
    let mut fast = all.clone();
    fast[0][3] = 1.0e5;
    world.set_soft_body_vertices(id, &to_bytes(&fast), true).unwrap();
    assert!((vertices(&world, id)[0][3] - 500.0).abs() < 0.01);

    // A rigid body
    let ball = add(&world, body(Shape::sphere(0.5).unwrap(), MotionType::Dynamic, rvec3(9.0, 2.0, 0.0)));
    is_invalid(world.soft_body_vertices(ball));
    is_invalid(world.set_soft_body_vertices(ball, &[], true));
    is_invalid(world.set_soft_body_masses(ball, &[], true));
    is_invalid(world.set_soft_body_pressure(ball, 1.0, true));
    assert_eq!(world.soft_body_vertices(5), Err(JoltError::NoSuchBody));
}

/// Uses the soft body in a contact listener.
struct Listener(Arc<World>, u64, Arc<SoftBodySharedSettings>, Mutex<Vec<Result<(), JoltError>>>);

impl ContactListener for Listener {
    fn validate(&self, _: Contact) -> Result<bool, JoltError> {
        let Self(world, id, shared, results) = self;
        let settings = SoftBodySettings {
            shared: shared.clone(),
            ..soft(SoftBodySharedSettings::cube(2, 1.0)?, RVec3::default())
        };
        results.lock().unwrap().extend([
            world.create_soft_body(settings).map(|_| ()),
            world.active_soft_bodies().map(|_| ()),
            world.soft_body_vertices(*id).map(|_| ()),
            world.set_soft_body_vertices(*id, &[0; 192], true),
            world.set_soft_body_masses(*id, &floats(&[[1.0; 4]; 2]), true),
            world.set_soft_body_pressure(*id, 1.0, true),
        ]);
        Ok(true)
    }

    fn adjust(&self, _: Contact, settings: ContactSettings) -> Result<ContactSettings, JoltError> {
        Ok(settings)
    }
}

#[test]
fn busy_in_a_listener() {
    let world = Arc::new(world(4));
    let shared = Arc::new(SoftBodySharedSettings::cube(2, 1.0).unwrap());
    let settings = SoftBodySettings {
        shared: shared.clone(),
        ..soft(SoftBodySharedSettings::cube(2, 1.0).unwrap(), rvec3(0.0, 2.0, 0.0))
    };
    let id = add_soft(&world, settings);
    add(&world, body(Shape::sphere(0.5).unwrap(), MotionType::Dynamic, rvec3(9.0, 0.4, 0.0)));
    let listener = Arc::new(Listener(world.clone(), id, shared, Mutex::default()));
    world.set_contact_listener(Some(listener.clone()), vec![1]).unwrap();
    world.step(DELTA_TIME, 1).unwrap();
    world.set_contact_listener(None, vec![]).unwrap();
    let results = listener.3.lock().unwrap();
    assert!(results.len() >= 6 && results.iter().all(|result| *result == Err(JoltError::Busy)), "{results:?}");
}
