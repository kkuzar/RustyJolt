// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Ragdolls: the same scene as in the engine, and wrong input.

mod common;
#[path = "../examples/scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use common::*;
use rustyjolt_ffi::*;
use std::sync::Arc;

/// The parent, half the size, the center, the joint and its axis.
type Row = (u32, Vec3, [f64; 2], [f64; 2], Vec3);

/// Part `i` of the ragdoll in `scene_hashes.rs`.
fn part((i, (parent, half_extent, center, joint, axis)): (usize, Row), offset: f64) -> RagdollPart {
    let at = |[x, y]: [f64; 2]| point(x + offset, y + 1.0, 0.0);
    let shape = Arc::new(Shape::new_box(half_extent, 0.03125).unwrap());
    let normal = Some(if axis.x == 0.0 { X } else { Y });
    let frame1 = ConstraintFrame { point: at(joint), axis, normal };
    let kind = if i == 6 || i == 8 {
        ConstraintKind::Hinge(AxisSettings {
            frame1,
            frame2: None,
            limits: Some(Limits { min: 0.0, max: 2.0 }),
            limits_spring: None,
            max_friction: 0.0,
            motor: None,
        })
    } else {
        ConstraintKind::SwingTwist(SwingTwistSettings {
            frame1,
            frame2: None,
            normal_half_angle: 0.5,
            plane_half_angle: 0.75,
            twist: Limits { min: -0.25, max: 0.25 },
            is_pyramid: false,
            max_friction: 0.0,
            twist_motor: None,
            swing_motor: None,
        })
    };
    let joint = (i > 0).then_some(RagdollJoint { parent, kind });
    RagdollPart { body: settings(shape, MotionType::Dynamic, at(center)), joint }
}

fn ragdoll(i: u32) -> RagdollSettings {
    let (minus_x, minus_y) = (vec3(-1.0, 0.0, 0.0), vec3(0.0, -1.0, 0.0));
    let (arm, leg) = (vec3(0.1875, 0.0625, 0.0625), vec3(0.0625, 0.1875, 0.0625));
    let parts = [
        (0, vec3(0.1875, 0.125, 0.125), [0.0, 1.0], [0.0, 1.0], Y),
        (0, vec3(0.1875, 0.25, 0.125), [0.0, 1.375], [0.0, 1.125], Y),
        (1, vec3(0.125, 0.125, 0.125), [0.0, 1.75], [0.0, 1.625], Y),
        (1, arm, [0.4375, 1.5], [0.25, 1.5], X),
        (1, arm, [-0.4375, 1.5], [-0.25, 1.5], minus_x),
        (0, leg, [0.125, 0.6875], [0.125, 0.875], minus_y),
        (5, leg, [0.125, 0.3125], [0.125, 0.5], X),
        (0, leg, [-0.125, 0.6875], [-0.125, 0.875], minus_y),
        (7, leg, [-0.125, 0.3125], [-0.125, 0.5], X),
    ];
    let parts = parts.into_iter().enumerate().map(|p| part(p, 2.0 * f64::from(i))).collect();
    RagdollSettings { parts, group: i, is_stabilized: true }
}

fn floor(num_threads: u32) -> World {
    let world = world(num_threads);
    let floor = Shape::new_box(vec3(100.0, 1.0, 100.0), 0.05).unwrap();
    let floor = create(&world, floor, MotionType::Static, point(0.0, -1.0, 0.0));
    world.add_body(floor, false).unwrap();
    world
}

/// All joints of the engine's `drive_to_pose_using_motors`, with bent knees.
fn pose(ids: &[RagdollIds]) -> Vec<JointTarget> {
    let bent = Quat { x: 0.6, y: 0.0, z: 0.0, w: 0.8 };
    let target = |(i, part): (usize, &RagdollIds)| {
        Some(JointTarget { joint: part.joint?, rotation: if i == 6 || i == 8 { bent } else { ONE } })
    };
    ids.iter().enumerate().filter_map(target).collect()
}

#[test]
fn same_hash_as_the_engine() {
    let (name, expected) = scene_hashes::hashes(1)[4];
    assert_eq!(name, "ragdolls");
    for num_threads in [1, 4] {
        let world = floor(num_threads);
        for i in 0..4 {
            let ids = world.create_ragdoll(ragdoll(i), true).unwrap();
            if i % 2 == 1 {
                world.drive_to_pose(pose(&ids)).unwrap();
            }
        }
        world.optimize_broad_phase().unwrap();
        run(&world, 600);
        assert_eq!(world.state_hash(), Ok(expected));
    }
}

#[test]
fn motors_reach_the_pose() {
    let world = floor(1);
    world.set_gravity(Vec3::default()).unwrap();
    let ids = world.create_ragdoll(ragdoll(0), true).unwrap();
    assert_eq!(ids.iter().map(|part| part.joint.is_some()).collect::<Vec<_>>(), [vec![false], vec![true; 8]].concat());
    world.drive_to_pose(pose(&ids)).unwrap();
    run(&world, 240);
    for i in [6, 8] {
        let angle = world.constraint_state(ids[i].joint.unwrap()).unwrap().value;
        assert!((angle - 1.287).abs() < 0.05, "{angle}");
    }
    // It goes out of the world as each other body
    assert!(ids.iter().all(|part| world.remove_body(part.body).is_err()));
    ids.iter().filter_map(|part| part.joint).for_each(|joint| world.remove_constraint(joint).unwrap());
    for part in ids {
        world.remove_body(part.body).unwrap();
        world.destroy_body(part.body).unwrap();
    }
    run(&world, 1);
}

#[test]
fn wrong_ragdolls() {
    let world = floor(1);
    let hash = world.state_hash();
    let refuse = |part: &str, change: &dyn Fn(&mut Vec<RagdollPart>)| {
        let mut settings = ragdoll(0);
        change(&mut settings.parts);
        match world.create_ragdoll(settings, true) {
            Err(JoltError::InvalidArgument { text }) => assert!(text.contains(part), "{part}: {text}"),
            result => panic!("{part}: {result:?}"),
        }
        assert_eq!(world.state_hash(), hash);
    };
    refuse("no parts", &|parts| parts.clear());
    refuse("part 1 ", &|parts| parts[1].joint.as_mut().unwrap().parent = 1);
    refuse("part 8 ", &|parts| parts[8].joint.as_mut().unwrap().parent = u32::MAX);
    refuse("friction", &|parts| parts[8].body.friction = f32::NAN);
    // The last joint fails after all others
    let gear = GearSettings { axis1: X, axis2: X, ratio: 1.0, constraint1: None, constraint2: None };
    refuse("gear", &|parts| parts[8].joint.as_mut().unwrap().kind = ConstraintKind::Gear(gear));
    let far = PointSettings { point1: point(1.0e4, 0.0, 0.0), point2: None };
    refuse("README", &|parts| parts[8].joint.as_mut().unwrap().kind = ConstraintKind::Point(far));
    refuse("dynamic", &|parts| {
        for i in [7, 8] {
            parts[i].body.motion_type = MotionType::Kinematic;
        }
    });

    let ids = world.create_ragdoll(ragdoll(0), true).unwrap();
    let other = PointSettings { point1: point(0.0, 2.0, 0.0), point2: None };
    let other = world.add_constraint(join(ConstraintKind::Point(other), None, Some(ids[0].body))).unwrap();
    let hash = world.state_hash();
    let target = |joint, rotation| JointTarget { joint, rotation };
    let good = pose(&ids);
    for wrong in [target(other, ONE), target(ids[0].body, ONE), target(other, Quat { w: 2.0, ..ONE })] {
        assert!(world.drive_to_pose([good.clone(), vec![wrong]].concat()).is_err());
    }
    assert_eq!(world.state_hash(), hash);
}
