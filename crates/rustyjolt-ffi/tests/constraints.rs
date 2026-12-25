// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Constraints: the same scene as in the engine, wrong input, and what they report.

#[path = "../examples/scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use rustyjolt_ffi::ConstraintKind::*;
use rustyjolt_ffi::*;
use std::sync::{Arc, Mutex, Weak};

const ONE: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };
const X: Vec3 = Vec3 { x: 1.0, y: 0.0, z: 0.0 };
const Y: Vec3 = Vec3 { x: 0.0, y: 1.0, z: 0.0 };
const Z: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 1.0 };

fn vec3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3 { x, y, z }
}

fn point(x: f64, y: f64, z: f64) -> RVec3 {
    RVec3 { x, y, z }
}

fn world(num_threads: u32) -> World {
    World::new(WorldSettings {
        broad_phase_layers: vec![0, 1],
        colliding_layers: vec![LayerPair { layer1: 0, layer2: 1 }, LayerPair { layer1: 1, layer2: 1 }],
        num_threads,
        max_bodies: 1024,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        persisted_events: false,
    })
    .unwrap()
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
        mass: None,
        linear_damping: 0.05,
        angular_damping: 0.05,
        freedom: Freedom::default(),
        linear_cast: false,
        enhanced_internal_edge_removal: false,
    }
}

/// A body that is not in the world.
fn create(world: &World, shape: Shape, motion_type: MotionType, position: RVec3) -> u64 {
    world.create_body(body(shape, motion_type, position)).unwrap()
}

fn small_box() -> Shape {
    Shape::new_box(vec3(0.5, 0.25, 0.375), 0.05).unwrap()
}

fn add(world: &World, position: RVec3) -> u64 {
    let id = create(world, small_box(), MotionType::Dynamic, position);
    world.add_body(id, true).unwrap();
    id
}

fn join(kind: ConstraintKind, body1: Option<u64>, body2: Option<u64>) -> ConstraintSettings {
    ConstraintSettings {
        kind,
        body1,
        body2,
        is_local: false,
        is_enabled: true,
        priority: 0,
        num_velocity_steps: 0,
        num_position_steps: 0,
    }
}

fn frame(point: RVec3, axis: Vec3, normal: Vec3) -> ConstraintFrame {
    ConstraintFrame { point, axis, normal: Some(normal) }
}

fn along(frame1: ConstraintFrame) -> AxisSettings {
    AxisSettings { frame1, frame2: None, limits: None, limits_spring: None, max_friction: 0.0, motor: None }
}

fn swing_twist(frame1: ConstraintFrame) -> SwingTwistSettings {
    SwingTwistSettings {
        frame1,
        frame2: None,
        normal_half_angle: 0.5,
        plane_half_angle: 0.25,
        twist: Limits { min: -0.5, max: 0.5 },
        is_pyramid: false,
        max_friction: 1.0,
        twist_motor: None,
        swing_motor: None,
    }
}

fn six_dof(frame1: ConstraintFrame) -> SixDofSettings {
    let limits = |max: f32| Some(Limits { min: -max, max });
    SixDofSettings {
        frame1,
        frame2: None,
        limits: vec![None, limits(0.0), limits(1.0), limits(0.5), limits(0.0), limits(0.5)],
        limit_springs: vec![],
        is_pyramid: false,
        max_friction: vec![],
        motors: vec![],
    }
}

fn path(z: f32) -> PathSettings {
    let point = |x, y| PathPoint { position: vec3(x, y, 0.0), tangent: vec3(3.0, 0.0, 0.0), normal: Y };
    PathSettings {
        points: vec![point(0.0, 0.0), point(3.0, 1.0), point(6.0, 0.0)],
        is_looping: false,
        position: vec3(0.0, 6.0, z),
        rotation: ONE,
        fraction: 0.0,
        rotation_type: PathRotation::FollowsPath,
        max_friction: 0.0,
        motor: None,
    }
}

fn pulley(z: f64) -> PulleySettings {
    PulleySettings {
        point1: point(0.0, 6.0, z),
        fixed_point1: point(0.0, 9.0, z),
        point2: point(2.0, 6.0, z),
        fixed_point2: point(2.0, 9.0, z),
        ratio: 2.0,
        limits: None,
    }
}

fn gear(axis2: Vec3, constraints: Option<[u64; 2]>) -> GearSettings {
    let [constraint1, constraint2] = [0, 1].map(|i| constraints.map(|ids| ids[i]));
    GearSettings { axis1: Z, axis2, ratio: 2.0, constraint1, constraint2 }
}

fn targets(states: &[MotorState]) -> MotorTargets {
    MotorTargets {
        states: states.to_vec(),
        position: Vec3::default(),
        rotation: ONE,
        velocity: X,
        angular_velocity: Vec3::default(),
    }
}

/// The scene `constraints` of `scene_hashes`: a constraint of each kind, in the order of [`ConstraintKind`], and its 2
/// bodies.
fn scene(num_threads: u32) -> (World, Vec<u64>, Vec<[u64; 2]>) {
    use MotorState::*;
    let world = world(num_threads);
    let floor = Shape::new_box(vec3(100.0, 1.0, 100.0), 0.05).unwrap();
    let floor = create(&world, floor, MotionType::Static, point(0.0, -1.0, 0.0));
    world.add_body(floor, false).unwrap();
    let rows: Vec<[u64; 2]> = (0..12)
        .map(|i| {
            let bodies = [0.0, 2.0].map(|x| add(&world, point(x, 6.0, 4.0 * f64::from(i))));
            world.set_velocity(bodies[0], vec3(1.0, 2.0, 3.0), Vec3::default()).unwrap();
            bodies
        })
        .collect();
    let both = |kind, row: usize| world.add_constraint(join(kind, Some(rows[row][0]), Some(rows[row][1]))).unwrap();
    let one = |kind, row: usize, i: usize| world.add_constraint(join(kind, None, Some(rows[row][i]))).unwrap();

    let distance = DistanceSettings {
        point1: point(0.0, 6.0, 8.0),
        point2: point(2.0, 6.0, 8.0),
        limits: Some(Limits { min: 1.0, max: 1.5 }),
        limits_spring: Some(Spring { mode: SpringMode::Frequency, stiffness: 2.0, damping: 0.5 }),
    };
    let cone = ConeSettings { frame1: frame(point(0.0, 7.0, 12.0), Y, X), frame2: None, half_angle: 0.5 };
    let force = Some(Limits { min: -10_000.0, max: 10_000.0 });
    let motor = Some(MotorSettings { spring: None, force });
    let strong_hinge = AxisSettings { motor, ..along(frame(point(0.0, 6.5, 16.0), Z, Y)) };
    let limited = Some(Limits { min: -1.0, max: 2.0 });
    let limited = AxisSettings { limits: limited, ..along(frame(point(0.0, 6.0, 20.0), X, Y)) };
    let mut ids = vec![
        both(Fixed(FixedSettings { frame1: None, frame2: None }), 0),
        both(Point(PointSettings { point1: point(1.0, 6.0, 4.0), point2: None }), 1),
        both(Distance(distance), 2),
        one(Cone(cone), 3, 0),
        one(Hinge(strong_hinge), 4, 0),
        one(Slider(limited), 5, 0),
        one(SwingTwist(swing_twist(frame(point(0.0, 7.0, 24.0), Y, X))), 6, 0),
        one(SixDof(six_dof(frame(point(0.0, 6.0, 28.0), X, Y))), 7, 0),
        one(Path(path(32.0)), 8, 0),
        both(Pulley(pulley(36.0)), 9),
    ];
    world.set_motor(ids[4], Velocity, 0.0, 2.0).unwrap();
    world.set_motor(ids[5], Position, 1.5, 0.0).unwrap();
    world.set_motors(ids[6], MotorTargets { velocity: Vec3::default(), ..targets(&[Off, Position]) }).unwrap();
    world.set_motors(ids[7], targets(&[Velocity, Off, Off, Off, Off, Off])).unwrap();
    world.set_motor(ids[8], Velocity, 0.0, 1.0).unwrap();

    let hinges = [0, 1].map(|i| one(Hinge(along(frame(point(2.0 * i as f64, 6.0, 40.0), Z, Y))), 10, i));
    world.set_motor(hinges[0], Velocity, 0.0, 2.0).unwrap();
    ids.push(both(Gear(gear(Z, Some(hinges))), 10));
    let wheel = one(Hinge(along(frame(point(0.0, 6.0, 44.0), Z, Y))), 11, 0);
    world.set_motor(wheel, Velocity, 0.0, 1.0).unwrap();
    let rail = one(Slider(along(frame(point(2.0, 6.0, 44.0), X, Y))), 11, 1);
    ids.push(both(RackAndPinion(gear(X, Some([wheel, rail]))), 11));
    (world, ids, rows)
}

fn run(world: &World, num_steps: usize) {
    for _ in 0..num_steps {
        world.step(1.0 / 60.0, 1).unwrap();
    }
}

#[test]
fn same_hash_as_the_engine() {
    let (name, expected) = scene_hashes::hashes(1)[2];
    assert_eq!(name, "constraints");
    for num_threads in [1, 4] {
        let (world, _, _) = scene(num_threads);
        world.optimize_broad_phase().unwrap();
        run(&world, 600);
        assert_eq!(world.state_hash(), Ok(expected));
    }
}

#[test]
fn states() {
    let (world, ids, rows) = scene(1);
    run(&world, 60);
    let state = |i: usize| world.constraint_state(ids[i]).unwrap();
    let is_near = |value: f32, expected: f32| (value - expected).abs() < 0.05;
    for (i, &id) in ids.iter().enumerate() {
        let state = world.constraint_state(id).unwrap();
        assert!(state.is_enabled && !state.is_paused);
        // The two bodies of the fixed and the point constraint fall together
        let holds = state.linear_impulse != Vec3::default() || state.angular_impulse != Vec3::default();
        assert!(holds || i < 2, "{i}: {state:?}");
    }
    assert!((1.0..1.6).contains(&state(2).value));
    let speed = world.body_state(rows[4][0]).unwrap().angular_velocity.z;
    assert!(is_near(speed, 2.0) && state(4).motor_angular_impulse.x != 0.0, "{speed}");
    assert!(is_near(state(5).value, 1.5), "{:?}", state(5));
    assert!(is_near(state(7).position.x, 1.0), "{:?}", state(7));
    assert!((0.1..1.0).contains(&state(8).value), "{:?}", state(8));
    let turns = [0, 1].map(|i| world.body_state(rows[10][i]).unwrap().angular_velocity.z);
    assert!(is_near(turns[0], 2.0) && is_near(turns[1], -1.0), "{turns:?}");
    assert!(is_near(world.body_state(rows[11][1]).unwrap().linear_velocity.x, 0.5));

    // The body falls when its constraint is off, and hangs when it is on again
    let height = || world.body_state(rows[4][0]).unwrap().position.y as f32;
    let old = height();
    world.set_constraint_enabled(ids[4], false).unwrap();
    assert!(!state(4).is_enabled);
    run(&world, 30);
    assert!(height() < old - 0.3);
    world.set_constraint_enabled(ids[4], true).unwrap();
    run(&world, 60);
    assert!((height() - 6.5).abs() < 0.6);

    // New limits, a motor that is off, and friction
    world.set_motor(ids[5], MotorState::Off, 0.0, 0.0).unwrap();
    world.set_limits(ids[5], Some(Limits { min: 0.0, max: 0.5 }), 0).unwrap();
    world.set_max_friction(ids[5], 1.0e6, 0).unwrap();
    world.activate_body(rows[5][0]).unwrap();
    run(&world, 120);
    assert!(is_near(state(5).value, 0.5), "{:?}", state(5));

    // A hinge is locked with 0 and 0
    world.set_limits(ids[4], Some(Limits { min: 0.0, max: 0.0 }), 0).unwrap();
    run(&world, 120);
    assert!(is_near(state(4).value, 0.0), "{:?}", state(4));
}

/// A box of 1 m at (0, 6, 0) without gravity.
fn floating_box() -> (World, u64) {
    let world = world(1);
    world.set_gravity(Vec3::default()).unwrap();
    let id =
        create(&world, Shape::new_box(vec3(0.5, 0.5, 0.5), 0.05).unwrap(), MotionType::Dynamic, point(0.0, 6.0, 0.0));
    world.add_body(id, true).unwrap();
    (world, id)
}

/// A body that cannot turn, one that turns around Z as in a 2D game, and one that turns around X and Z.
#[test]
fn locked_turns() {
    let world = world(1);
    let add = |turn_x, turn_z| {
        let freedom = Freedom { turn_x, turn_y: false, turn_z, ..Freedom::default() };
        let position = point(0.0, 6.0, 0.0);
        let id =
            world.create_body(BodySettings { freedom, ..body(small_box(), MotionType::Dynamic, position) }).unwrap();
        world.add_body(id, true).unwrap();
        id
    };
    let frame1 = |axis, normal| frame(point(0.5, 6.0, 0.0), axis, normal);
    let tilted = frame1(vec3(0.0, 0.6, 0.8), X);
    // 0.5° from Z
    let almost = Hinge(along(frame1(vec3(0.0, 0.0087262, 0.9999619), X)));
    let fixed = Fixed(FixedSettings { frame1: Some(frame1(X, Y)), frame2: None });
    let ball = Point(PointSettings { point1: point(0.5, 6.0, 0.0), point2: None });
    let [hinge, slider, tilted] = [Hinge(along(frame1(Z, X))), Slider(along(frame1(X, Y))), Hinge(along(tilted))];
    let around = Path(PathSettings { rotation_type: PathRotation::AroundBinormal, ..path(0.0) });
    let cases = [
        ((false, false), vec![ball.clone(), fixed.clone(), slider.clone(), hinge.clone(), tilted.clone()], vec![]),
        (
            (false, true),
            vec![ball.clone(), hinge.clone(), fixed.clone(), slider.clone()],
            vec![tilted.clone(), almost.clone(), around.clone()],
        ),
        ((true, true), vec![ball, fixed, slider], vec![hinge, tilted, almost, around]),
    ];
    for ((turn_x, turn_z), allowed, refused) in cases {
        let body = add(turn_x, turn_z);
        for kind in refused {
            let result = world.add_constraint(join(kind.clone(), None, Some(body)));
            assert!(matches!(result, Err(JoltError::InvalidArgument { .. })), "{kind:?}: {result:?}");
        }
        for kind in allowed {
            world.set_position_and_rotation(body, point(0.0, 6.0, 0.0), ONE, true).unwrap();
            world.set_velocity(body, Vec3::default(), Vec3::default()).unwrap();
            let id = world.add_constraint(join(kind.clone(), None, Some(body))).unwrap();
            let mut is_turned = false;
            for step in 0..120 {
                run(&world, 1);
                let BodyState { position: p, rotation: q, .. } = world.body_state(body).unwrap();
                // Where the point of the body is that began at (0.5, 6, 0). The slider holds only Y and Z
                let x = if matches!(kind, Slider(_)) {
                    0.5
                } else {
                    p.x + 0.5 * f64::from(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                };
                let y = p.y + f64::from(q.x * q.y + q.w * q.z);
                let z = p.z + f64::from(q.x * q.z - q.w * q.y);
                let is_held = [x - 0.5, y - 6.0, z].iter().all(|error| error.abs() < 0.02);
                is_turned |= q.z.abs() > 0.3;
                assert!(is_held, "{kind:?}, step {step}: {p:?} {q:?}");
            }
            let can_turn = turn_z && !matches!(kind, Fixed(_) | Slider(_));
            assert_eq!(is_turned, can_turn, "{kind:?}: the weight of the body turns it");
            world.remove_constraint(id).unwrap();
        }
        world.remove_body(body).unwrap();
        world.destroy_body(body).unwrap();
    }
}

/// Two bodies of a 2D game, with the joints that also hold the rotation.
#[test]
fn joints_in_2d() {
    let freedom = Freedom { move_z: false, turn_x: false, turn_y: false, ..Freedom::default() };
    let zero = Some(Limits { min: 0.0, max: 0.0 });
    let frame1 = frame(point(0.0, 6.0, 0.0), vec3(0.6, 0.8, 0.0), Z);
    let kinds = [
        Fixed(FixedSettings { frame1: Some(frame1), frame2: None }),
        SixDof(SixDofSettings { limits: vec![zero; 6], ..six_dof(frame1) }),
        SixDof(SixDofSettings { limits: vec![None, zero, zero, zero, zero, zero], ..six_dof(frame1) }),
        Slider(along(frame1)),
    ];
    for (i, kind) in kinds.into_iter().enumerate() {
        let world = world(1);
        let [body1, body2] = [-1.0, 1.0].map(|x| {
            let settings = body(small_box(), MotionType::Dynamic, point(x, 6.0, 0.0));
            let settings = BodySettings { freedom, gravity_factor: 0.0, angular_damping: 0.0, ..settings };
            let id = world.create_body(settings).unwrap();
            world.add_body(id, true).unwrap();
            id
        });
        world.add_constraint(join(kind, Some(body1), Some(body2))).unwrap();
        world.set_velocity(body1, vec3(0.2, -0.3, 0.0), vec3(0.0, 0.0, 2.0)).unwrap();
        for step in 0..60 {
            run(&world, 1);
            let [a, b] = [body1, body2].map(|id| world.body_state(id).unwrap());
            assert!((a.rotation.z * b.rotation.w - a.rotation.w * b.rotation.z).abs() < 0.01, "{i} {step}");
            // The axis in the world, and how far body 2 is from its place beside it
            let (sin, cos) = (2.0 * a.rotation.z * a.rotation.w, 1.0 - 2.0 * a.rotation.z * a.rotation.z);
            let [x, y] = [(b.position.x - a.position.x) as f32, (b.position.y - a.position.y) as f32];
            let [x, y] = [x * cos + y * sin - 2.0, y * cos - x * sin];
            assert!((0.6 * y - 0.8 * x).abs() < 0.02, "{i} {step}: {x} {y}");
            assert!(i > 1 || (0.6 * x + 0.8 * y).abs() < 0.02, "{i} {step}: {x} {y}");
        }
        assert!(world.body_state(body2).unwrap().angular_velocity.z > 0.1, "{i}: they turn together");
    }
}

/// The normal angle limits the swing around the plane axis (X), and the plane angle that around the third axis (Z).
#[test]
fn swing_around_each_axis() {
    for (axis, normal_half_angle, plane_half_angle) in [(X, 0.25, 1.0), (Z, 1.0, 0.25)] {
        for is_changed_later in [false, true] {
            let (world, body) = floating_box();
            let mut settings = swing_twist(frame(point(0.0, 6.0, 0.0), Y, X));
            if !is_changed_later {
                (settings.normal_half_angle, settings.plane_half_angle) = (normal_half_angle, plane_half_angle);
            }
            settings.max_friction = 0.0;
            let id = world.add_constraint(join(SwingTwist(settings), None, Some(body))).unwrap();
            if is_changed_later {
                for (index, max) in [(1, normal_half_angle), (2, plane_half_angle)] {
                    world.set_limits(id, Some(Limits { min: -max, max }), index).unwrap();
                }
            }
            // The other axis has a limit of 1, so this one stops first
            let mut largest = 0.0_f32;
            for _ in 0..60 {
                world.set_velocity(body, Vec3::default(), vec3(2.0 * axis.x, 0.0, 2.0 * axis.z)).unwrap();
                run(&world, 1);
                let q = world.body_state(body).unwrap().rotation;
                // 2 times the sine of the half angle
                let angle = 2.0 * (q.x * q.x + q.z * q.z).sqrt();
                largest = if angle > largest { angle } else { largest };
            }
            assert!((0.2..0.35).contains(&largest), "{axis:?} {is_changed_later}: {largest}");
        }
    }
}

#[test]
fn a_constraint_pauses_and_holds_again() {
    let (world, body) = floating_box();
    let settings = PointSettings { point1: point(0.0, 6.0, 0.0), point2: None };
    let id = world.add_constraint(join(Point(settings), None, Some(body))).unwrap();
    let push_to = |x| {
        world.set_position_and_rotation(body, point(x, 6.0, 0.0), ONE, true).unwrap();
        for _ in 0..30 {
            world.set_velocity(body, vec3(0.0, 5.0, 0.0), Vec3::default()).unwrap();
            run(&world, 1);
        }
        let (body, state) = (world.body_state(body).unwrap(), world.constraint_state(id).unwrap());
        assert!(state.is_enabled);
        (state.is_paused, body.position.y > 7.0)
    };
    assert_eq!([0.0, 2.0e5, 0.0].map(push_to), [(false, false), (true, true), (false, false)]);
    world.set_position_and_rotation(body, point(2.0e5, 6.0, 0.0), ONE, true).unwrap();
    run(&world, 1);
    world.set_constraint_enabled(id, false).unwrap();
    let state = world.constraint_state(id).unwrap();
    assert!(!state.is_enabled && !state.is_paused);
}

/// Bodies that hang on a point, turned to where the direction of the correction is not defined.
#[test]
fn the_worst_rotation() {
    let half = std::f32::consts::FRAC_1_SQRT_2;
    let quarter_turn = Quat { x: 0.0, y: half, z: 0.0, w: half };
    let half_turn = Quat { x: 0.0, y: 1.0, z: 0.0, w: 0.0 };
    let frame1 = frame(point(0.0, 7.0, 0.0), X, Y);
    let cone = |half_angle| Cone(ConeSettings { frame1, frame2: None, half_angle });
    let (pi, limits) = (std::f32::consts::PI, Limits { min: -3.0, max: 3.0 });
    let free = SwingTwistSettings { normal_half_angle: pi, plane_half_angle: pi, ..swing_twist(frame1) };
    // The last number is the smallest cosine between X of the body and X of the world at the end
    for (kind, rotation, min_cos) in [
        (Hinge(along(frame1)), quarter_turn, 0.999),
        (Hinge(AxisSettings { limits: Some(limits), ..along(frame1) }), quarter_turn, 0.999),
        (cone(0.5), half_turn, 0.85),
        (cone(pi), half_turn, -1.0),
        (SwingTwist(free), half_turn, -1.0),
        (SwingTwist(swing_twist(frame1)), half_turn, 0.85),
    ] {
        let (world, body) = floating_box();
        world.set_gravity(vec3(0.0, -9.8, 0.0)).unwrap();
        let text = format!("{kind:?}");
        let id = world.add_constraint(join(kind, None, Some(body))).unwrap();
        world.set_position_and_rotation(body, point(0.0, 6.0, 0.0), rotation, true).unwrap();
        for step in 0..240 {
            run(&world, 1);
            let p = world.body_state(body).unwrap().position;
            let distance = (p.x * p.x + (p.y - 7.0) * (p.y - 7.0) + p.z * p.z).sqrt();
            // It turns by up to 150° in the first steps
            let max_error = if step < 60 { 0.5 } else { 0.05 };
            assert!((distance - 1.0).abs() < max_error, "{text}, step {step}: {p:?}");
            assert!(!world.constraint_state(id).unwrap().is_paused);
        }
        let q = world.body_state(body).unwrap().rotation;
        assert!(1.0 - 2.0 * (q.y * q.y + q.z * q.z) >= min_cos - 1.0e-5, "{text}: {q:?}");
    }
}

/// The listeners make a full step while all bodies sleep, but it changes nothing.
#[test]
fn same_hash_after_sleep() {
    let (world, _, rows) = scene(1);
    world.optimize_broad_phase().unwrap();
    run(&world, 100);
    let is_active = |id: &&u64| world.body_state(**id).unwrap().is_active;
    let bodies: Vec<_> = rows.as_flattened().iter().filter(is_active).collect();
    bodies.iter().for_each(|&&body| world.deactivate_body(body).unwrap());
    run(&world, 10);
    bodies.iter().for_each(|&&body| world.activate_body(body).unwrap());
    run(&world, 100);
    assert_eq!(world.state_hash(), Ok(scene_hashes::hash_after_sleep()));
}

/// One value on each side of the limits in the README.
#[test]
fn limits_of_the_bodies() {
    let world = world(1);
    let is_allowed = |half_extent: Vec3, arm: f64, is_slider: bool| {
        let shape = Shape::new_box(half_extent, 0.0).unwrap();
        let body = create(&world, shape, MotionType::Dynamic, RVec3::default());
        world.add_body(body, true).unwrap();
        let frame1 = frame(point(0.0, arm, 0.0), X, Y);
        let kind = if is_slider { Slider(along(frame1)) } else { Hinge(along(frame1)) };
        match world.add_constraint(join(kind, None, Some(body))) {
            Err(JoltError::InvalidArgument { text }) => {
                assert!(text.contains("README"), "{text}");
                false
            }
            result => result.is_ok(),
        }
    };
    let cube = |size: f32| vec3(0.5 * size, 0.5 * size, 0.5 * size);
    let rod = |length: f32| vec3(0.005, 0.5 * length, 0.005);
    assert_eq!([6.0, 7.0].map(|arm| is_allowed(cube(0.1), arm, false)), [true, false]);
    assert_eq!([0.6, 1.0].map(|length| is_allowed(rod(length), 0.0, true)), [true, false]);
    assert!(is_allowed(rod(1.0), 0.0, false));
    // The engine gives a cube below 1.86 mm the inertia of a sphere of 1 m, but not a needle
    assert!(is_allowed(cube(0.0015), 0.0, false) && is_allowed(cube(0.002), 0.0, false));
    assert!(!is_allowed(vec3(0.0005, 0.0015, 0.0005), 0.0, false));
}

/// Two hinges at two places, and many steps between two checks of the impulses.
#[test]
fn constraints_that_contradict_each_other() {
    let (world, body) = floating_box();
    for (y, axis, normal) in [(6.0, X, Y), (9.0, vec3(0.6, 0.8, 0.0), Z)] {
        let frame2 = Some(frame(point(0.0, 6.0, 0.0), X, Y));
        let hinge = AxisSettings { frame2, ..along(frame(point(0.0, y, 0.0), axis, normal)) };
        world.add_constraint(join(Hinge(hinge), None, Some(body))).unwrap();
    }
    for _ in 0..60 {
        world.step(1.0, 64).unwrap();
        let state = world.body_state(body).unwrap();
        assert!(state.position.y.is_finite() && state.rotation.w.is_finite(), "{state:?}");
    }
}

#[test]
fn wrong_ids_and_order() {
    use JoltError::NoSuchConstraint;
    let (world, ids, rows) = scene(1);
    let other = self::world(1);
    let id = ids[4];
    let is_invalid = |result: Result<(), JoltError>| assert!(matches!(result, Err(JoltError::InvalidArgument { .. })));
    // Another world, a body, a constraint that was never there
    for (world, id) in [(&other, id), (&world, rows[4][0]), (&world, id + 1000), (&world, u64::MAX), (&world, 0)] {
        assert_eq!(world.remove_constraint(id), Err(NoSuchConstraint));
        assert_eq!(world.set_constraint_enabled(id, true), Err(NoSuchConstraint));
        assert!(matches!(world.constraint_state(id), Err(NoSuchConstraint)));
        assert_eq!(world.set_motor(id, MotorState::Off, 0.0, 0.0), Err(NoSuchConstraint));
        assert_eq!(world.set_limits(id, None, 0), Err(NoSuchConstraint));
    }
    assert!(matches!(world.body_state(id), Err(JoltError::NoSuchBody)));
    let point = |body1, body2| join(Point(PointSettings { point1: point(0.0, 6.0, 0.0), point2: None }), body1, body2);
    assert_eq!(other.add_constraint(point(None, Some(rows[0][0]))), Err(JoltError::NoSuchBody));
    assert_eq!(world.add_constraint(point(None, Some(id))), Err(JoltError::NoSuchBody));

    // A body stays while a constraint uses it, also as body 2 of a hinge of a gear
    let hash = world.state_hash();
    for body in [rows[4][0], rows[0][1], rows[10][0]] {
        is_invalid(world.remove_body(body));
        is_invalid(world.destroy_body(body));
    }
    assert_eq!(world.state_hash(), hash);
    let body = rows[4][0];
    world.set_constraint_enabled(id, false).unwrap();
    world.remove_body(body).unwrap();
    is_invalid(world.destroy_body(body));
    is_invalid(world.set_constraint_enabled(id, true));
    is_invalid(world.add_constraint(point(None, Some(body))).map(|_| ()));
    let off = world.add_constraint(ConstraintSettings { is_enabled: false, ..point(None, Some(body)) }).unwrap();
    assert!(off > id);
    run(&world, 2);
    world.remove_constraint(id).unwrap();
    assert_eq!(world.remove_constraint(id), Err(NoSuchConstraint));
    is_invalid(world.destroy_body(body));
    world.remove_constraint(off).unwrap();
    world.destroy_body(body).unwrap();
    assert_eq!(world.add_constraint(point(None, Some(body))), Err(JoltError::NoSuchBody));
    run(&world, 2);

    // The bodies of a constraint
    let still = create(&world, small_box(), MotionType::Static, RVec3::default());
    world.add_body(still, false).unwrap();
    let body = Some(rows[0][0]);
    for (body1, body2) in [(None, None), (body, body), (None, Some(still)), (Some(still), None)] {
        is_invalid(world.add_constraint(point(body1, body2)).map(|_| ()));
    }
    // A gear between a hinge and a slider, with one ID, with a hinge of another body, or with a body that does not move
    let [a, b] = [0, 1].map(|i| {
        let settings = along(frame(self::point(2.0 * i as f64, 6.0, 0.0), Z, Y));
        world.add_constraint(join(Hinge(settings), None, Some(rows[0][i]))).unwrap()
    });
    let join_gear = |settings, body2| world.add_constraint(join(Gear(settings), body, body2)).map(|_| ());
    let second = Some(rows[0][1]);
    is_invalid(join_gear(gear(Z, Some([a, ids[5]])), second));
    is_invalid(join_gear(gear(Z, Some([b, a])), second));
    is_invalid(join_gear(GearSettings { constraint2: None, ..gear(Z, Some([a, b])) }, second));
    is_invalid(join_gear(gear(Z, None), None));
    assert_eq!(join_gear(gear(Z, Some([a, u64::MAX])), second), Err(NoSuchConstraint));
    join_gear(gear(Z, Some([a, b])), second).unwrap();
    // The gear has its own copy of the hinges
    world.remove_constraint(a).unwrap();
    run(&world, 2);
}

#[test]
fn wrong_numbers_and_kinds() {
    let (world, ids, rows) = scene(1);
    let hash = world.state_hash();
    let is_invalid = |result: Result<(), JoltError>| {
        assert!(matches!(result, Err(JoltError::InvalidArgument { .. })), "{result:?}");
    };
    let refuse_for = |part: &str, settings: ConstraintSettings| {
        let name = format!("{settings:?}");
        match world.add_constraint(settings) {
            Err(JoltError::InvalidArgument { text }) => assert!(text.contains(part), "{name}: {text}"),
            result => panic!("{name}: {result:?}"),
        }
    };
    let pair = |kind| join(kind, Some(rows[0][0]), Some(rows[0][1]));
    let refuse = |kind| refuse_for("", pair(kind));
    let center = point(1.0, 6.0, 0.0);
    let good = frame(center, X, Y);
    let bad_frames = [
        frame(point(f64::NAN, 0.0, 0.0), X, Y),
        frame(point(1.0e13, 0.0, 0.0), X, Y),
        // 10 km from the boxes, and across the axis for the slider
        frame(point(1.0, 1.0e4, 0.0), X, Y),
        frame(center, vec3(2.0, 0.0, 0.0), Y),
        frame(center, Vec3::default(), Y),
        frame(center, X, X),
        frame(center, X, vec3(f32::INFINITY, 0.0, 0.0)),
    ];
    for frame1 in bad_frames {
        refuse(Fixed(FixedSettings { frame1: Some(frame1), frame2: None }));
        refuse(Hinge(along(frame1)));
        refuse(Slider(AxisSettings { frame2: Some(frame1), ..along(good) }));
        refuse(SwingTwist(swing_twist(frame1)));
        let limits = vec![Some(Limits { min: 0.0, max: 0.0 }); 6];
        refuse(SixDof(SixDofSettings { limits, ..six_dof(frame1) }));
    }
    let point1 = RVec3::default();
    for kind in [
        Point(PointSettings { point1, point2: None }),
        Hinge(along(good)),
        SwingTwist(swing_twist(good)),
        Fixed(FixedSettings { frame1: Some(good), frame2: None }),
    ] {
        refuse_for("is_local", ConstraintSettings { is_local: true, ..pair(kind) });
    }
    refuse_for("README", pair(Point(PointSettings { point1: point(1.0e4, 6.0, 0.0), point2: None })));
    refuse_for("not 1", pair(Hinge(along(frame(center, vec3(2.0, 0.0, 0.0), Y)))));
    refuse_for("perpendicular", pair(Hinge(along(frame(center, X, X)))));
    let limits = |min, max| Some(Limits { min, max });
    let bad_limits = [(1.0, 2.0), (-2.0, -1.0), (0.0, f32::NAN), (-1.0e7, 1.0), (0.0, 0.0), (0.5, -0.5)];
    for (min, max) in bad_limits {
        refuse(Hinge(AxisSettings { limits: limits(min, max), ..along(good) }));
        refuse(Slider(AxisSettings { limits: limits(min, max), ..along(good) }));
    }
    for angle in [-0.1, 3.2, f32::NAN] {
        refuse(Cone(ConeSettings { frame1: good, frame2: None, half_angle: angle }));
        refuse(SwingTwist(SwingTwistSettings { plane_half_angle: angle, ..swing_twist(good) }));
        refuse(SwingTwist(SwingTwistSettings { twist: Limits { min: -4.0, max: angle }, ..swing_twist(good) }));
    }
    for (stiffness, damping) in [(-1.0, 0.0), (f32::NAN, 0.0), (1.0e4, 1.0), (1.0, f32::INFINITY), (1.0e-9, 1.0)] {
        let spring = Some(Spring { mode: SpringMode::Frequency, stiffness, damping });
        refuse(Slider(AxisSettings { limits_spring: spring, ..along(good) }));
        refuse(Slider(AxisSettings { motor: Some(MotorSettings { spring, force: None }), ..along(good) }));
        is_invalid(world.set_limits_spring(ids[5], spring, 0));
        is_invalid(world.set_motor_settings(ids[5], MotorSettings { spring, force: None }, 0));
    }
    for max_friction in [-1.0, f32::NAN, f32::INFINITY] {
        refuse(Slider(AxisSettings { max_friction, ..along(good) }));
        is_invalid(world.set_max_friction(ids[5], max_friction, 0));
    }
    for ratio in [0.0, f32::NAN, 1.0e6] {
        refuse(Gear(GearSettings { ratio, ..gear(Z, None) }));
        refuse(Pulley(PulleySettings { ratio, ..pulley(0.0) }));
    }
    let perpendicular = Some(frame(center, Z, Y));
    refuse_for("perpendicular", pair(Hinge(AxisSettings { frame2: perpendicular, ..along(good) })));
    refuse_for("0 is not inside", pair(Hinge(AxisSettings { limits: limits(1.0, 2.0), ..along(good) })));
    refuse_for("fixed constraint", pair(Slider(AxisSettings { limits: limits(0.0, 0.0), ..along(good) })));
    refuse_for("6 limits", pair(SixDof(SixDofSettings { limits: vec![None; 5], ..six_dof(good) })));
    refuse(SixDof(SixDofSettings { max_friction: vec![0.0], ..six_dof(good) }));
    let mut lopsided = six_dof(good);
    lopsided.limits[5] = limits(0.0, 0.5);
    refuse(SixDof(lopsided.clone()));
    let pyramid = SixDof(SixDofSettings { is_pyramid: true, ..lopsided });
    let id = world.add_constraint(join(pyramid, Some(rows[0][0]), Some(rows[0][1]))).unwrap();
    world.remove_constraint(id).unwrap();

    // A path with one point, that turns back, that stands still, and with a normal along it
    let good = path(0.0);
    let mut bad_paths = vec![good.points[..1].to_vec()];
    for (position, tangent, normal) in
        [(vec3(-3.0, 0.0, 0.0), X, Y), (Vec3::default(), Vec3::default(), Y), (vec3(3.0, 0.0, 0.0), X, X)]
    {
        bad_paths.push(vec![good.points[0], PathPoint { position, tangent, normal }]);
    }
    for points in bad_paths {
        refuse_for("path", pair(Path(PathSettings { points, ..good.clone() })));
    }
    refuse(Path(PathSettings { fraction: 2.5, ..good.clone() }));
    refuse(Path(PathSettings { is_looping: true, ..good }));

    // Functions for other kinds, wrong indices and lists
    let state = MotorState::Velocity;
    for (i, &id) in ids.iter().enumerate() {
        if ![4, 5, 8].contains(&i) {
            is_invalid(world.set_motor(id, state, 0.0, 0.0));
        }
        if ![6, 7].contains(&i) {
            is_invalid(world.set_motors(id, targets(&[state; 2])));
            is_invalid(world.set_limits(id, limits(0.0, 1.0), 1));
        }
        is_invalid(world.set_max_friction(id, 1.0, 6));
    }
    is_invalid(world.set_motors(ids[7], targets(&[state; 2])));
    is_invalid(world.set_limits_spring(ids[7], None, 3));
    is_invalid(world.set_motor_settings(ids[6], MotorSettings { spring: None, force: None }, 2));
    is_invalid(world.set_motor(ids[4], state, 4.0, 0.0));
    is_invalid(world.set_motor(ids[4], state, 0.0, 1.0e6));
    is_invalid(world.set_limits(ids[2], None, 0));
    is_invalid(world.set_limits(ids[3], limits(-0.5, 1.0), 0));
    assert_eq!(world.state_hash(), hash, "an error changed something");
}

/// Values at the limits, and bodies far from each other. Nothing can become infinite.
#[test]
fn corners() {
    let limits = |max: f32| Some(Limits { min: -max, max });
    for size in [1.0e-4, 0.01, 1.0, 50.0_f32] {
        for step in [1.0e-6, 1.0 / 60.0, 1.0] {
            let world = world(1);
            let mut num_accepted = 0;
            let arm = if size < 5.0 { f64::from(size) * 100.0 } else { 500.0 };
            for i in 0..12 {
                let z = 1.0e3 * f64::from(i);
                let bodies = [0.0, 1.0].map(|x| {
                    let shape = Shape::new_box(vec3(size, size, size), 0.0).unwrap();
                    let id = create(&world, shape, MotionType::Dynamic, point(3.0 * x * f64::from(size), 0.0, z));
                    world.add_body(id, true).unwrap();
                    world.set_velocity(id, vec3(500.0, -500.0, 0.0), vec3(0.0, 47.0, 0.0)).unwrap();
                    id
                });
                let frame1 = frame(point(0.0, arm, z), X, Y);
                let spring = Some(Spring { mode: SpringMode::Stiffness, stiffness: 1.0e12, damping: 0.01 });
                let motor = Some(MotorSettings { spring, force: limits(f32::MAX) });
                let axis = |max| AxisSettings {
                    limits: limits(max),
                    limits_spring: spring,
                    max_friction: f32::MAX,
                    motor,
                    ..along(frame1)
                };
                let kind = match i {
                    0 => Fixed(FixedSettings { frame1: Some(frame1), frame2: None }),
                    1 => Point(PointSettings { point1: frame1.point, point2: None }),
                    2 => Distance(DistanceSettings {
                        point1: frame1.point,
                        point2: point(0.0, 0.0, z),
                        limits: Some(Limits { min: 0.0, max: 0.0 }),
                        limits_spring: spring,
                    }),
                    3 => Cone(ConeSettings { frame1, frame2: None, half_angle: 0.0 }),
                    4 => Hinge(axis(1.0)),
                    5 => Slider(axis(1.0)),
                    6 => SwingTwist(SwingTwistSettings {
                        max_friction: f32::MAX,
                        twist_motor: motor,
                        swing_motor: motor,
                        ..swing_twist(frame1)
                    }),
                    7 => SixDof(SixDofSettings { max_friction: vec![f32::MAX; 6], ..six_dof(frame1) }),
                    8 => Path(PathSettings {
                        max_friction: f32::MAX,
                        motor,
                        position: vec3(0.0, arm as f32, 0.0),
                        ..path(0.0)
                    }),
                    9 => {
                        Pulley(PulleySettings { point1: frame1.point, point2: frame1.point, ratio: 100.0, ..pulley(z) })
                    }
                    10 => Gear(GearSettings { ratio: 1.0e3, ..gear(Z, None) }),
                    _ => RackAndPinion(GearSettings { ratio: 1.0e-3, ..gear(X, None) }),
                };
                if let Ok(id) = world.add_constraint(join(kind, Some(bodies[0]), Some(bodies[1]))) {
                    num_accepted += 1;
                    _ = world.set_motor(id, MotorState::PositionAndVelocity, 0.0, 1.0e5);
                }
                for j in 0..10 {
                    // Far apart, and back
                    let x = if j % 5 == 2 { 1.0e12 } else { 0.0 };
                    world.set_position_and_rotation(bodies[0], point(x, 0.0, z), ONE, true).unwrap();
                    _ = world.step(step, 1);
                    for id in bodies {
                        let s = world.body_state(id).unwrap();
                        let (p, q, v, w) = (s.position, s.rotation, s.linear_velocity, s.angular_velocity);
                        let is_finite =
                            [q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z].iter().all(|x| x.is_finite());
                        assert!(is_finite && [p.x, p.y, p.z].iter().all(|x| x.is_finite()), "{i} {size} {step} {s:?}");
                    }
                }
            }
            // A slider and a path refuse so light a body 1
            assert_eq!(num_accepted, if size < 0.001 { 10 } else { 12 }, "{size}");
        }
    }
}

/// Uses a constraint in a step.
struct Listener {
    world: Weak<World>,
    constraint: u64,
    results: Mutex<Vec<Result<(), JoltError>>>,
}

impl ContactListener for Listener {
    fn validate(&self, _: Contact) -> Result<bool, JoltError> {
        let (world, id) = (self.world.upgrade().ok_or(JoltError::Busy)?, self.constraint);
        *self.results.lock().unwrap() = vec![
            world.constraint_state(id).map(|_| ()),
            world.remove_constraint(id),
            world.set_constraint_enabled(id, false),
            world.set_motor(id, MotorState::Off, 0.0, 0.0),
            world.set_limits(id, None, 0),
        ];
        Ok(true)
    }

    fn adjust(&self, _: Contact, settings: ContactSettings) -> Result<ContactSettings, JoltError> {
        Ok(settings)
    }
}

#[test]
fn busy_in_a_listener() {
    let (world, ids, _) = scene(4);
    let world = Arc::new(world);
    let listener = Arc::new(Listener { world: Arc::downgrade(&world), constraint: ids[4], results: Mutex::default() });
    world.set_contact_listener(Some(listener.clone()), vec![1]).unwrap();
    // The first bodies fall on the floor
    run(&world, 120);
    assert_eq!(*listener.results.lock().unwrap(), vec![Err(JoltError::Busy); 5]);
}

/// Other threads change constraints while steps run.
#[test]
fn many_threads() {
    let (world, ids, rows) = scene(4);
    std::thread::scope(|s| {
        s.spawn(|| run(&world, 200));
        s.spawn(|| run(&world, 200));
        for i in [0, 2, 9] {
            let (world, id, body) = (&world, ids[i], rows[i][0]);
            s.spawn(move || {
                for j in 0..200 {
                    world.set_constraint_enabled(id, j % 2 == 0).unwrap();
                    world.constraint_state(id).unwrap();
                    let point = PointSettings { point1: point(0.0, 6.0, 4.0 * i as f64), point2: None };
                    let new = world.add_constraint(join(Point(point), None, Some(body))).unwrap();
                    assert!(world.remove_body(body).is_err());
                    world.remove_constraint(new).unwrap();
                }
            });
        }
    });
    assert!(ids.iter().all(|&id| !world.constraint_state(id).unwrap().is_paused));
}
