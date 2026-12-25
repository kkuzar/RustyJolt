// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Vehicles: the same scene as in the engine, wrong input, and what they report.

mod common;
#[path = "../examples/scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use common::*;
use rustyjolt_ffi::*;
use std::sync::Arc;

fn curve(points: [(f32, f32); 3]) -> Vec<CurvePoint> {
    points.map(|(x, y)| CurvePoint { x, y }).into()
}

fn wheel(x: f32, z: f32, max_steer_angle: f32) -> WheelSettings {
    WheelSettings {
        position: vec3(x, -0.125, z),
        suspension_direction: (max_steer_angle > 0.0).then_some(vec3(0.0, -0.96, 0.28)),
        suspension_min_length: 0.25,
        suspension_max_length: 0.55,
        suspension_spring: Some(Spring { mode: SpringMode::Frequency, stiffness: 2.0, damping: 0.7 }),
        radius: 0.35,
        width: 0.15,
        max_steer_angle,
        inertia: 1.1,
        angular_damping: 0.3,
        max_brake_torque: 1000.0,
        max_hand_brake_torque: if max_steer_angle > 0.0 { 0.0 } else { 5000.0 },
        longitudinal_friction: curve([(0.0, 0.0), (0.1, 1.4), (0.3, 1.1)]),
        lateral_friction: curve([(0.0, 0.0), (4.0, 1.3), (25.0, 1.0)]),
    }
}

fn differential(left_wheel: Option<u32>, right_wheel: Option<u32>, engine_torque_ratio: f32) -> Differential {
    Differential {
        left_wheel,
        right_wheel,
        ratio: 3.2,
        left_right_split: 0.4,
        limited_slip_ratio: 1.05,
        engine_torque_ratio,
    }
}

fn engine(max_torque: f32, max_rpm: f32) -> Option<EngineSettings> {
    let torque_curve = curve([(0.0, 0.7), (0.6, 1.0), (1.0, 0.9)]);
    Some(EngineSettings { max_torque, min_rpm: 900.0, max_rpm, torque_curve, inertia: 0.6, angular_damping: 0.3 })
}

fn transmission(shift_up_rpm: f32) -> Option<TransmissionSettings> {
    Some(TransmissionSettings {
        is_manual: false,
        gear_ratios: vec![2.5, 1.6, 1.1, 0.8],
        reverse_gear_ratios: vec![-2.8, -1.5],
        switch_time: 0.4,
        clutch_release_time: 0.25,
        switch_latency: 0.6,
        shift_up_rpm,
        shift_down_rpm: 1800.0,
        clutch_strength: 12.0,
    })
}

fn drive(differentials: Vec<Differential>) -> WheelDrive {
    WheelDrive {
        differentials,
        limited_slip_ratio: 1.02,
        engine: engine(450.0, 5500.0),
        transmission: transmission(3000.0),
        lean: None,
    }
}

fn vehicle(body: u64, wheels: Vec<WheelSettings>, drive: VehicleDrive, wheel_test: WheelTest) -> VehicleSettings {
    VehicleSettings { body, wheels, drive, wheel_test, anti_roll_bars: vec![], max_tilt: None }
}

fn car(body: u64) -> VehicleSettings {
    let drive = drive(vec![differential(Some(0), Some(1), 0.375), differential(Some(2), Some(3), 0.625)]);
    let wheels = [(1.0, 1.5, 0.5), (-1.0, 1.5, 0.5), (1.0, -1.5, 0.0), (-1.0, -1.5, 0.0)];
    let wheels = wheels.map(|(x, z, max_steer_angle)| wheel(x, z, max_steer_angle)).into();
    VehicleSettings {
        anti_roll_bars: vec![AntiRollBar { left_wheel: 0, right_wheel: 1, stiffness: 1500.0 }],
        max_tilt: Some(0.00390625),
        ..vehicle(body, wheels, VehicleDrive::Wheels(drive), WheelTest::Cylinder)
    }
}

fn motorcycle(body: u64) -> VehicleSettings {
    let lean = Some(LeanSettings { max_angle: 0.125, stiffness: 4500.0, damping: 220.0, smoothing: 0.7 });
    let drive = WheelDrive { lean, ..drive(vec![differential(None, Some(1), 1.0)]) };
    let wheels = vec![wheel(0.0, 0.75, 0.5), wheel(0.0, -0.75, 0.0)];
    vehicle(body, wheels, VehicleDrive::Wheels(drive), WheelTest::Sphere { radius: 0.05 })
}

fn track(first: u32) -> TrackSettings {
    TrackSettings {
        driven_wheel: first,
        wheels: (first..first + 4).collect(),
        inertia: 12.0,
        angular_damping: 0.6,
        max_brake_torque: 12000.0,
        ratio: 5.5,
        longitudinal_friction: 3.5,
        lateral_friction: 1.8,
    }
}

fn tank(body: u64) -> VehicleSettings {
    let wheels = [1.0, -1.0].into_iter().flat_map(|x| [1.5, 0.5, -0.5, -1.5].map(|z| wheel(x, z, 0.0)));
    let drive = TrackDrive {
        left: track(0),
        right: track(4),
        engine: engine(550.0, 4500.0),
        transmission: transmission(2500.0),
    };
    vehicle(body, wheels.collect(), VehicleDrive::Tracks(drive), WheelTest::Ray)
}

fn input(forward: f32, right: f32) -> DriverInput {
    DriverInput { forward, right, brake: 0.0, hand_brake: 0.0, left_track: 1.0, right_track: 1.0 }
}

fn add_body(world: &World, half_extent: Vec3, mass: f32, x: f64) -> u64 {
    let shape = Arc::new(Shape::new_box(half_extent, 0.05).unwrap());
    let shape = Arc::new(Shape::offset_center_of_mass(shape, vec3(0.0, -0.125, 0.0)).unwrap());
    let body = settings(shape, MotionType::Dynamic, point(x, 1.0, 0.0));
    let id = world.create_body(BodySettings { mass: Some(mass), ..body }).unwrap();
    world.add_body(id, true).unwrap();
    id
}

/// The scene `vehicles` of `scene_hashes.rs` without input: the bodies and the vehicles.
fn scene(num_threads: u32) -> (World, [u64; 3], [u64; 3]) {
    let world = world(num_threads);
    let floor = Shape::new_box(vec3(200.0, 1.0, 200.0), 0.05).unwrap();
    let floor = create(&world, floor, MotionType::Static, point(0.0, -1.0, 0.0));
    world.add_body(floor, false).unwrap();
    let large = vec3(0.75, 0.25, 2.0);
    let sizes = [(large, 1500.0, 0.0), (vec3(0.25, 0.3, 0.5), 240.0, 20.0), (large, 4000.0, -20.0)];
    let bodies = sizes.map(|(half_extent, mass, x)| add_body(&world, half_extent, mass, x));
    let settings = [car(bodies[0]), motorcycle(bodies[1]), tank(bodies[2])];
    let vehicles = settings.map(|settings| world.add_vehicle(settings).unwrap());
    (world, bodies, vehicles)
}

fn start(world: &World, [car, motorcycle, tank]: [u64; 3]) {
    world.set_driver_input(car, DriverInput { brake: 0.0625, hand_brake: 0.03125, ..input(1.0, 0.5) }).unwrap();
    world.set_driver_input(motorcycle, input(0.5, -0.25)).unwrap();
    world.set_driver_input(tank, DriverInput { right_track: 0.5, ..input(-1.0, 0.0) }).unwrap();
}

#[test]
fn same_hash_as_the_engine() {
    let (name, expected) = scene_hashes::hashes(1)[3];
    assert_eq!(name, "vehicles");
    for num_threads in [1, 4] {
        let (world, _, vehicles) = scene(num_threads);
        start(&world, vehicles);
        world.optimize_broad_phase().unwrap();
        run(&world, 600);
        assert_eq!(world.state_hash(), Ok(expected));
    }
}

#[test]
fn they_drive_and_stop() {
    let (world, bodies, vehicles) = scene(1);
    run(&world, 60);
    for (body, vehicle) in bodies.into_iter().zip(vehicles) {
        // Each stands on its wheels
        let state = world.vehicle_state(vehicle).unwrap();
        assert!(state.gear == 0 && state.engine_rpm > 400.0, "{state:?}");
        for wheel in &state.wheels {
            assert!((0.3..0.37).contains(&wheel.position.y) && wheel.contact_body.is_some(), "{wheel:?}");
            assert!((0.24..0.55).contains(&wheel.suspension_length));
        }
        // They wake up with the input
        world.deactivate_body(body).unwrap();
    }
    start(&world, vehicles);
    run(&world, 180);
    let speed = |id| {
        let v = world.body_state(id).unwrap().linear_velocity;
        (v.x * v.x + v.z * v.z).sqrt()
    };
    for (body, vehicle) in bodies.into_iter().zip(vehicles) {
        let state = world.vehicle_state(vehicle).unwrap();
        let forward = if vehicle == vehicles[2] { -1.0 } else { 1.0 };
        let is_driving = state.gear as f32 * forward > 0.0 && state.wheels[1].angular_velocity * forward > 1.0;
        assert!(speed(body) > 1.0 && is_driving, "{state:?}");
        assert!(world.body_state(body).unwrap().position.y > 0.4);
        world.set_driver_input(vehicle, DriverInput { brake: 1.0, ..input(0.0, 0.0) }).unwrap();
    }
    run(&world, 300);
    assert!(bodies.iter().all(|&body| speed(body) < 0.1));

    // Without its vehicle, or while that is off, a body falls on the floor
    world.remove_constraint(vehicles[0]).unwrap();
    world.set_constraint_enabled(vehicles[2], false).unwrap();
    for i in [0, 2] {
        world.activate_body(bodies[i]).unwrap();
    }
    run(&world, 60);
    for i in [0, 2] {
        assert!(world.body_state(bodies[i]).unwrap().position.y < 0.3);
    }
    assert_eq!(world.vehicle_state(vehicles[0]), Err(JoltError::NoSuchConstraint));
    // On and off, also twice
    for is_enabled in [false, true, true, false] {
        world.set_constraint_enabled(vehicles[2], is_enabled).unwrap();
        run(&world, 1);
    }
    world.remove_body(bodies[2]).unwrap();
    run(&world, 1);
    assert!(world.set_constraint_enabled(vehicles[2], true).is_err() && world.destroy_body(bodies[2]).is_err());
    world.remove_constraint(vehicles[2]).unwrap();
    world.destroy_body(bodies[2]).unwrap();
    run(&world, 1);
}

/// Wheels stand on the floor below a cloth.
#[test]
fn wheels_on_a_cloth() {
    let tests = [WheelTest::Ray, WheelTest::Sphere { radius: 0.05 }, WheelTest::Cylinder];
    for (mass, wheel_test) in [0.0, 0.01].into_iter().flat_map(|mass| tests.map(|test| (mass, test))) {
        let (world, [body, ..], [vehicle, ..]) = scene(1);
        world.remove_constraint(vehicle).unwrap();
        // 21 x 21 vertices, 1 m above the floor when they are pinned
        let place = |i: u32| 0.25 * f32::from(i as u8) - 2.5;
        let vertices = (0..441).flat_map(|i| [place(i % 21), 0.0, place(i / 21), mass]).flat_map(f32::to_le_bytes);
        let square = |i: u32| [i, i + 21, i + 22, i, i + 22, i + 1];
        let faces = (0..420).filter(|i| i % 21 < 20).flat_map(square).flat_map(u32::to_le_bytes);
        let constraints = FaceConstraints {
            compliance: 1.0e-5,
            shear_compliance: 1.0e-5,
            bend_type: BendType::None,
            bend_compliance: 0.0,
            long_range_attachment: LongRangeAttachment::None,
            long_range_factor: 1.0,
        };
        let (vertices, faces): (Vec<_>, Vec<_>) = (vertices.collect(), faces.collect());
        let shared = SoftBodySharedSettings::new(&vertices, &faces, &[], &[], Some(constraints)).unwrap();
        let y = if mass == 0.0 { 1.0 } else { 0.05 };
        let cloth = SoftBodySettings {
            shared: Arc::new(shared),
            object_layer: 1,
            position: point(0.0, y, 0.0),
            rotation: ONE,
            num_iterations: 5,
            linear_damping: 0.1,
            friction: 0.2,
            restitution: 0.0,
            gravity_factor: 1.0,
            pressure: 0.0,
            vertex_radius: 0.02,
            allow_sleeping: true,
            faces_double_sided: false,
            user_data: 0,
            collision_group: None,
        };
        let cloth = world.create_soft_body(cloth).unwrap();
        world.add_body(cloth, true).unwrap();
        world.set_position_and_rotation(body, point(0.0, y + 0.8, 0.0), ONE, true).unwrap();
        let result = world.add_vehicle(car(cloth));
        assert!(matches!(&result, Err(JoltError::InvalidArgument { text }) if text.contains("soft")), "{result:?}");
        let vehicle = world.add_vehicle(VehicleSettings { wheel_test, ..car(body) }).unwrap();
        for _ in 0..180 {
            run(&world, 1);
            let state = world.vehicle_state(vehicle).unwrap();
            assert!(state.wheels.iter().all(|wheel| wheel.contact_body != Some(cloth)), "{wheel_test:?}");
        }
        let height = world.body_state(body).unwrap().position.y;
        assert!((0.8..1.0).contains(&height), "{mass} {wheel_test:?}: {height}");
        assert!(world.vehicle_state(vehicle).unwrap().wheels.iter().all(|wheel| wheel.contact_body.is_some()));
        world.remove_body(cloth).unwrap();
        world.destroy_body(cloth).unwrap();
        run(&world, 1);
    }
}

/// The axle of a wheel in the world, to the left of it.
fn axle(state: &VehicleState, wheel: usize) -> [f32; 3] {
    let Quat { x, y, z, w } = state.wheels[wheel].rotation;
    [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 2.0 * (x * z - w * y)]
}

#[test]
fn steering_and_brakes() {
    let (world, bodies, [car, _, tank_id]) = scene(1);
    for wheel in world.vehicle_state(car).unwrap().wheels {
        let Quat { x, y, z, w } = wheel.rotation;
        assert!([x, y, z, w - 1.0].iter().all(|v| v.abs() < 1.0e-6), "{:?}", wheel.rotation);
    }
    // To the right: forward turns to -X, and the left end of the axle forward
    world.set_driver_input(car, input(0.0, 1.0)).unwrap();
    run(&world, 1);
    let state = world.vehicle_state(car).unwrap();
    assert!(axle(&state, 0)[2] > 0.4 && axle(&state, 2)[2].abs() < 0.01, "{state:?}");

    world.set_driver_input(car, input(1.0, 0.0)).unwrap();
    run(&world, 180);
    // Only the rear wheels have a hand brake, and it is stronger
    world.set_driver_input(car, DriverInput { hand_brake: 1.0, ..input(0.0, 0.0) }).unwrap();
    run(&world, 20);
    let speeds: Vec<_> = world.vehicle_state(car).unwrap().wheels.iter().map(|w| w.angular_velocity).collect();
    assert!(speeds[0] > 1.0 && speeds[1] > 1.0 && speeds[2] == 0.0 && speeds[3] == 0.0, "{speeds:?}");

    // Without a torque the brake of a tank does nothing
    world.remove_constraint(tank_id).unwrap();
    let mut weak = tank(bodies[2]);
    let VehicleDrive::Tracks(tracks) = &mut weak.drive else { unreachable!() };
    (tracks.left.max_brake_torque, tracks.right.max_brake_torque) = (0.0, 0.0);
    let weak = world.add_vehicle(weak).unwrap();
    world.set_driver_input(weak, input(1.0, 0.0)).unwrap();
    run(&world, 180);
    let speed = || world.body_state(bodies[2]).unwrap().linear_velocity.z;
    let before = speed();
    world.set_driver_input(weak, DriverInput { brake: 1.0, ..input(0.0, 0.0) }).unwrap();
    run(&world, 20);
    assert!(before > 1.0 && speed() > 0.8 * before, "{before} {}", speed());

    // Each change of the input wakes it up, but not the same input
    let is_active = || world.body_state(bodies[0]).unwrap().is_active;
    for (hand_brake, expected) in [(1.0, false), (0.0, true), (0.0, false)] {
        world.deactivate_body(bodies[0]).unwrap();
        world.set_driver_input(car, DriverInput { hand_brake, ..input(0.0, 0.0) }).unwrap();
        assert_eq!(is_active(), expected);
    }
}

#[test]
fn manual_gears() {
    let (world, bodies, vehicles) = scene(1);
    world.remove_constraint(vehicles[0]).unwrap();
    let transmission = TransmissionSettings {
        is_manual: true,
        gear_ratios: vec![3.0, 2.0],
        reverse_gear_ratios: vec![],
        switch_time: 0.5,
        clutch_release_time: 0.3,
        switch_latency: 0.5,
        shift_up_rpm: 4000.0,
        shift_down_rpm: 2000.0,
        clutch_strength: 10.0,
    };
    let settings = car(bodies[0]);
    let VehicleDrive::Wheels(drive) = settings.drive else { unreachable!() };
    let drive = VehicleDrive::Wheels(WheelDrive { transmission: Some(transmission), ..drive });
    let car = world.add_vehicle(VehicleSettings { drive, ..settings }).unwrap();
    for gear in [3, -2, i32::MIN, i32::MAX] {
        assert!(world.set_gear(car, gear, 1.0).is_err());
    }
    assert!(world.set_gear(car, 1, 2.0).is_err() && world.set_gear(vehicles[1], 1, 1.0).is_err());
    world.set_gear(car, -1, 1.0).unwrap();
    world.set_driver_input(car, input(1.0, 0.0)).unwrap();
    run(&world, 120);
    assert_eq!(world.vehicle_state(car).unwrap().gear, -1);
    assert!(world.body_state(bodies[0]).unwrap().linear_velocity.z < -1.0);
}

#[test]
fn wrong_input() {
    let (world, bodies, vehicles) = scene(1);
    let hash = world.state_hash();
    let refuse = |part: &str, change: &dyn Fn(&mut VehicleSettings)| {
        let mut settings = car(bodies[0]);
        change(&mut settings);
        match world.add_vehicle(settings) {
            Err(JoltError::InvalidArgument { text }) => assert!(text.contains(part), "{part}: {text}"),
            result => panic!("{part}: {result:?}"),
        }
    };
    refuse("no wheel", &|s| s.wheels.clear());
    refuse("100 wheels", &|s| s.wheels = vec![wheel(0.0, 0.0, 0.0); 101]);
    refuse("max_tilt", &|s| s.max_tilt = Some(4.0));
    refuse("anti-roll bar 0", &|s| s.anti_roll_bars[0].left_wheel = 4);
    refuse("no such wheel", &|s| s.anti_roll_bars[0].left_wheel = u32::MAX);
    refuse("stiffness", &|s| s.anti_roll_bars[0].stiffness = -1.0);
    refuse("sphere", &|s| s.wheel_test = WheelTest::Sphere { radius: 0.4 });
    refuse("sphere", &|s| s.wheel_test = WheelTest::Sphere { radius: f32::NAN });

    refuse("position", &|s| s.wheels[0].position.x = f32::NAN);
    refuse("max_length", &|s| s.wheels[0].suspension_max_length = 0.2);
    refuse("radius", &|s| s.wheels[0].radius = 0.0);
    refuse("width", &|s| s.wheels[0].width = 0.0);
    refuse("inertia", &|s| s.wheels[0].inertia = 0.0);
    refuse("steer", &|s| s.wheels[0].max_steer_angle = 2.0);
    refuse("down", &|s| s.wheels[0].suspension_direction = Some(X));
    refuse("not 1", &|s| s.wheels[0].suspension_direction = Some(vec3(0.0, -2.0, 0.0)));
    let soft = Spring { mode: SpringMode::Stiffness, stiffness: 0.0, damping: 1.0 };
    refuse("stiffness", &|s| s.wheels[0].suspension_spring = Some(soft));
    let same = vec![CurvePoint { x: 0.5, y: 1.0 }; 2];
    refuse("curve", &|s| s.wheels[0].lateral_friction = same.clone());

    let change = |s: &mut VehicleSettings, f: &dyn Fn(&mut WheelDrive)| {
        let VehicleDrive::Wheels(drive) = &mut s.drive else { unreachable!() };
        f(drive);
    };
    let engine = EngineSettings {
        max_torque: 500.0,
        min_rpm: 1000.0,
        max_rpm: 3000.0,
        torque_curve: vec![],
        inertia: 0.5,
        angular_damping: 0.2,
    };
    refuse("max_rpm", &|s| {
        change(s, &|drive| drive.engine = Some(EngineSettings { max_rpm: 500.0, ..engine.clone() }))
    });
    // The default gear box shifts at 4000
    refuse("max_rpm", &|s| {
        change(s, &|drive| (drive.engine, drive.transmission) = (Some(engine.clone()), None));
    });
    refuse("sum", &|s| change(s, &|drive| drive.differentials[0].engine_torque_ratio = 0.5));
    refuse("sum", &|s| change(s, &|drive| drive.differentials[0].engine_torque_ratio = f32::NAN));
    let no_wheel = differential(None, None, 0.375);
    refuse("no wheel", &|s| change(s, &|drive| drive.differentials[0] = no_wheel));
    refuse("two diff", &|s| change(s, &|drive| drive.differentials[1].left_wheel = Some(0)));
    refuse("differential 0", &|s| change(s, &|drive| drive.differentials[0].left_wheel = Some(4)));
    refuse("slip", &|s| change(s, &|drive| drive.limited_slip_ratio = 1.0));
    let lean = LeanSettings { max_angle: 2.0, stiffness: 1.0, damping: 1.0, smoothing: 0.5 };
    refuse("max_angle", &|s| change(s, &|drive| drive.lean = Some(lean)));

    let refuse_tank = |part: &str, left: TrackSettings| {
        let drive = TrackDrive { left, right: track(4), engine: None, transmission: None };
        let settings = VehicleSettings { drive: VehicleDrive::Tracks(drive), ..tank(bodies[2]) };
        let result = world.add_vehicle(settings);
        assert!(matches!(&result, Err(JoltError::InvalidArgument { text }) if text.contains(part)), "{result:?}");
    };
    refuse_tank("wheel 3", TrackSettings { wheels: vec![0, 1, 2], ..track(0) });
    refuse_tank("track 0", TrackSettings { wheels: vec![0, 1, 2, 3, 8], ..track(0) });
    refuse_tank("driven_wheel", TrackSettings { driven_wheel: 5, ..track(0) });

    // Bodies that cannot be one
    let is_wrong = |body, expected: Option<JoltError>| {
        let result = world.add_vehicle(car(body));
        let is_expected = match expected {
            Some(expected) => result == Err(expected),
            None => matches!(result, Err(JoltError::InvalidArgument { .. })),
        };
        assert!(is_expected, "{result:?}");
    };
    is_wrong(vehicles[0], Some(JoltError::NoSuchBody));
    let shape = || Shape::new_box(vec3(1.0, 1.0, 1.0), 0.05).unwrap();
    is_wrong(create(&world, shape(), MotionType::Dynamic, point(0.0, 50.0, 0.0)), None);
    let kinematic = create(&world, shape(), MotionType::Kinematic, point(0.0, 50.0, 0.0));
    world.add_body(kinematic, false).unwrap();
    is_wrong(kinematic, None);
    // The wheels are 1.5 m from a body of 4 cm
    is_wrong(add_body(&world, vec3(0.02, 0.02, 0.02), 0.25, 50.0), None);
    assert_ne!(world.state_hash(), hash); // The three new bodies

    for wrong in [input(1.1, 0.0), input(0.0, f32::NAN), DriverInput { brake: -0.1, ..input(0.0, 0.0) }] {
        assert!(world.set_driver_input(vehicles[0], wrong).is_err());
    }
    let wrong = DriverInput { left_track: 0.0, ..input(1.0, 0.0) };
    assert!(world.set_driver_input(vehicles[2], wrong).is_err());
    assert_eq!(world.set_driver_input(bodies[0], input(1.0, 0.0)), Err(JoltError::NoSuchConstraint));

    // A vehicle has no functions of other constraints, and the other way round
    assert!(world.constraint_state(vehicles[0]).is_err() && world.set_limits(vehicles[0], None, 0).is_err());
    let point = ConstraintKind::Point(PointSettings { point1: point(0.0, 1.0, 0.0), point2: None });
    let point = world.add_constraint(join(point, None, Some(bodies[0]))).unwrap();
    assert!(world.vehicle_state(point).is_err() && world.set_driver_input(point, input(1.0, 0.0)).is_err());
    assert!(world.remove_body(bodies[1]).is_err());
}

/// Bodies that cannot turn or move on some axes: a vehicle is refused, or it drives without NaN.
#[test]
fn locked_axes() {
    let kinds: [fn(u64) -> VehicleSettings; 3] = [car, motorcycle, tank];
    for (bits, kind) in (0..64_u8).flat_map(|bits| kinds.map(|kind| (bits, kind))) {
        let is_free = |i: u8| bits >> i & 1 == 0;
        let (world, [body, ..], [old, ..]) = scene(1);
        world.remove_constraint(old).unwrap();
        world.remove_body(body).unwrap();
        let shape = Arc::new(Shape::new_box(vec3(0.5, 0.25, 0.75), 0.05).unwrap());
        let freedom = Freedom {
            move_x: is_free(0),
            move_y: is_free(1),
            move_z: is_free(2),
            turn_x: is_free(3),
            turn_y: is_free(4),
            turn_z: is_free(5),
        };
        let body = settings(shape, MotionType::Dynamic, point(0.0, 1.0, 0.0));
        let Ok(body) = world.create_body(BodySettings { freedom, mass: Some(500.0), ..body }) else {
            assert_eq!(bits & 7, 7);
            continue;
        };
        world.add_body(body, true).unwrap();
        let vehicle = world.add_vehicle(kind(body));
        assert_eq!(vehicle.is_ok(), bits >> 3 != 7, "{bits:b} {vehicle:?}");
        let Ok(vehicle) = vehicle else { continue };
        world.set_driver_input(vehicle, input(1.0, 0.5)).unwrap();
        run(&world, 240);
        let v = world.body_state(body).unwrap().linear_velocity;
        assert!([v.x, v.y, v.z].iter().all(|v| v.abs() < 100.0), "{bits:b} {v:?}");
        assert!(world.vehicle_state(vehicle).unwrap().engine_rpm.is_finite());
    }

    // The body of a character cannot turn
    let world = Arc::new(world(1));
    let shape = Arc::new(Shape::new_box(vec3(0.5, 0.25, 0.75), 0.05).unwrap());
    let base = CharacterBaseSettings {
        shape,
        object_layer: 1,
        position: point(0.0, 1.0, 0.0),
        rotation: ONE,
        up: None,
        max_slope_angle: 0.8,
        support_height: None,
        enhanced_internal_edge_removal: false,
        user_data: 0,
    };
    let character =
        Character::new(world.clone(), CharacterSettings { base, mass: 80.0, friction: 0.2, gravity_factor: 1.0 });
    let id = character.as_ref().unwrap().body_id().unwrap();
    world.add_vehicle(car(id)).unwrap_err();
}

/// Other threads drive, add and remove vehicles while steps run.
#[test]
fn many_threads() {
    let (world, bodies, vehicles) = scene(4);
    let world = &world;
    std::thread::scope(|s| {
        s.spawn(|| run(world, 300));
        for i in 0..3 {
            s.spawn(move || {
                for j in 0..100 {
                    world.set_driver_input(vehicles[i], input(0.01 * j as f32, 0.5)).unwrap();
                    world.vehicle_state(vehicles[i]).unwrap();
                    let new = world.add_vehicle(motorcycle(bodies[i])).unwrap();
                    world.set_constraint_enabled(new, false).unwrap();
                    world.remove_constraint(new).unwrap();
                }
            });
        }
    });
}
