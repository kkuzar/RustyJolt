// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The scenes of the tests for other languages, without the interface: prints the hash of each after 600 steps. These
//! judge the runs of all languages.

use rustyjolt::core::{JobSystemThreadPool, hash_bytes};
use rustyjolt::math::{Quat, RVec3, Vec3};
use rustyjolt::physics::*;
use rustyjolt::stream::{LinearCurve, LinearCurvePoint};
use std::sync::Arc;

/// A world with a floor of `floor_size`.
pub fn world(floor_size: f32) -> PhysicsSystem {
    let (still, moving) = (ObjectLayer(0), ObjectLayer(1));
    let mut layers = BroadPhaseLayerInterfaceTable::new(2, 2);
    layers.map_object_to_broad_phase_layer(moving, BroadPhaseLayer(1));
    let mut pairs = ObjectLayerPairFilterTable::new(2);
    pairs.enable_collision(still, moving);
    pairs.enable_collision(moving, moving);
    let filter = ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 2);
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1024,
        num_body_mutexes: 0,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        broad_phase_layer_interface: Arc::new(layers),
        object_vs_broad_phase_layer_filter: Arc::new(filter),
        object_layer_pair_filter: Arc::new(pairs),
    })
    .unwrap();
    let floor = BoxShape::new(Vec3::new(floor_size, 1.0, floor_size), 0.05, None).unwrap();
    let position = RVec3::new(0.0, -1.0, 0.0);
    let floor = BodyCreationSettings::new(floor, position, Quat::identity(), EMotionType::Static, still);
    system.get_body_interface().create_and_add_body(&floor, EActivation::DontActivate).unwrap();
    system
}

/// Adds a dynamic body.
pub fn add(system: &PhysicsSystem, shape: &Shape, position: RVec3) -> BodyID {
    let body =
        BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, ObjectLayer(1));
    system.get_body_interface().create_and_add_body(&body, EActivation::Activate).unwrap()
}

/// `HelloWorld` of Jolt: a sphere falls on a floor.
fn hello_world() -> PhysicsSystem {
    let system = world(100.0);
    let sphere = add(&system, &SphereShape::new(0.5, None).unwrap().into(), RVec3::new(0.0, 2.0, 0.0));
    system.get_body_interface().set_linear_velocity(sphere, Vec3::new(0.0, -5.0, 0.0));
    system
}

/// 250 bodies in a pile, so that several threads have work. One gets an impulse.
fn pile() -> PhysicsSystem {
    let system = world(50.0);
    let shapes: [Shape; 3] = [
        SphereShape::new(0.5, None).unwrap().into(),
        BoxShape::new(Vec3::new(0.5, 0.25, 0.375), 0.05, None).unwrap().into(),
        CapsuleShape::new(0.5, 0.25, None).unwrap().into(),
    ];
    let mut last = BodyID::INVALID;
    for i in 0..250 {
        let (x, y, z) = (i % 5, i / 25, i / 5 % 5);
        // A little to the side in each layer, so that the pile falls
        let position = RVec3::new(x as _, 1.0 + 1.5 * f32::from(y as u8) as rustyjolt::math::Real, z as _);
        let shift = 0.125 * f32::from((y % 3) as u8) as rustyjolt::math::Real;
        last = add(&system, &shapes[i % 3], position + RVec3::new(shift, 0.0, 0.0));
    }
    system.get_body_interface().add_impulse(last, Vec3::new(1000.0, 0.0, -500.0));
    system
}

/// Each kind of constraint, most with a motor, in a row of its own with 2 boxes.
fn constraints() -> PhysicsSystem {
    let system = world(100.0);
    let shape = BoxShape::new(Vec3::new(0.5, 0.25, 0.375), 0.05, None).unwrap().into();
    let rows: [[BodyID; 2]; 12] = std::array::from_fn(|i| {
        let z = 4.0 * f32::from(i as u8) as rustyjolt::math::Real;
        let bodies = [0.0, 2.0].map(|x| add(&system, &shape, RVec3::new(x, 6.0, z)));
        system.get_body_interface().set_linear_velocity(bodies[0], Vec3::new(1.0, 2.0, 3.0));
        bodies
    });
    let point =
        |row: usize, x: f32, y: f32| RVec3::new(x as _, y as _, 4.0 * f32::from(row as u8) as rustyjolt::math::Real);
    let (x, y, z) = (Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z());
    let join = |settings: &dyn TwoBodyConstraintSettings, body1: Option<BodyID>, body2: BodyID| {
        let ids = [body1.unwrap_or(BodyID::INVALID), body2];
        let lock = system.get_body_lock_interface().read_multi(&ids);
        let world = body1.is_none().then(Body::fixed_to_world);
        let constraint = settings.create(world.or_else(|| lock.body(0)).unwrap(), lock.body(1).unwrap());
        drop(lock);
        system.add_constraint(constraint)
    };

    join(&FixedConstraintSettings { auto_detect_point: true, ..Default::default() }, Some(rows[0][0]), rows[0][1]);

    let p = point(1, 1.0, 6.0);
    join(&PointConstraintSettings { point1: p, point2: p, ..Default::default() }, Some(rows[1][0]), rows[1][1]);

    let distance = DistanceConstraintSettings {
        point1: point(2, 0.0, 6.0),
        point2: point(2, 2.0, 6.0),
        min_distance: 1.0,
        max_distance: 1.5,
        limits_spring_settings: SpringSettings::new(ESpringMode::FrequencyAndDamping, 2.0, 0.5),
        ..Default::default()
    };
    join(&distance, Some(rows[2][0]), rows[2][1]);

    let p = point(3, 0.0, 7.0);
    let cone = ConeConstraintSettings {
        point1: p,
        twist_axis1: y,
        point2: p,
        twist_axis2: y,
        half_cone_angle: 0.5,
        ..Default::default()
    };
    join(&cone, None, rows[3][0]);

    let hinge = |p: RVec3| HingeConstraintSettings {
        point1: p,
        hinge_axis1: z,
        normal_axis1: y,
        point2: p,
        hinge_axis2: z,
        normal_axis2: y,
        ..Default::default()
    };
    let turn = |id: ConstraintId, velocity: f32| {
        let run = |hinge: &mut HingeConstraint| {
            hinge.set_target_angular_velocity(velocity);
            hinge.set_motor_state(EMotorState::Velocity);
        };
        system.with_constraint_as(id, run).unwrap();
    };
    let mut strong_hinge = hinge(point(4, 0.0, 6.5));
    strong_hinge.motor_settings.set_torque_limits(-10_000.0, 10_000.0);
    turn(join(&strong_hinge, None, rows[4][0]), 2.0);

    let slider = |p: RVec3| SliderConstraintSettings {
        point1: p,
        slider_axis1: x,
        normal_axis1: y,
        point2: p,
        slider_axis2: x,
        normal_axis2: y,
        ..Default::default()
    };
    let limited = SliderConstraintSettings { limits_min: -1.0, limits_max: 2.0, ..slider(point(5, 0.0, 6.0)) };
    let id = join(&limited, None, rows[5][0]);
    let run = |slider: &mut SliderConstraint| {
        slider.set_target_position(1.5);
        slider.set_motor_state(EMotorState::Position);
    };
    system.with_constraint_as(id, run).unwrap();

    let p = point(6, 0.0, 7.0);
    let swing_twist = SwingTwistConstraintSettings {
        position1: p,
        twist_axis1: y,
        plane_axis1: x,
        position2: p,
        twist_axis2: y,
        plane_axis2: x,
        normal_half_cone_angle: 0.5,
        plane_half_cone_angle: 0.25,
        twist_min_angle: -0.5,
        twist_max_angle: 0.5,
        max_friction_torque: 1.0,
        ..Default::default()
    };
    let id = join(&swing_twist, None, rows[6][0]);
    let run = |swing_twist: &mut SwingTwistConstraint| swing_twist.set_swing_motor_state(EMotorState::Position);
    system.with_constraint_as(id, run).unwrap();

    let p = point(7, 0.0, 6.0);
    let six_dof = SixDOFConstraintSettings {
        position1: p,
        position2: p,
        limit_min: [-f32::MAX, 0.0, -1.0, -0.5, 0.0, -0.5],
        limit_max: [f32::MAX, 0.0, 1.0, 0.5, 0.0, 0.5],
        ..Default::default()
    };
    let id = join(&six_dof, None, rows[7][0]);
    let run = |six_dof: &mut SixDOFConstraint| {
        six_dof.set_target_velocity_cs(Vec3::new(1.0, 0.0, 0.0));
        six_dof.set_motor_state(EAxis::TranslationX, EMotorState::Velocity);
    };
    system.with_constraint_as(id, run).unwrap();

    let mut path = PathConstraintPathHermite::default();
    for (px, py) in [(0.0, 0.0), (3.0, 1.0), (6.0, 0.0)] {
        path.add_point(Vec3::new(px, py, 0.0), 3.0 * x, y);
    }
    let path = PathConstraintSettings {
        path: Some(Arc::new(path)),
        path_position: Vec3::new(0.0, 6.0, 32.0),
        rotation_constraint_type: EPathRotationConstraintType::ConstrainToPath,
        ..Default::default()
    };
    let id = join(&path, None, rows[8][0]);
    let run = |path: &mut PathConstraint| {
        path.set_target_velocity(1.0);
        path.set_position_motor_state(EMotorState::Velocity);
    };
    system.with_constraint_as(id, run).unwrap();

    let pulley = PulleyConstraintSettings {
        body_point1: point(9, 0.0, 6.0),
        fixed_point1: point(9, 0.0, 9.0),
        body_point2: point(9, 2.0, 6.0),
        fixed_point2: point(9, 2.0, 9.0),
        ratio: 2.0,
        ..Default::default()
    };
    join(&pulley, Some(rows[9][0]), rows[9][1]);

    let hinges = [0, 1].map(|i| join(&hinge(point(10, 2.0 * f32::from(i as u8), 6.0)), None, rows[10][i]));
    turn(hinges[0], 2.0);
    let id = join(
        &GearConstraintSettings { hinge_axis1: z, hinge_axis2: z, ratio: 2.0, ..Default::default() },
        Some(rows[10][0]),
        rows[10][1],
    );
    let [hinge1, hinge2] = hinges.map(|id| system.with_constraint_as(id, |c: &mut HingeConstraint| c.get_reference()));
    system.with_constraint_as(id, |c: &mut GearConstraint| c.set_constraints(hinge1.unwrap(), hinge2.unwrap()));

    let wheel = join(&hinge(point(11, 0.0, 6.0)), None, rows[11][0]);
    turn(wheel, 1.0);
    let rail = join(&slider(point(11, 2.0, 6.0)), None, rows[11][1]);
    let id = join(
        &RackAndPinionConstraintSettings { hinge_axis: z, slider_axis: x, ratio: 2.0, ..Default::default() },
        Some(rows[11][0]),
        rows[11][1],
    );
    let wheel = system.with_constraint_as(wheel, |c: &mut HingeConstraint| c.get_reference()).unwrap();
    let rail = system.with_constraint_as(rail, |c: &mut SliderConstraint| c.get_reference()).unwrap();
    system.with_constraint_as(id, |c: &mut RackAndPinionConstraint| c.set_constraints(wheel, rail)).unwrap();
    system
}

/// A car, a motorcycle and a tank that drive in curves, the tank backwards.
fn vehicles() -> PhysicsSystem {
    let system = world(200.0);
    let drive = |half_extent: Vec3, mass: f32, x: f32, settings: VehicleConstraintSettings, tester| {
        let shape = BoxShape::new(half_extent, 0.05, None).unwrap().into();
        let shape = OffsetCenterOfMassShape::new(shape, Vec3::new(0.0, -0.125, 0.0)).unwrap();
        let position = RVec3::new(x as _, 1.0, 0.0);
        let mut body =
            BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, ObjectLayer(1));
        body.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        body.mass_properties_override.mass = mass;
        let id = system.get_body_interface().create_and_add_body(&body, EActivation::Activate).unwrap();
        let lock = system.get_body_lock_interface().read(id).unwrap();
        let mut vehicle = VehicleConstraint::new(lock.body(), &settings).unwrap();
        drop(lock);
        vehicle.set_vehicle_collision_tester(tester);
        let vehicle = system.add_constraint(Box::new(vehicle));
        system.add_step_listener(Arc::new(VehicleStepListener(vehicle)));
        vehicle
    };
    let (layer, up, slope) = (ObjectLayer(1), Vec3::axis_y(), 80.0 / 180.0 * std::f32::consts::PI);
    // No value is the default, so that the hash finds one that the interface forgets
    let base = |x: f32, z: f32| WheelSettingsBase {
        position: Vec3::new(x, -0.125, z),
        suspension_min_length: 0.25,
        suspension_max_length: 0.55,
        suspension_spring: SpringSettings::new(ESpringMode::FrequencyAndDamping, 2.0, 0.7),
        radius: 0.35,
        width: 0.15,
        ..Default::default()
    };
    let curve = |points: [[f32; 2]; 3]| LinearCurve { points: points.map(|[x, y]| LinearCurvePoint { x, y }).into() };
    let wheel = |x: f32, z: f32, max_steer_angle: f32| -> Option<Arc<dyn WheelSettings>> {
        let mut base = base(x, z);
        if max_steer_angle > 0.0 {
            base.suspension_direction = Vec3::new(0.0, -0.96, 0.28).normalized();
            base.steering_axis = -base.suspension_direction;
        }
        Some(Arc::new(WheelSettingsWV {
            base,
            inertia: 1.1,
            angular_damping: 0.3,
            max_steer_angle,
            longitudinal_friction: curve([[0.0, 0.0], [0.1, 1.4], [0.3, 1.1]]),
            lateral_friction: curve([[0.0, 0.0], [4.0, 1.3], [25.0, 1.0]]),
            max_brake_torque: 1000.0,
            max_hand_brake_torque: if max_steer_angle > 0.0 { 0.0 } else { 5000.0 },
        }))
    };

    let differential = |left_wheel, right_wheel, engine_torque_ratio| VehicleDifferentialSettings {
        left_wheel,
        right_wheel,
        differential_ratio: 3.2,
        left_right_split: 0.4,
        limited_slip_ratio: 1.05,
        engine_torque_ratio,
    };
    let engine = |max_torque, max_rpm| VehicleEngineSettings {
        max_torque,
        min_rpm: 900.0,
        max_rpm,
        normalized_torque: curve([[0.0, 0.7], [0.6, 1.0], [1.0, 0.9]]),
        inertia: 0.6,
        angular_damping: 0.3,
    };
    let transmission = |shift_up_rpm| VehicleTransmissionSettings {
        mode: ETransmissionMode::Auto,
        gear_ratios: vec![2.5, 1.6, 1.1, 0.8],
        reverse_gear_ratios: vec![-2.8, -1.5],
        switch_time: 0.4,
        clutch_release_time: 0.25,
        switch_latency: 0.6,
        shift_up_rpm,
        shift_down_rpm: 1800.0,
        clutch_strength: 12.0,
    };
    let wheeled = |differentials| WheeledVehicleControllerSettings {
        engine: engine(450.0, 5500.0),
        transmission: transmission(3000.0),
        differentials,
        differential_limited_slip_ratio: 1.02,
    };
    let car = VehicleConstraintSettings {
        wheels: vec![wheel(1.0, 1.5, 0.5), wheel(-1.0, 1.5, 0.5), wheel(1.0, -1.5, 0.0), wheel(-1.0, -1.5, 0.0)],
        anti_roll_bars: vec![VehicleAntiRollBar { left_wheel: 0, right_wheel: 1, stiffness: 1500.0 }],
        max_pitch_roll_angle: 0.00390625,
        controller: Some(Arc::new(wheeled(vec![differential(0, 1, 0.375), differential(2, 3, 0.625)]))),
        ..Default::default()
    };
    let tester = Arc::new(VehicleCollisionTesterCastCylinder::new(layer, 0.1).unwrap());
    let car = drive(Vec3::new(0.75, 0.25, 2.0), 1500.0, 0.0, car, tester);

    let motorcycle = VehicleConstraintSettings {
        wheels: vec![wheel(0.0, 0.75, 0.5), wheel(0.0, -0.75, 0.0)],
        controller: Some(Arc::new(MotorcycleControllerSettings {
            base: wheeled(vec![differential(-1, 1, 1.0)]),
            max_lean_angle: 0.125,
            lean_spring_constant: 4500.0,
            lean_spring_damping: 220.0,
            lean_smoothing_factor: 0.7,
            ..Default::default()
        })),
        ..Default::default()
    };
    let tester = Arc::new(VehicleCollisionTesterCastSphere::new(layer, 0.05, up, slope).unwrap());
    let motorcycle = drive(Vec3::new(0.25, 0.3, 0.5), 240.0, 20.0, motorcycle, tester);

    let wheels = [1.0, -1.0].into_iter().flat_map(|x| [1.5, 0.5, -0.5, -1.5].map(|z| base(x, z)));
    let wheels = wheels.map(|base| -> Option<Arc<dyn WheelSettings>> {
        Some(Arc::new(WheelSettingsTV { base, longitudinal_friction: 3.5, lateral_friction: 1.8 }))
    });
    let tank = VehicleConstraintSettings {
        wheels: wheels.collect(),
        controller: Some(Arc::new(TrackedVehicleControllerSettings {
            engine: engine(550.0, 4500.0),
            transmission: transmission(2500.0),
            tracks: [0, 4].map(|i| VehicleTrackSettings {
                driven_wheel: i,
                wheels: (i..i + 4).collect(),
                inertia: 12.0,
                angular_damping: 0.6,
                max_brake_torque: 12000.0,
                differential_ratio: 5.5,
            }),
        })),
        ..Default::default()
    };
    let tester = Arc::new(VehicleCollisionTesterRay::new(layer, up, slope));
    let tank = drive(Vec3::new(0.75, 0.25, 2.0), 4000.0, -20.0, tank, tester);

    let start = |id, f: fn(&mut VehicleConstraint)| system.with_constraint_as(id, f).unwrap();
    start(car, |car| {
        car.get_controller_as_mut::<WheeledVehicleController>().unwrap().set_driver_input(1.0, 0.5, 0.0625, 0.03125);
    });
    start(motorcycle, |motorcycle| {
        motorcycle.get_controller_as_mut::<MotorcycleController>().unwrap().set_driver_input(0.5, -0.25, 0.0, 0.0);
    });
    start(tank, |tank| {
        tank.get_controller_as_mut::<TrackedVehicleController>().unwrap().set_driver_input(-1.0, 1.0, 0.5, 0.0);
    });
    system
}

/// A part: the parent, half the size, the center, the joint and its axis.
type RagdollRow = (i32, Vec3, [f32; 2], [f32; 2], Vec3);

/// Four ragdolls that fall on the floor, always two of them in contact. The motors of two bend their knees. The first has
/// its own collision groups, in which the hips and the chest collide, the second is not stabilized, and the last two have
/// one group, so they do not collide.
fn ragdolls() -> PhysicsSystem {
    let system = world(100.0);
    let (x, y) = (Vec3::axis_x(), Vec3::axis_y());
    // The hips, chest and head, two arms and two legs
    let parts: [RagdollRow; 9] = [
        (-1, Vec3::new(0.1875, 0.125, 0.125), [0.0, 1.0], [0.0, 1.0], y),
        (0, Vec3::new(0.1875, 0.25, 0.125), [0.0, 1.375], [0.0, 1.125], y),
        (1, Vec3::new(0.125, 0.125, 0.125), [0.0, 1.75], [0.0, 1.625], y),
        (1, Vec3::new(0.1875, 0.0625, 0.0625), [0.4375, 1.5], [0.25, 1.5], x),
        (1, Vec3::new(0.1875, 0.0625, 0.0625), [-0.4375, 1.5], [-0.25, 1.5], -x),
        (0, Vec3::new(0.0625, 0.1875, 0.0625), [0.125, 0.6875], [0.125, 0.875], -y),
        (5, Vec3::new(0.0625, 0.1875, 0.0625), [0.125, 0.3125], [0.125, 0.5], x),
        (0, Vec3::new(0.0625, 0.1875, 0.0625), [-0.125, 0.6875], [-0.125, 0.875], -y),
        (7, Vec3::new(0.0625, 0.1875, 0.0625), [-0.125, 0.3125], [-0.125, 0.5], x),
    ];
    let mut skeleton = Skeleton::default();
    for (parent, ..) in parts {
        skeleton.add_joint_with_parent("", parent);
    }
    let skeleton = Arc::new(skeleton);
    let mut filter = GroupFilterTable::new(9);
    for (i, &(parent, ..)) in parts.iter().enumerate().skip(2) {
        filter.disable_collision(i as u32, parent as u32);
    }
    let filter = Arc::new(filter);
    for (ragdoll, offset) in [0.0, 1.1875, 4.0, 5.1875].into_iter().enumerate() {
        let at = |[x, y]: [f32; 2]| RVec3::new((x + offset) as _, (y + 1.0) as _, 0.0);
        let part = |(i, &(_, half_extent, center, joint, axis)): (usize, &RagdollRow)| {
            let shape = BoxShape::new(half_extent, 0.03125, None).unwrap();
            let point = at(joint);
            let to_parent: Arc<dyn TwoBodyConstraintSettings> = if i == 6 || i == 8 {
                Arc::new(HingeConstraintSettings {
                    point1: point,
                    hinge_axis1: x,
                    normal_axis1: y,
                    point2: point,
                    hinge_axis2: x,
                    normal_axis2: y,
                    limits_min: 0.0,
                    limits_max: 2.0,
                    ..Default::default()
                })
            } else {
                let plane = if axis.get_x() == 0.0 { x } else { y };
                Arc::new(SwingTwistConstraintSettings {
                    position1: point,
                    twist_axis1: axis,
                    plane_axis1: plane,
                    position2: point,
                    twist_axis2: axis,
                    plane_axis2: plane,
                    normal_half_cone_angle: 0.5,
                    plane_half_cone_angle: 0.75,
                    twist_min_angle: -0.25,
                    twist_max_angle: 0.25,
                    ..Default::default()
                })
            };
            let mut part = Part {
                body: BodyCreationSettings::new(
                    shape,
                    at(center),
                    Quat::identity(),
                    EMotionType::Dynamic,
                    ObjectLayer(1),
                ),
                to_parent: (i > 0).then_some(to_parent),
            };
            if ragdoll == 0 {
                part.body.collision_group =
                    CollisionGroup { group_filter: Some(filter.clone()), group_id: 7, sub_group_id: i as u32 };
            }
            // It moves its neighbors, which `stabilize` gives a part of its mass
            if ragdoll == 2 && i == 0 {
                part.body.motion_type = EMotionType::Kinematic;
            }
            part
        };
        let parts = parts.iter().enumerate().map(part).collect();
        let mut settings = RagdollSettings::default();
        (settings.skeleton, settings.parts) = (Some(skeleton.clone()), parts);
        if ragdoll != 0 {
            settings.disable_parent_child_collisions(None, 0.0);
        }
        assert!(ragdoll == 1 || settings.stabilize());
        settings.calculate_constraint_priorities(0);
        settings.calculate_body_index_to_constraint_index();
        settings.calculate_constraint_index_to_body_idx_pair();
        let group = [7, 1, 2, 2][ragdoll];
        let mut created = Arc::new(settings).create_ragdoll(group, 0, &system).unwrap();
        created.add_to_physics_system(&system, EActivation::Activate).unwrap();
        if ragdoll % 2 == 1 {
            let mut pose = SkeletonPose::default();
            pose.set_skeleton(skeleton.clone());
            pose.joints[6].rotation = Quat::new(0.6, 0.0, 0.0, 0.8);
            pose.joints[8].rotation = Quat::new(0.6, 0.0, 0.0, 0.8);
            created.drive_to_pose_using_motors(&system, &pose);
        }
    }
    system
}

/// The names of the scenes and the hashes.
pub fn hashes(num_threads: usize) -> [(&'static str, u64); 5] {
    let pool = JobSystemThreadPool::new(Some(num_threads - 1)).unwrap();
    let scenes: [(_, fn() -> PhysicsSystem); 5] = [
        ("helloWorld", hello_world),
        ("pile", pile),
        ("constraints", constraints),
        ("vehicles", vehicles),
        ("ragdolls", ragdolls),
    ];
    scenes.map(|(name, scene)| {
        let system = scene();
        system.optimize_broad_phase().unwrap();
        for _ in 0..600 {
            assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
        }
        (name, state_hash(&system))
    })
}

fn state_hash(system: &PhysicsSystem) -> u64 {
    let mut state = StateRecorder::default();
    system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    hash_bytes(state.get_data(), 0xcbf2_9ce4_8422_2325)
}

/// The hash of the constraints after 100 steps, 10 steps in which all sleep, and 100 steps.
pub fn hash_after_sleep() -> u64 {
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    let system = constraints();
    system.optimize_broad_phase().unwrap();
    let update = |num_steps| {
        for _ in 0..num_steps {
            assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
        }
    };
    update(100);
    let mut ids = system.get_active_bodies(EBodyType::RigidBody);
    rustyjolt::core::quick_sort(&mut ids, |a, b| a < b);
    ids.iter().for_each(|&id| system.get_body_interface().deactivate_body(id));
    update(10);
    ids.iter().for_each(|&id| system.get_body_interface().activate_body(id));
    update(100);
    state_hash(&system)
}

/// The hash of the bytes of `World::active_bodies` for the pile after 100 steps. The upper half of the IDs is not in it,
/// because it is the number of a world.
pub fn hash_of_active_bodies(num_threads: usize) -> u64 {
    let pool = JobSystemThreadPool::new(Some(num_threads - 1)).unwrap();
    let system = pile();
    system.optimize_broad_phase().unwrap();
    for _ in 0..100 {
        assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
    }
    let mut ids = system.get_active_bodies(EBodyType::RigidBody);
    rustyjolt::core::quick_sort(&mut ids, |a, b| a < b);
    let mut bytes = Vec::new();
    for id in ids {
        let lock = system.get_body_lock_interface().read(id).unwrap();
        let body = lock.body();
        bytes.extend(id.get_index_and_sequence_number().to_le_bytes());
        bytes.extend(3_u32.to_le_bytes()); // Active and in the world
        bytes.extend((0..3).flat_map(|i| body.get_position()[i].to_le_bytes()));
        let q = body.get_rotation();
        bytes.extend([q.get_x(), q.get_y(), q.get_z(), q.get_w()].into_iter().flat_map(f32::to_le_bytes));
        for v in [body.get_linear_velocity(), body.get_angular_velocity()] {
            bytes.extend((0..3).flat_map(|i| v[i].to_le_bytes()));
        }
    }
    hash_bytes(&bytes, 0xcbf2_9ce4_8422_2325)
}

#[allow(dead_code)] // The test also includes this file
fn main() {
    let all = hashes(1);
    assert_eq!(all, hashes(4));
    for (name, hash) in all {
        println!("{name}={hash}");
    }
    let bodies = hash_of_active_bodies(1);
    assert_eq!(bodies, hash_of_active_bodies(4));
    println!("activeBodies={bodies}");
}
