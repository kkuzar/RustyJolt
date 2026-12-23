// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The swing twist part and constraint.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use crate::constraints_basic::offset_shape;
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Canonical, Golden, In, Out};
use std::io::Write;
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn quat_words(q: Quat) -> [f32; 4] {
    [q.get_x(), q.get_y(), q.get_z(), q.get_w()]
}

/// The words of one axis that C++ needed to draw the limits.
fn skip_limits(i: &mut In, state: u32, symmetric: bool) {
    match state {
        1 => {
            if i.i32() != 0 {
                i.f32();
            }
        }
        2 => {
            i.f32();
        }
        _ => {
            i.f32s::<2>();
            if !symmetric {
                i.i32();
            }
        }
    }
}

fn limits(i: &mut In, swing: u32) -> SwingTwistConstraintPart {
    let swing_type = [ESwingType::Cone, ESwingType::Pyramid][i.u32() as usize];
    let (y, z) = (swing % 3, swing / 3);
    let cone = swing_type == ESwingType::Cone && y != 1 && z != 1;
    let twist = i.u32();
    skip_limits(i, twist, false);
    skip_limits(i, y, cone);
    skip_limits(i, z, cone);
    let [a, b, c, d, e, f] = i.f32s();
    let mut part = SwingTwistConstraintPart::default();
    part.set_swing_type(swing_type);
    assert_eq!(part.get_swing_type(), swing_type);
    part.set_limits(a, b, c, d, e, f);
    part
}

fn body_settings(i: &mut In, motion_type: EMotionType) -> BodyCreationSettings {
    let (half_extent, position, rotation) = (vec3(i), vec3(i), quat(i));
    let shape = offset_shape(i.u32(), half_extent);
    let mut b = BodyCreationSettings::new(shape, position.into(), rotation, motion_type, ObjectLayer(0));
    i.i32();
    b.allowed_dofs = EAllowedDOFs(i.u32() as u8);
    b.linear_velocity = vec3(i);
    b.angular_velocity = vec3(i);
    b
}

fn part_case(i: &mut In, o: &mut Out, swing: u32) {
    use EMotionType::{Dynamic as D, Kinematic as K, Static as S};
    let [type1, type2] = [[D, D], [D, K], [D, S], [K, D], [S, D]][i.u32() as usize];
    let mut b1 = Body::new(&body_settings(i, type1), &Layers).unwrap();
    let mut b2 = Body::new(&body_settings(i, type2), &Layers).unwrap();
    let (b1, b2) = (b1.as_mut(), b2.as_mut());
    let b = &[b1.as_step(), b2.as_step()];
    let (constraint_to_body1, mut constraint_to_body2) = (quat(i), quat(i));
    if i.i32() == 0 {
        let turn = Quat::new(0.0, i.f32(), 0.5, 0.0).normalized();
        constraint_to_body2 = b[1].get_rotation().conjugated() * b[0].get_rotation() * constraint_to_body1 * turn;
    }
    let mut part = limits(i, swing);
    let bytes: Vec<u8> = i.u32s::<3>().iter().flat_map(|w| w.to_le_bytes()).collect();
    part.restore_state(&mut StreamIn::without_factory(&mut &bytes[..])).unwrap();
    let mut saved = Vec::new();
    part.save_state(&mut saved).unwrap();
    assert_eq!(saved, bytes);

    let mut log = Vec::new();
    let body1_to_world = || b[0].get_rotation() * constraint_to_body1;
    let rotation = || body1_to_world().conjugated() * (b[1].get_rotation() * constraint_to_body2);
    let velocities = |log: &mut Vec<u8>| {
        for v in b.iter().flat_map(|b| [b.get_linear_velocity(), b.get_angular_velocity()]) {
            log.extend((0..3).flat_map(|i| v[i].canonical().to_le_bytes()));
        }
    };
    let lambdas = |part: &SwingTwistConstraintPart, o: &mut Out| {
        o.f32s(&[part.get_total_swing_y_lambda(), part.get_total_swing_z_lambda(), part.get_total_twist_lambda()]);
    };
    for ratio in [0.5, 1.0] {
        part.calculate_constraint_properties(b, rotation(), body1_to_world());
        o.bool(part.is_active());
        lambdas(&part, o);
        let mut v = VelocityPair::load(b);
        part.warm_start(&mut v, ratio);
        v.store(b);
        velocities(&mut log);
        for _ in 0..3 {
            let mut v = VelocityPair::load(b);
            o.bool(part.solve_velocity_constraint(&mut v));
            v.store(b);
            velocities(&mut log);
        }
        lambdas(&part, o);
        for _ in 0..2 {
            o.bool(part.solve_position_constraint(b, rotation(), constraint_to_body1, constraint_to_body2, 0.2));
            log.extend(b.iter().flat_map(|b| quat_words(b.get_rotation())).flat_map(|v| v.canonical().to_le_bytes()));
        }
    }
    part.deactivate();
    o.bool(part.is_active());
    o.u64(hash_bytes(&log, HASH_SEED));
}

#[test]
fn swing_twist_part() {
    let g = Golden::load("phys.swing_twist_part");
    g.check("clamp", |i, o| {
        for n in 0..18 {
            let part = limits(i, n % 9);
            i.f32s::<4>();
            i.i32();
            let (mut swing, mut twist) = quat(i).get_swing_twist();
            if i.i32() != 0 {
                swing = Quat::new(0.0, -swing.get_y(), -swing.get_z(), -swing.get_w());
            }
            let clamped = part.clamp_swing_twist(&mut swing, &mut twist);
            o.f32s(&quat_words(swing));
            o.f32s(&quat_words(twist));
            o.u32(clamped);
        }
    });
    g.check("part", |i, o| (0..9).for_each(|swing| part_case(i, o, swing)));
}

fn motor(i: &mut In) -> MotorSettings {
    use ESpringMode::*;
    let mode = [FrequencyAndDamping, StiffnessAndDamping, MassNormalizedStiffnessAndDamping][i.u32() as usize];
    let [frequency, damping, max_force_limit, max_torque_limit, min_torque_limit, min_force_limit] = i.f32s();
    let spring_settings = SpringSettings::new(mode, frequency, damping);
    MotorSettings { spring_settings, min_force_limit, max_force_limit, min_torque_limit, max_torque_limit }
}

fn motor_state(i: &mut In) -> EMotorState {
    use EMotorState::*;
    [Off, Velocity, Position, PositionAndVelocity][i.u32() as usize]
}

fn log(c: &SwingTwistConstraint, b1: BodyRef, b2: BodyRef, o: &mut Out) {
    let mut vec3 = |v: Vec3| o.f32s(&[v[0], v[1], v[2]]);
    vec3(c.get_local_space_position1());
    vec3(c.get_local_space_position2());
    o.f32s(&quat_words(c.get_constraint_to_body1()));
    o.f32s(&quat_words(c.get_constraint_to_body2()));
    for m in [c.get_constraint_to_body1_matrix(), c.get_constraint_to_body2_matrix()] {
        (0..4).map(|i| m.get_column4(i)).for_each(|v| o.f32s(&[v[0], v[1], v[2], v[3]]));
    }
    o.f32s(&quat_words(c.get_rotation_in_constraint_space(b1, b2)));
    o.f32s(&[c.get_normal_half_cone_angle(), c.get_plane_half_cone_angle()]);
    o.f32s(&[c.get_twist_min_angle(), c.get_twist_max_angle(), c.get_max_friction_torque()]);
    let mut settings = Vec::new();
    c.get_constraint_settings().unwrap().save_binary_state(&mut settings).unwrap();
    let mut state = StateRecorder::default();
    c.save_state(&mut state).unwrap();
    for bytes in [&settings[..], state.get_data()] {
        o.u32(bytes.len() as u32);
        o.u64(hash_bytes(bytes, HASH_SEED));
    }

    // Another constraint has the same state after a restore
    let settings = SwingTwistConstraintSettings::default();
    let mut other = SwingTwistConstraint::new(b1, b2, &settings);
    other.restore_state(&mut state).unwrap();
    let mut state2 = StateRecorder::default();
    other.save_state(&mut state2).unwrap();
    assert!(state2.is_equal(&state));
}

#[test]
fn swing_twist_constraint() {
    Golden::load("phys.constraints_swing_twist").check("constraint", |i, o| {
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 2,
            num_body_mutexes: 0,
            max_body_pairs: 1,
            max_contact_constraints: 1,
            broad_phase_layer_interface: Arc::new(Layers),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        })
        .unwrap();
        let bodies = system.get_body_interface();
        let ids = [(); 2].map(|()| {
            let settings = body_settings(i, EMotionType::Dynamic);
            bodies.create_and_add_body(&settings, EActivation::DontActivate).unwrap()
        });
        let world = i.u32();
        let space = [EConstraintSpace::LocalToBodyCOM, EConstraintSpace::WorldSpace][i.u32() as usize];
        let (position1, position2, q1, q2) = (vec3(i), vec3(i), quat(i), quat(i));
        let swing_type = [ESwingType::Cone, ESwingType::Pyramid][i.u32() as usize];
        let [normal_half_cone_angle, plane_half_cone_angle, twist_min_angle, twist_max_angle] = i.f32s();
        let max_friction_torque = i.f32();
        let mut base = TwoBodyConstraintSettingsBase::default();
        base.base.constraint_priority = i.u32();
        base.base.user_data = i.u32().into();
        let settings = SwingTwistConstraintSettings {
            base,
            space,
            position1: position1.into(),
            twist_axis1: q1.rotate_axis_x(),
            plane_axis1: q1.rotate_axis_z(),
            position2: position2.into(),
            twist_axis2: q2.rotate_axis_x(),
            plane_axis2: q2.rotate_axis_z(),
            swing_type,
            normal_half_cone_angle,
            plane_half_cone_angle,
            twist_min_angle,
            twist_max_angle,
            max_friction_torque,
            swing_motor_settings: motor(i),
            twist_motor_settings: motor(i),
        };
        let id1 = if world == 1 { BodyID::INVALID } else { ids[0] };
        let id2 = if world == 2 { BodyID::INVALID } else { ids[1] };
        let id = system.add_constraint(bodies.create_constraint(&settings, id1, id2).unwrap());
        let done = system.with_constraint_and_bodies(id, |c: &mut SwingTwistConstraint, b1, b2| {
            log(c, b1, b2, o);
            assert_eq!(*c.get_swing_motor_settings(), settings.swing_motor_settings);
            assert_eq!(*c.get_twist_motor_settings(), settings.twist_motor_settings);
            c.set_target_orientation_cs(quat(i));
            o.f32s(&quat_words(c.get_target_orientation_cs()));
            c.set_normal_half_cone_angle(i.f32());
            c.set_plane_half_cone_angle(i.f32());
            c.set_twist_min_angle(i.f32());
            c.set_twist_max_angle(i.f32());
            c.set_max_friction_torque(i.f32());
            c.set_target_orientation_bs(quat(i));
            o.f32s(&quat_words(c.get_target_orientation_cs()));
            c.set_target_angular_velocity_bs(vec3(i));
            let velocity = c.get_target_angular_velocity_cs();
            o.f32s(&[velocity[0], velocity[1], velocity[2]]);
            let (swing, twist) = (motor_state(i), motor_state(i));
            c.set_swing_motor_state(swing);
            c.set_twist_motor_state(twist);
            assert_eq!((c.get_swing_motor_state(), c.get_twist_motor_state()), (swing, twist));
            c.get_swing_motor_settings_mut().set_torque_limit(i.f32());
            c.get_twist_motor_settings_mut().set_force_limit(i.f32());
            c.notify_shape_changed(ids[0], vec3(i));
            c.notify_shape_changed(ids[1], vec3(i));
            log(c, b1, b2, o);
        });
        assert!(done.is_some());
    });
}

/// NEON gives NaN in C++ for half a turn, so the golden file does not have it. The results are those of x86.
#[test]
fn pyramid_clamps_half_a_turn_to_the_minimum() {
    let mut part = SwingTwistConstraintPart::default();
    part.set_swing_type(ESwingType::Pyramid);
    part.set_limits(-1.0, 1.0, -0.5, 0.75, -0.25, 1.0);
    for (y, z, expected) in
        [(0.0, 1.0, [0, 0xbe5fe8ab, 0x3eef869d, 0x3f5b397b]), (1.0, 0.0, [0, 0x3eba433e, 0xbdedd693, 0x3f6c9922])]
    {
        let (mut swing, mut twist) = (Quat::new(0.0, y, z, 0.0), Quat::identity());
        assert_eq!(part.clamp_swing_twist(&mut swing, &mut twist), 60);
        assert_eq!(quat_words(swing).map(f32::to_bits), expected);
    }
}

#[test]
fn an_axis_with_one_free_side_has_a_limit() {
    for (min, max, angle, bit) in [
        (-JPH_PI, 1.0, 1.5, SwingTwistConstraintPart::CLAMPED_TWIST_MAX),
        (-1.0, JPH_PI, -1.5, SwingTwistConstraintPart::CLAMPED_TWIST_MIN),
    ] {
        let mut part = SwingTwistConstraintPart::default();
        part.set_limits(min, max, 0.0, 0.0, 0.0, 0.0);
        let (mut swing, mut twist) = (Quat::identity(), Quat::rotation(Vec3::axis_x(), angle));
        assert_eq!(part.clamp_swing_twist(&mut swing, &mut twist), bit);
    }
}

#[test]
fn impulses_of_the_state_and_their_reset() {
    let settings = SwingTwistConstraintSettings::default();
    let mut c = SwingTwistConstraint::new(Body::fixed_to_world(), Body::fixed_to_world(), &settings);
    let mut state = StateRecorder::default();
    c.save_state(&mut state).unwrap();
    let mut bytes = state.get_data().to_vec();
    // After the flag: point, swing Y, swing Z, twist, motors for twist, swing Y and swing Z
    (0..9).for_each(|i| bytes[1 + 4 * i..][..4].copy_from_slice(&(i as f32 + 1.0).to_le_bytes()));
    state.clear();
    state.write_all(&bytes).unwrap();
    c.restore_state(&mut state).unwrap();
    let impulses = |c: &SwingTwistConstraint| {
        let limits = Vec3::new(c.get_total_lambda_swing_y(), c.get_total_lambda_swing_z(), c.get_total_lambda_twist());
        [c.get_total_lambda_position(), limits, c.get_total_lambda_motor()]
    };
    assert_eq!(impulses(&c), [Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0), Vec3::new(7.0, 8.0, 9.0)]);
    c.reset_warm_start();
    assert_eq!(impulses(&c), [Vec3::zero(); 3]);
}

/// The points are equal, so only the limits move a body.
#[test]
fn position_iteration_tells_that_only_the_rotation_changed() {
    let manager = BodyManager::new(2, 0, Arc::new(Layers));
    let ids = [0.0, 1.0].map(|angle| {
        let (shape, rotation) = (SphereShape::new(1.0, None).unwrap(), Quat::rotation(Vec3::axis_x(), angle));
        let settings = BodyCreationSettings::new(shape, RVec3::zero(), rotation, EMotionType::Dynamic, ObjectLayer(0));
        manager.add_body(Body::new(&settings, &Layers).unwrap()).ok().unwrap()
    });
    let lock = manager.lock_all_bodies();
    let bodies = lock.bodies();
    let [b1, b2] = ids.map(|id| bodies.get(id.get_index()));
    for (twist_max_angle, moved) in [(2.0, false), (0.5, true)] {
        let space = EConstraintSpace::LocalToBodyCOM;
        let settings = SwingTwistConstraintSettings { space, twist_max_angle, ..Default::default() };
        let mut c = SwingTwistConstraint::new(b1, b2, &settings);
        assert_eq!(c.solve_position_constraint(bodies, 1.0 / 60.0, 0.2), moved);
    }
}
