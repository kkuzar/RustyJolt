// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The swing twist part and constraint.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Golden, In, Out};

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
    let shape = BoxShape::new(half_extent, 0.05, None).unwrap();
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
    let (constraint_to_body1, constraint_to_body2) = (quat(i), quat(i));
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
            log.extend((0..3).flat_map(|i| v[i].to_le_bytes()));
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
            log.extend(b.iter().flat_map(|b| quat_words(b.get_rotation())).flat_map(f32::to_le_bytes));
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
            let clamped = part.clamp_swing_twist(&mut swing, &mut twist);
            o.f32s(&quat_words(swing));
            o.f32s(&quat_words(twist));
            o.u32(clamped);
        }
    });
    g.check("part", |i, o| (0..9).for_each(|swing| part_case(i, o, swing)));
}
