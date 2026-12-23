// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `oracle/src/PhysConstraintsSixDof.cpp` explains the cases. The golden file has only the seeds.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use crate::constraints_hinge::plain_body;
use crate::{put, vec3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out, Random, canonical_state};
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

/// The class `In` of the oracle.
struct Source(Random);

impl Source {
    fn int(&mut self, min: i32, max: i32) -> i32 {
        min + (self.0.bits() % (max - min + 1) as u32) as i32
    }

    fn index(&mut self, count: usize) -> usize {
        self.0.bits() as usize % count
    }

    fn range(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * ((self.0.bits() >> 8) as f32 / 16_777_216.0)
    }

    fn vec3(&mut self, min: f32, max: f32) -> Vec3 {
        let [x, y, z] = [(); 3].map(|()| self.range(min, max));
        Vec3::new(x, y, z)
    }

    fn grid(&mut self) -> Vec3 {
        let [x, y, z] = [(); 3].map(|()| self.int(-1, 1) as f32);
        Vec3::new(x, y, z)
    }

    fn rotation(&mut self) -> Quat {
        if self.index(8) == 0 {
            return Quat::identity();
        }
        loop {
            let [x, y, z, w] = [(); 4].map(|()| self.range(-1.0, 1.0));
            let q = Quat::new(x, y, z, w);
            if q.length_sq() > 0.01 {
                return q.normalized();
            }
        }
    }

    fn limits(&mut self, axis: usize, state: usize) -> (f32, f32) {
        const MAX: f32 = f32::MAX;
        let kind = self.index(6);
        let (mut a, mut b) = (self.range(0.05, 1.0), self.range(0.05, 1.0));
        if self.index(2) == 0 {
            a = if axis < 3 { 1.0 } else { 0.5 * JPH_PI };
            b = a;
        }
        match state {
            0 if axis >= 3 && kind >= 3 => (-JPH_PI, JPH_PI),
            0 => (-MAX, MAX),
            1 => [(-a, b), (-MAX, b), (-a, MAX), (0.5 * a, a), (0.0, b), (-a, 0.0)][kind],
            _ => [(MAX, -MAX), (0.0, 0.0), (a, a), (b, -a), (-a, -a), (1.0, 0.0)][kind],
        }
    }

    fn spring(&mut self) -> SpringSettings {
        use ESpringMode::*;
        let mode = [FrequencyAndDamping, StiffnessAndDamping, MassNormalizedStiffnessAndDamping][self.index(3)];
        let scale = if mode == FrequencyAndDamping { 1.0 } else { 100.0 };
        let frequency = if self.index(3) == 0 { 0.0 } else { scale * self.range(0.5, 10.0) };
        let damping = if self.index(3) == 0 { 0.0 } else { scale * self.range(0.1, 2.0) };
        SpringSettings::new(mode, frequency, damping)
    }

    fn motor(&mut self, o: &mut MotorSettings) {
        o.spring_settings = self.spring();
        if self.index(2) == 0 {
            (o.min_force_limit, o.max_force_limit) = (self.range(-1000.0, 0.0), self.range(0.0, 1000.0));
            (o.min_torque_limit, o.max_torque_limit) = (self.range(-1000.0, 0.0), self.range(0.0, 1000.0));
        }
    }

    fn motor_state(&mut self) -> EMotorState {
        use EMotorState::*;
        [Off, Velocity, Position, PositionAndVelocity][self.index(4)]
    }

    fn axes(&mut self, exact: bool) -> (Vec3, Vec3) {
        let (x, y, z) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        let (minus_x, minus_y) = (Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, -1.0, 0.0));
        let axes = [(x, y), (x, minus_y), (minus_x, y), (minus_x, minus_y), (y, x), (x, z)][self.index(6)];
        if exact {
            return axes;
        }
        let q = self.rotation();
        (q.rotate_axis_x(), q.rotate_axis_y())
    }

    fn body(&mut self, exact: bool, motion_type: EMotionType) -> Body {
        let (mut half_extent, mut position, mut rotation) = (self.vec3(0.5, 1.5), self.grid(), Quat::identity());
        if exact {
            half_extent = Vec3::one();
        } else {
            position += self.vec3(-0.5, 0.5);
            rotation = self.rotation();
        }
        let mut shape: Shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
        if self.index(2) == 0 {
            let offset = if exact { self.grid() } else { self.vec3(-0.5, 0.5) };
            shape = OffsetCenterOfMassShape::new(shape, offset).unwrap().into();
        }
        let mut b = BodyCreationSettings::new(shape, position.into(), rotation, motion_type, ObjectLayer(0));
        let dofs = [63, 63, 63, 0b111000, 0b000111, self.int(1, 63) as u8];
        b.allowed_dofs = EAllowedDOFs(dofs[self.index(6)]);
        b.linear_velocity = if exact { self.grid() } else { self.vec3(-3.0, 3.0) };
        b.angular_velocity = if exact { self.grid() } else { self.vec3(-3.0, 3.0) };
        Body::new(&b, &Layers).unwrap()
    }
}

/// The little endian words that C++ hashes.
#[derive(Default)]
struct Log(Vec<u8>);

impl Log {
    fn bool(&mut self, v: bool) {
        self.0.extend(u32::from(v).to_le_bytes());
    }

    fn f32s(&mut self, values: &[f32]) {
        let bits = |v: &f32| if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() };
        self.0.extend(values.iter().flat_map(|v| bits(v).to_le_bytes()));
    }

    fn vec3(&mut self, v: Vec3) {
        self.f32s(&[v[0], v[1], v[2]]);
    }

    fn quat(&mut self, q: Quat) {
        self.f32s(&[q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
    }

    fn hash(&mut self, bytes: &[u8]) {
        self.0.extend(hash_bytes(bytes, HASH_SEED).to_le_bytes());
    }

    fn velocities(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.bool(applied);
        bodies.iter().flat_map(|b| [b.get_linear_velocity(), b.get_angular_velocity()]).for_each(|v| self.vec3(v));
    }

    fn poses(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.bool(applied);
        for b in bodies {
            let position = b.get_center_of_mass_position();
            for v in [position[0], position[1], position[2]] {
                #[cfg(feature = "double-precision")]
                self.0.extend((if v.is_nan() { 0x7ff8_0000_0000_0000 } else { v.to_bits() }).to_le_bytes());
                #[cfg(not(feature = "double-precision"))]
                self.f32s(&[v]);
            }
            self.quat(b.get_rotation());
        }
    }

    fn result(&mut self, c: &SixDOFConstraint, b1: BodyRef, b2: BodyRef) {
        let min = [c.get_translation_limits_min(), c.get_rotation_limits_min()];
        let max = [c.get_translation_limits_max(), c.get_rotation_limits_max()];
        [min[0], max[0], min[1], max[1]].into_iter().for_each(|v| self.vec3(v));
        for axis in EAxis::ALL {
            let i = axis as usize;
            assert_eq!(c.get_limits_min(axis), min[i / 3][i % 3]);
            assert_eq!(c.get_limits_max(axis), max[i / 3][i % 3]);
            self.bool(c.is_fixed_axis(axis));
            self.bool(c.is_free_axis(axis));
        }
        self.quat(c.get_rotation_in_constraint_space(b1, b2));
        self.vec3(c.get_target_velocity_cs());
        self.vec3(c.get_target_angular_velocity_cs());
        self.vec3(c.get_target_position_cs());
        self.quat(c.get_target_orientation_cs());
        self.vec3(c.get_total_lambda_position());
        self.vec3(c.get_total_lambda_rotation());
        self.vec3(c.get_total_lambda_motor_translation());
        self.vec3(c.get_total_lambda_motor_rotation());
        let mut state = StateRecorder::default();
        c.save_state(&mut state).unwrap();
        self.hash(&canonical_state(state.get_data()));
    }
}

/// One of the setters.
fn change(r: &mut Source, c: &mut SixDOFConstraint) {
    match r.index(10) {
        0 | 1 => {
            let rotation = r.index(2) != 0;
            let (mut min, mut max) = (Vec3::zero(), Vec3::zero());
            for i in 0..3 {
                let state = r.index(3);
                let limits = r.limits(if rotation { i + 3 } else { i }, state);
                min.set_component(i, limits.0);
                max.set_component(i, limits.1);
            }
            if rotation {
                c.set_rotation_limits(min, max);
            } else {
                c.set_translation_limits(min, max);
            }
        }
        2 => {
            let (axis, spring) = (EAxis::ALL[r.index(3)], r.spring());
            c.set_limits_spring_settings(axis, spring);
            assert_eq!(*c.get_limits_spring_settings(axis), spring);
        }
        3 | 4 => {
            let axis = EAxis::ALL[r.index(6)];
            let friction = if r.index(2) == 0 { 0.0 } else { r.range(0.0, 200.0) };
            c.set_max_friction(axis, friction);
            assert_eq!(c.get_max_friction(axis), friction);
        }
        5 => {
            let axis = EAxis::ALL[r.index(6)];
            r.motor(c.get_motor_settings_mut(axis));
        }
        6 => c.set_target_orientation_bs(r.rotation()),
        7 => c.reset_warm_start(),
        _ => {
            let (axis, state) = (EAxis::ALL[r.index(6)], r.motor_state());
            c.set_motor_state(axis, state);
            assert_eq!(c.get_motor_state(axis), state);
        }
    }
}

fn case(r: &mut Source, o: &mut Log, mut combination: usize) {
    use EMotionType::{Dynamic as D, Kinematic as K, Static as S};
    let exact = r.index(3) == 0;
    let pair = r.index(8);
    let types = [[D, D], [D, D], [D, K], [D, S], [K, D], [S, D], [S, D], [D, S]][pair];
    let manager = BodyManager::new(2, 0, Arc::new(Layers));
    let ids = [0, 1].map(|i| {
        if pair == i + 6 {
            return BodyID::INVALID;
        }
        manager.add_body(r.body(exact, types[i])).ok().unwrap()
    });
    let mut lock = manager.lock_all_bodies();
    let mut s = SixDOFConstraintSettings::default();
    let point = |r: &mut Source| if exact { r.grid() } else { r.vec3(-1.0, 1.0) };
    s.space = [EConstraintSpace::LocalToBodyCOM, EConstraintSpace::WorldSpace][r.index(2)];
    s.position1 = point(r).into();
    s.position2 = if r.index(2) == 0 { s.position1 } else { point(r).into() };
    (s.axis_x1, s.axis_y1) = r.axes(exact);
    (s.axis_x2, s.axis_y2) = r.axes(exact);
    match r.index(4) {
        0 => (s.axis_x2, s.axis_y2) = (s.axis_x1, s.axis_y1),
        1 => (s.axis_x2, s.axis_y2) = (-s.axis_x1, s.axis_y1),
        _ => {}
    }
    s.swing_type = [ESwingType::Cone, ESwingType::Pyramid][r.index(2)];
    if s.axis_x1.dot(s.axis_x2) < -0.9999 {
        s.swing_type = ESwingType::Cone;
    }
    for i in 0..EAxis::NUM {
        (s.limit_min[i], s.limit_max[i]) = r.limits(i, combination % 3);
        combination /= 3;
        s.max_friction[i] = if r.index(4) == 0 { r.range(0.0, 200.0) } else { 0.0 };
        r.motor(&mut s.motor_settings[i]);
    }
    if r.index(2) == 0 {
        s.limits_spring_settings = [(); 3].map(|()| r.spring());
    }

    let [b1, b2] = ids.map(|id| *lock.bodies().get_or_fixed_to_world(id));
    let mut c = SixDOFConstraint::new(b1, b2, &s);
    for m in [c.get_constraint_to_body1_matrix(), c.get_constraint_to_body2_matrix()] {
        (0..4).map(|i| m.get_column4(i)).for_each(|v| o.f32s(&[v[0], v[1], v[2], v[3]]));
    }
    o.result(&c, b1, b2);
    for (axis, settings) in EAxis::ALL.into_iter().zip(&s.motor_settings) {
        assert_eq!(c.get_motor_settings(axis), settings);
        if r.index(3) == 0 {
            c.set_motor_state(axis, r.motor_state());
        }
    }

    for _ in 0..4 {
        c.set_target_velocity_cs(r.vec3(-3.0, 3.0));
        c.set_target_angular_velocity_cs(r.vec3(-3.0, 3.0));
        c.set_target_position_cs(point(r));
        if r.index(2) == 0 {
            c.set_target_orientation_cs(r.rotation());
        }
        (0..r.index(3)).for_each(|_| change(r, &mut c));
        match r.index(6) {
            0 => {
                let mut state = StateRecorder::default();
                c.save_state(&mut state).unwrap();
                let [b1, b2] = ids.map(|id| *lock.bodies().get_or_fixed_to_world(id));
                c = SixDOFConstraint::new(b1, b2, &s);
                c.restore_state(&mut state).unwrap();
            }
            1 | 2 => {
                let id = ids[r.index(2)];
                let delta = r.vec3(-0.5, 0.5);
                if !id.is_invalid() {
                    c.notify_shape_changed(id, delta);
                }
            }
            _ => {}
        }

        if pair < 2 {
            let mut body1 = lock.body_mut(ids[0]).unwrap();
            match r.index(6) {
                0 => body1.set_motion_type(if body1.as_ref().is_dynamic() { K } else { D }),
                1 => body1.set_inverse_mass(0.01),
                _ => {}
            }
        }
        let all = lock.bodies();
        let bodies = &ids.map(|id| all.get_or_fixed_to_world(id));
        let (b1, b2) = (*bodies[0], *bodies[1]);

        let delta_time = 1.0 / (r.int(1, 4) * 30) as f32;
        c.setup_velocity_constraint(all, delta_time);
        c.warm_start_velocity_constraint(all, if r.index(2) == 0 { 1.0 } else { r.range(0.0, 1.0) });
        o.velocities(false, bodies);
        for _ in 0..3 {
            o.velocities(c.solve_velocity_constraint(all, delta_time), bodies);
        }
        o.result(&c, b1, b2);
        for _ in 0..2 {
            o.poses(c.solve_position_constraint(all, delta_time, 0.2), bodies);
        }
        o.result(&c, b1, b2);
        let velocities = bodies.map(|b| b.get_linear_velocity() + b.get_angular_velocity());
        let sum = velocities[0] + velocities[1] + Vec3::from(b1.get_position() + b2.get_position());
        if !(sum + b1.get_rotation().get_xyz() + b2.get_rotation().get_xyz()).length_sq().is_finite() {
            break;
        }
    }
    let mut settings = Vec::new();
    c.get_constraint_settings().unwrap().save_binary_state(&mut settings).unwrap();
    o.hash(&settings);
}

fn static_and_back(i: &mut In, o: &mut Out) {
    let manager = BodyManager::new(2, 0, Arc::new(Layers));
    let ids = [(); 2].map(|()| manager.add_body(plain_body(vec3(i), vec3(i), EAllowedDOFs::ALL)).ok().unwrap());
    let mut lock = manager.lock_all_bodies();
    let mut s = SixDOFConstraintSettings::default();
    EAxis::ALL[..3].iter().for_each(|&axis| s.make_fixed_axis(axis));
    s.limits_spring_settings[0].frequency = 2.0;
    let [b1, b2] = ids.map(|id| *lock.bodies().get_or_fixed_to_world(id));
    let mut c = SixDOFConstraint::new(b1, b2, &s);
    c.set_motor_state(EAxis::TranslationX, EMotorState::Velocity);
    c.set_target_velocity_cs(Vec3::new(1.0, 0.0, 0.0));
    for step in 0..3 {
        let motion_type = if step == 1 { EMotionType::Static } else { EMotionType::Dynamic };
        lock.body_mut(ids[1]).unwrap().set_motion_type(motion_type);
        if step == 2 {
            c.set_limits_spring_settings(EAxis::TranslationX, SpringSettings::default());
        }
        c.setup_velocity_constraint(lock.bodies(), 1.0 / 60.0);
        c.warm_start_velocity_constraint(lock.bodies(), 1.0);
        (0..2).for_each(|_| _ = c.solve_velocity_constraint(lock.bodies(), 1.0 / 60.0));
        for b in ids.map(|id| lock.bodies().get_or_fixed_to_world(id)) {
            put(o, b.get_linear_velocity());
            put(o, b.get_angular_velocity());
        }
    }
}

#[test]
fn constraints_six_dof() {
    let golden = Golden::load("phys.constraints_six_dof");
    golden.check("static_and_back", static_and_back);
    golden.check("solve", |i, o| {
        let mut r = Source(Random::new(i.u32()));
        let mut log = Log::default();
        for combination in 0..729 {
            case(&mut r, &mut log, combination);
            if combination % 9 == 8 {
                o.u64(hash_bytes(&log.0, HASH_SEED));
                log.0.clear();
            }
        }
    });
}

/// No value of a user makes a loop without an end.
#[test]
fn constraints_six_dof_huge_values() {
    let manager = BodyManager::new(1, 0, Arc::new(Layers));
    let id = manager.add_body(Source(Random::new(1)).body(true, EMotionType::Dynamic)).ok().unwrap();
    let lock = manager.lock_all_bodies();
    let (world, body) = (Body::fixed_to_world(), lock.bodies().get_or_fixed_to_world(id));
    let mut c = SixDOFConstraint::new(world, *body, &SixDOFConstraintSettings::default());
    let huge = Vec3::replicate(1.0e30);
    c.set_translation_limits(-huge, huge);
    c.set_rotation_limits(-huge, huge);
    assert!(!c.is_free_axis(EAxis::TranslationX) && c.is_free_axis(EAxis::RotationZ));
    c.set_target_velocity_cs(huge);
    c.set_target_angular_velocity_cs(huge);
    c.set_target_position_cs(huge);
    for state in [EMotorState::Velocity, EMotorState::Position, EMotorState::PositionAndVelocity] {
        EAxis::ALL.into_iter().for_each(|axis| c.set_motor_state(axis, state));
        c.setup_velocity_constraint(lock.bodies(), 1.0 / 60.0);
        assert!(c.solve_velocity_constraint(lock.bodies(), 1.0 / 60.0));
        c.solve_position_constraint(lock.bodies(), 1.0 / 60.0, 0.2);
    }
}
