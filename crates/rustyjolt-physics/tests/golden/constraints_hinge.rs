// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Hinge constraints, and what the tests of other constraints use too. `oracle/src/ConstraintCase.h` explains a case.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use crate::constraints_basic::offset_shape;
use crate::{put, vec3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Canonical, Golden, In, Out, canonical_state};
use std::sync::Arc;

pub trait Case: TwoBodyConstraint + Sized {
    type Settings: TwoBodyConstraintSettings + Default;
    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self;
    fn fill(i: &mut In, offset: f32, settings: &mut Self::Settings);
    fn change(&mut self, i: &mut In);
    fn motor(&mut self, i: &mut In);
    fn result(&self, body1: BodyRef, body2: BodyRef, o: &mut Out);
}

/// 0 or a random number.
pub fn number_or_0(i: &mut In) -> f32 {
    if i.u32() == 0 { 0.0 } else { i.f32() }
}

pub fn motor_state(i: &mut In) -> EMotorState {
    use EMotorState::*;
    [Off, Velocity, Position, PositionAndVelocity][i.u32() as usize]
}

pub fn spring(i: &mut In) -> SpringSettings {
    use ESpringMode::*;
    let mode = [FrequencyAndDamping, StiffnessAndDamping, MassNormalizedStiffnessAndDamping][i.u32() as usize];
    let scale = if mode == FrequencyAndDamping { 1.0 } else { 100.0 };
    let [frequency, damping] = [(); 2].map(|()| if i.u32() == 0 { 0.0 } else { scale * i.f32() });
    SpringSettings::new(mode, frequency, damping)
}

pub fn motor_settings(i: &mut In) -> MotorSettings {
    let mut settings = MotorSettings { spring_settings: spring(i), ..Default::default() };
    if i.u32() == 0 {
        settings.set_force_limits(-i.f32(), i.f32());
        settings.set_torque_limits(-i.f32(), i.f32());
    }
    settings
}

/// `none` is the limit that does not limit.
pub fn limits(i: &mut In, none: f32) -> (f32, f32) {
    match i.u32() {
        0 => (-none, none),
        1 => (-i.f32(), i.f32()),
        2 => (-i.f32(), none),
        3 => (-none, i.f32()),
        _ => (0.0, 0.0),
    }
}

/// The space, and the position, axis and normal on each body.
pub fn frames(i: &mut In, offset: f32) -> (EConstraintSpace, [(RVec3, Vec3, Vec3); 2]) {
    let space = [EConstraintSpace::LocalToBodyCOM, EConstraintSpace::WorldSpace][i.u32() as usize];
    let center = Vec3::replicate(if space == EConstraintSpace::WorldSpace { offset } else { 0.0 });
    let point1 = center + vec3(i);
    let point2 = if i.u32() == 0 { point1 } else { center + vec3(i) };
    let axis1 = vec3(i);
    let normal1 = axis1.get_normalized_perpendicular();
    let (axis2, normal2) = match i.u32() {
        0 => (axis1, normal1),
        2 => (axis1, normal1 * -1.0),
        kind => {
            let axis2 = if kind == 1 { (axis1 + vec3(i)).normalized() } else { vec3(i) };
            (axis2, axis2.get_normalized_perpendicular())
        }
    };
    (space, [(point1.into(), axis1, normal1), (point2.into(), axis2, normal2)])
}

pub(crate) struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

pub(crate) fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn body(i: &mut In, offset: f32, motion_type: EMotionType) -> Body {
    let (half_extent, position, rotation) = (vec3(i), Vec3::replicate(offset) + vec3(i), quat(i));
    let shape = offset_shape(i.u32(), half_extent);
    let mut b = BodyCreationSettings::new(shape, position.into(), rotation, motion_type, ObjectLayer(0));
    if i.u32() == 0 {
        b.allowed_dofs = EAllowedDOFs(i.u32() as u8);
    }
    b.linear_velocity = vec3(i);
    b.angular_velocity = vec3(i);
    Body::new(&b, &Layers).unwrap()
}

/// The little endian words that C++ hashes.
#[derive(Default)]
struct Log(Vec<u8>);

impl Log {
    fn f32s(&mut self, values: impl IntoIterator<Item = f32>) {
        self.0.extend(values.into_iter().flat_map(|v| v.canonical().to_le_bytes()));
    }

    fn velocities(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.0.extend(u32::from(applied).to_le_bytes());
        for v in bodies.iter().flat_map(|b| [b.get_linear_velocity(), b.get_angular_velocity()]) {
            self.f32s([v[0], v[1], v[2]]);
        }
    }

    fn poses(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.0.extend(u32::from(applied).to_le_bytes());
        for b in bodies {
            let (position, rotation) = (b.get_center_of_mass_position(), b.get_rotation());
            (0..3).for_each(|i| self.0.extend(position[i].canonical().to_le_bytes()));
            self.f32s([rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()]);
        }
    }
}

pub fn put_mat44(o: &mut Out, m: Mat44) {
    (0..4).for_each(|column| (0..4).for_each(|row| o.f32(m.get_column4(column)[row])));
}

fn case<C: Case>(i: &mut In, o: &mut Out, all: Bodies, ids: [BodyID; 2], offset: f32) {
    let bodies = &ids.map(|id| all.get_or_fixed_to_world(id));
    let (body1, body2) = (*bodies[0], *bodies[1]);
    let mut settings = C::Settings::default();
    *settings.base_mut() = ConstraintSettingsBase {
        enabled: i.u32() != 0,
        constraint_priority: i.u32(),
        num_velocity_steps_override: i.u32(),
        num_position_steps_override: i.u32(),
        ..Default::default()
    };
    C::fill(i, offset, &mut settings);
    let mut c = C::create(body1, body2, &settings);
    put_mat44(o, c.get_constraint_to_body1_matrix());
    put_mat44(o, c.get_constraint_to_body2_matrix());
    c.result(body1, body2, o);

    let mut log = Log::default();
    for _ in 0..3 {
        match i.u32() {
            0 | 1 => c.change(i),
            change @ (2 | 3) => c.notify_shape_changed(ids[change as usize - 2], vec3(i)),
            4 => c.reset_warm_start(),
            5 => {
                let mut state = StateRecorder::default();
                c.save_state(&mut state).unwrap();
                c = C::create(body1, body2, &settings);
                c.restore_state(&mut state).unwrap();
            }
            _ => {}
        }
        c.motor(i);

        let delta_time = 1.0 / (i.u32() * 30) as f32;
        c.setup_velocity_constraint(all, delta_time);
        c.warm_start_velocity_constraint(all, if i.u32() == 0 { 1.0 } else { i.f32() });
        log.velocities(false, bodies);
        for _ in 0..3 {
            log.velocities(c.solve_velocity_constraint(all, delta_time), bodies);
        }
        c.result(body1, body2, o);
        for _ in 0..2 {
            log.poses(c.solve_position_constraint(all, delta_time, 0.2), bodies);
        }
        let mut state = StateRecorder::default();
        c.save_state(&mut state).unwrap();
        log.0.extend((state.get_data().len() as u32).to_le_bytes());
        log.0.extend(hash_bytes(&canonical_state(state.get_data()), HASH_SEED).to_le_bytes());
    }
    o.u32(log.0.len() as u32 / 4);
    o.u64(hash_bytes(&log.0, HASH_SEED));
    c.result(body1, body2, o);

    let mut bytes = Vec::new();
    c.get_constraint_settings().unwrap().save_binary_state(&mut bytes).unwrap();
    o.u32(bytes.len() as u32);
    o.u64(hash_bytes(&bytes, HASH_SEED));
}

/// A dynamic body that is not rotated.
pub fn plain_body(position: Vec3, velocity: Vec3, allowed_dofs: EAllowedDOFs) -> Body {
    let shape = BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let (rotation, layer) = (Quat::identity(), ObjectLayer(0));
    let mut b = BodyCreationSettings::new(shape, position.into(), rotation, EMotionType::Dynamic, layer);
    (b.linear_velocity, b.allowed_dofs) = (velocity, allowed_dofs);
    Body::new(&b, &Layers).unwrap()
}

/// Calls `f` with a constraint between two bodies, `None` for the world.
pub fn with_constraint<C: Case>(
    settings: &C::Settings,
    bodies: [Option<Body>; 2],
    f: impl FnOnce(&mut C, Bodies, [BodyStep; 2]),
) {
    let manager = BodyManager::new(2, 0, Arc::new(Layers));
    let ids = bodies.map(|body| body.map_or(BodyID::INVALID, |body| manager.add_body(body).ok().unwrap()));
    let lock = manager.lock_all_bodies();
    let bodies = ids.map(|id| lock.bodies().get_or_fixed_to_world(id));
    f(&mut C::create(*bodies[0], *bodies[1], settings), lock.bodies(), bodies);
}

/// Body 1 becomes kinematic and dynamic again, then with another mass, and a velocity that the constraint must change.
pub fn changed_body<C: TwoBodyConstraint>(i: &mut In, o: &mut Out, create: fn(BodyRef, BodyRef) -> C) {
    let manager = BodyManager::new(2, 0, Arc::new(Layers));
    let ids = [(); 2].map(|()| {
        let body = plain_body(vec3(i), vec3(i), EAllowedDOFs::ALL);
        manager.add_body(body).ok().unwrap()
    });
    let mut lock = manager.lock_all_bodies();
    let mut constraint = None;
    for step in 0..3 {
        let mut body1 = lock.body_mut(ids[0]).unwrap();
        body1.set_motion_type(if step == 1 { EMotionType::Kinematic } else { EMotionType::Dynamic });
        if step == 2 {
            body1.set_inverse_mass(0.01);
            body1.as_step().set_linear_velocity(Vec3::new(1.0, 2.0, 3.0));
        }
        let bodies = ids.map(|id| lock.bodies().get_step(id.get_index()));
        let c = constraint.get_or_insert_with(|| create(*bodies[0], *bodies[1]));
        c.setup_velocity_constraint(lock.bodies(), 1.0 / 60.0);
        c.solve_velocity_constraint(lock.bodies(), 1.0 / 60.0);
        for body in bodies {
            put(o, body.get_linear_velocity());
            put(o, body.get_angular_velocity());
        }
    }
}

/// Each pair of motion types, `None` for the world.
pub fn cases<C: Case>(i: &mut In, o: &mut Out) {
    use EMotionType::{Dynamic, Kinematic, Static};
    const D: Option<EMotionType> = Some(Dynamic);
    const K: Option<EMotionType> = Some(Kinematic);
    const S: Option<EMotionType> = Some(Static);
    for pair in [[D, D], [D, K], [D, S], [K, D], [S, D], [None, D], [D, None]] {
        let offset = if i.u32() == 0 { 0.0 } else { 1000.0 };
        let manager = BodyManager::new(2, 0, Arc::new(Layers));
        let mut add = |motion_type| manager.add_body(body(i, offset, motion_type)).ok().unwrap();
        let ids = pair.map(|motion_type| motion_type.map_or(BodyID::INVALID, &mut add));
        case::<C>(i, o, manager.lock_all_bodies().bodies(), ids, offset);
    }
}

impl Case for HingeConstraint {
    type Settings = HingeConstraintSettings;

    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self {
        Self::new(body1, body2, settings)
    }

    fn fill(i: &mut In, offset: f32, s: &mut Self::Settings) {
        let (space, [frame1, frame2]) = frames(i, offset);
        s.space = space;
        (s.point1, s.hinge_axis1, s.normal_axis1) = frame1;
        (s.point2, s.hinge_axis2, s.normal_axis2) = frame2;
        (s.limits_min, s.limits_max) = limits(i, JPH_PI);
        s.limits_spring_settings = spring(i);
        if s.limits_min == s.limits_max {
            s.limits_spring_settings.frequency = 5.0;
        }
        s.max_friction_torque = number_or_0(i);
        s.motor_settings = motor_settings(i);
    }

    fn change(&mut self, i: &mut In) {
        match i.u32() {
            0 => {
                let (min, max) = limits(i, JPH_PI);
                self.set_limits(min, max);
            }
            1 => self.set_limits_spring_settings(spring(i)),
            2 => self.set_max_friction_torque(i.f32()),
            _ => *self.get_motor_settings_mut() = motor_settings(i),
        }
    }

    fn motor(&mut self, i: &mut In) {
        self.set_motor_state(motor_state(i));
        self.set_target_angular_velocity(i.f32());
        if i.u32() == 0 {
            self.set_target_orientation_bs(quat(i));
        } else {
            self.set_target_angle(i.f32());
        }
    }

    fn result(&self, body1: BodyRef, body2: BodyRef, o: &mut Out) {
        let angle = self.get_current_angle(body1, body2);
        o.f32s(&[angle, self.get_target_angle(), self.get_limits_min(), self.get_limits_max()]);
        o.bool(self.has_limits());
        put(o, self.get_total_lambda_position());
        o.f32s(&self.get_total_lambda_rotation().0);
        o.f32s(&[self.get_total_lambda_rotation_limits(), self.get_total_lambda_motor()]);
    }
}

/// At the angle π both limits are equally far away. Only the motor and the limits have work to do.
fn opposite(i: &mut In, o: &mut Out) {
    let mut settings = HingeConstraintSettings { limits_min: -0.5, limits_max: 0.5, ..Default::default() };
    settings.normal_axis2 = -settings.normal_axis1;
    let body = plain_body(Vec3::zero(), Vec3::zero(), EAllowedDOFs::ALL);
    with_constraint(&settings, [None, Some(body)], |c: &mut HingeConstraint, all, [world, body]| {
        c.set_motor_state(EMotorState::Velocity);
        c.set_target_angular_velocity(i.f32());
        c.setup_velocity_constraint(all, 1.0 / 60.0);
        for _ in 0..3 {
            o.bool(c.solve_velocity_constraint(all, 1.0 / 60.0));
            put(o, body.get_angular_velocity());
        }
        for _ in 0..2 {
            o.bool(c.solve_position_constraint(all, 1.0 / 60.0, 0.2));
            let r = body.get_rotation();
            o.f32s(&[r.get_x(), r.get_y(), r.get_z(), r.get_w()]);
        }
        c.result(*world, *body, o);
    });
}

#[test]
fn constraints_hinge() {
    let golden = Golden::load("phys.constraints_hinge");
    golden.check("solve", cases::<HingeConstraint>);
    golden.check("opposite", opposite);
    golden.check("changed_body", |i, o| changed_body(i, o, |b1, b2| HingeConstraint::new(b1, b2, &Default::default())));
}

/// The solver has a copy of the velocities of each body.
#[test]
#[cfg(debug_assertions)]
#[should_panic(expected = "bodies[0].get_id() != bodies[1].get_id()")]
fn same_body_twice() {
    let manager = BodyManager::new(1, 0, Arc::new(Layers));
    let id = manager.add_body(plain_body(Vec3::zero(), Vec3::zero(), EAllowedDOFs::ALL)).ok().unwrap();
    let lock = manager.lock_all_bodies();
    let body = lock.bodies().get(id.get_index());
    HingeConstraint::new(body, body, &Default::default()).setup_velocity_constraint(lock.bodies(), 0.1);
}

/// Below 2^27 the result is that of the loop of C++. Above it C++ never returns: 2π is too small to change the angle,
/// and here the angle then counts as 0.
#[test]
fn huge_target_angle() {
    let solve = |target_angle| {
        let body = plain_body(Vec3::zero(), Vec3::zero(), EAllowedDOFs::ALL);
        let mut velocity = Vec3::zero();
        let settings = HingeConstraintSettings::default();
        with_constraint(&settings, [None, Some(body)], |c: &mut HingeConstraint, all, [_, body]| {
            c.set_motor_state(EMotorState::Position);
            c.set_target_angle(target_angle);
            c.setup_velocity_constraint(all, 1.0 / 60.0);
            c.solve_velocity_constraint(all, 1.0 / 60.0);
            velocity = body.get_angular_velocity();
        });
        velocity
    };
    for angle in [1.0e6, 134217728.0_f32.next_down()] {
        for angle in [angle, -angle] {
            let velocity = solve(angle);
            assert!(velocity.length() > 0.0, "{angle}");
            let expected = solve(center_angle_around_zero(angle));
            assert_eq!(velocity.get_y().to_bits(), expected.get_y().to_bits(), "{angle}");
        }
    }
    // The body is at angle 0, so it is already there
    assert_eq!(solve(1.0e9).length(), 0.0);
}
