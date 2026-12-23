// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The parts of the constraints. `oracle/src/PhysConstraintParts.cpp` explains the script.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use rustyjolt_core::hash_bytes;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Canonical, Golden, In, Out};
use std::io::Write;

struct Script(u32);

impl Script {
    fn next(&mut self, max: u32) -> u32 {
        self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.0 >> 8) % max
    }

    fn f(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * (self.next(1 << 24) as f32 / 16777216.0)
    }

    fn v(&mut self, max: f32) -> Vec3 {
        let (x, y, z) = (self.f(-max, max), self.f(-max, max), self.f(-max, max));
        Vec3::new(x, y, z)
    }

    fn dir(&mut self) -> Vec3 {
        if self.next(3) == 0 {
            return Vec3::axis_y();
        }
        let v = self.v(1.0);
        if v.length_sq() > 0.01 { v.normalized() } else { Vec3::axis_x() }
    }

    fn rot(&mut self) -> Quat {
        if self.next(4) == 0 {
            return Quat::identity();
        }
        let axis = self.dir();
        Quat::rotation(axis, self.f(-3.0, 3.0))
    }

    fn special(&mut self, max: f32) -> Vec3 {
        let v = self.v(max);
        match self.next(8) {
            0 => Vec3::zero(),
            1 => Vec3::replicate(-0.0),
            2 => Vec3::new(-0.0, v.get_y(), v.get_z()),
            3 => Vec3::new(v.get_x(), 0.0, -0.0),
            _ => v,
        }
    }

    fn lambda(&mut self) -> f32 {
        let v = self.f(-1.0, 1.0);
        match self.next(6) {
            0 => 0.0,
            1 => -0.0,
            2 => 1.0e10 * v,
            3 => 1.0e-20 * v,
            _ => 10.0 * v,
        }
    }
}

struct Spring {
    kind: u32,
    delta_time: f32,
    bias: f32,
    c: f32,
    settings: SpringSettings,
}

impl Spring {
    fn new(s: &mut Script) -> Self {
        use ESpringMode::*;
        let kind = s.next(5);
        let delta_time = if s.next(2) == 0 { 1.0 / 60.0 } else { 1.0 / 30.0 };
        let bias = if s.next(2) == 0 { 0.0 } else { s.f(-2.0, 2.0) };
        let c = if s.next(4) == 0 { 0.0 } else { s.f(-0.5, 0.5) };
        let mode = [FrequencyAndDamping, StiffnessAndDamping, MassNormalizedStiffnessAndDamping][s.next(3) as usize];
        let scale = if kind == 2 || (kind > 2 && mode != FrequencyAndDamping) { 100.0 } else { 1.0 };
        let frequency = match s.next(6) {
            0 | 1 => 0.0,
            2 => -1.0,
            _ => scale * s.f(0.1, 20.0),
        };
        let damping = if s.next(3) == 0 { 0.0 } else { scale * s.f(0.1, 2.0) };
        let mut settings = SpringSettings::new(mode, frequency, damping);
        if kind == 4 && !settings.has_stiffness_or_damping() {
            settings.frequency = 1.5;
        }
        Self { kind, delta_time, bias, c, settings }
    }
}

/// Calls the function of [`Spring::kind`]. The axis and the angle part have the same functions with other arguments.
macro_rules! calculate {
    ($part:expr, $spring:expr, $($arg:expr),*) => {{
        let Spring { kind, delta_time: dt, bias, c, settings: s } = $spring;
        match kind {
            0 => $part.calculate_constraint_properties($($arg),*, bias),
            1 => $part.calculate_constraint_properties_with_frequency_and_damping(
                dt, $($arg),*, bias, c, s.frequency, s.damping),
            2 => $part.calculate_constraint_properties_with_stiffness_and_damping(
                dt, $($arg),*, bias, c, s.frequency, s.damping),
            3 => $part.calculate_constraint_properties_with_settings_for_limit(dt, $($arg),*, bias, c, &s),
            _ => $part.calculate_constraint_properties_with_settings_for_motor(dt, $($arg),*, bias, c, &s),
        }
    }};
}

fn limits(s: &mut Script) -> (f32, f32) {
    let kind = s.next(4);
    let v = s.f(0.0, 5.0);
    [(0.0, f32::MAX), (-v, v), (-f32::MAX, 0.0), (-f32::MAX, f32::MAX)][kind as usize]
}

fn rotations(b: &[BodyStep; 2]) -> [Mat44; 2] {
    b.map(|b| Mat44::rotation(b.get_rotation()))
}

fn error(s: &mut Script) -> f32 {
    if s.next(4) == 0 { 0.0 } else { s.f(-0.1, 0.1) }
}

trait Case: Default {
    fn setup(&mut self, s: &mut Script, b: &[BodyStep; 2]);
    fn warm(&mut self, v: &mut VelocityPair, ratio: f32);
    fn solve(&mut self, s: &mut Script, v: &mut VelocityPair) -> bool;
    fn position(&self, s: &mut Script, b: &[BodyStep; 2]) -> bool;
    fn is_active(&self) -> bool;
    fn save(&self) -> Vec<u8>;
    fn restore(&mut self, bytes: &[u8]);
}

macro_rules! state {
    () => {
        fn save(&self) -> Vec<u8> {
            let mut bytes = Vec::new();
            self.part.save_state(&mut bytes).unwrap();
            bytes
        }

        fn restore(&mut self, mut bytes: &[u8]) {
            self.part.restore_state(&mut StreamIn::without_factory(&mut bytes)).unwrap();
        }
    };
}

#[derive(Default)]
struct Axis {
    part: AxisConstraintPart,
    axis: Vec3,
}

impl Case for Axis {
    state!();

    fn setup(&mut self, s: &mut Script, b: &[BodyStep; 2]) {
        self.axis = s.dir();
        let mut r1 = s.special(2.0);
        if s.next(4) == 0 {
            r1 = 0.5 * self.axis;
        }
        let mut r2 = s.special(2.0);
        if s.next(4) == 0 {
            r2 = -0.5 * self.axis;
        }
        calculate!(self.part, Spring::new(s), b, r1, r2, self.axis);
    }

    fn warm(&mut self, v: &mut VelocityPair, ratio: f32) {
        self.part.warm_start(v, self.axis, ratio);
    }

    fn solve(&mut self, s: &mut Script, v: &mut VelocityPair) -> bool {
        let (min, max) = limits(s);
        self.part.solve_velocity_constraint(v, self.axis, min, max)
    }

    fn position(&self, s: &mut Script, b: &[BodyStep; 2]) -> bool {
        self.part.solve_position_constraint(b, self.axis, error(s), 0.2)
    }

    fn is_active(&self) -> bool {
        self.part.is_active()
    }
}

#[derive(Default)]
struct Angle {
    part: AngleConstraintPart,
    axis: Vec3,
}

impl Case for Angle {
    state!();

    fn setup(&mut self, s: &mut Script, b: &[BodyStep; 2]) {
        self.axis = s.dir();
        calculate!(self.part, Spring::new(s), b, self.axis);
    }

    fn warm(&mut self, v: &mut VelocityPair, ratio: f32) {
        self.part.warm_start(v, ratio);
    }

    fn solve(&mut self, s: &mut Script, v: &mut VelocityPair) -> bool {
        let (min, max) = limits(s);
        self.part.solve_velocity_constraint(v, self.axis, min, max)
    }

    fn position(&self, s: &mut Script, b: &[BodyStep; 2]) -> bool {
        self.part.solve_position_constraint(b, error(s), 0.2)
    }

    fn is_active(&self) -> bool {
        self.part.is_active()
    }
}

#[derive(Default)]
struct Point {
    part: PointConstraintPart,
}

impl Case for Point {
    state!();

    fn setup(&mut self, s: &mut Script, b: &[BodyStep; 2]) {
        let [rotation1, rotation2] = rotations(b);
        let r1 = s.special(2.0);
        let r2 = s.special(2.0);
        self.part.calculate_constraint_properties(b, rotation1, r1, rotation2, r2);
    }

    fn warm(&mut self, v: &mut VelocityPair, ratio: f32) {
        self.part.warm_start(v, ratio);
    }

    fn solve(&mut self, _: &mut Script, v: &mut VelocityPair) -> bool {
        self.part.solve_velocity_constraint(v)
    }

    fn position(&self, _: &mut Script, b: &[BodyStep; 2]) -> bool {
        self.part.solve_position_constraint(b, 0.2)
    }

    fn is_active(&self) -> bool {
        self.part.is_active()
    }
}

#[derive(Default)]
struct RotationEuler {
    part: RotationEulerConstraintPart,
}

impl Case for RotationEuler {
    state!();

    fn setup(&mut self, _: &mut Script, b: &[BodyStep; 2]) {
        let [rotation1, rotation2] = rotations(b);
        self.part.calculate_constraint_properties(b, rotation1, rotation2);
    }

    fn warm(&mut self, v: &mut VelocityPair, ratio: f32) {
        self.part.warm_start(v, ratio);
    }

    fn solve(&mut self, _: &mut Script, v: &mut VelocityPair) -> bool {
        self.part.solve_velocity_constraint(v)
    }

    fn position(&self, s: &mut Script, b: &[BodyStep; 2]) -> bool {
        let inv_initial_orientation = if s.next(3) == 0 {
            RotationEulerConstraintPart::get_inv_initial_orientation(*b[0], *b[1])
        } else {
            s.rot()
        };
        self.part.solve_position_constraint(b, inv_initial_orientation, 0.2)
    }

    fn is_active(&self) -> bool {
        self.part.is_active()
    }
}

#[derive(Default)]
struct DualAxis {
    part: DualAxisConstraintPart,
    n1: Vec3,
    n2: Vec3,
}

impl Case for DualAxis {
    state!();

    fn setup(&mut self, s: &mut Script, b: &[BodyStep; 2]) {
        self.n1 = s.dir();
        self.n2 = self.n1.get_normalized_perpendicular();
        let [rotation1, rotation2] = rotations(b);
        let r1 = s.special(2.0);
        let r2 = s.special(2.0);
        self.part.calculate_constraint_properties(b, rotation1, r1, rotation2, r2, self.n1, self.n2);
        if s.next(5) == 0 {
            self.part.set_total_lambda(Vector([s.lambda(), s.lambda()]));
        }
    }

    fn warm(&mut self, v: &mut VelocityPair, ratio: f32) {
        self.part.warm_start(v, self.n1, self.n2, ratio);
    }

    fn solve(&mut self, _: &mut Script, v: &mut VelocityPair) -> bool {
        self.part.solve_velocity_constraint(v, self.n1, self.n2)
    }

    fn position(&self, s: &mut Script, b: &[BodyStep; 2]) -> bool {
        self.part.solve_position_constraint(b, s.special(0.1), self.n1, self.n2, 0.2)
    }

    fn is_active(&self) -> bool {
        self.part.is_active()
    }
}

#[derive(Default)]
struct HingeRotation {
    part: HingeRotationConstraintPart,
}

impl Case for HingeRotation {
    state!();

    fn setup(&mut self, s: &mut Script, b: &[BodyStep; 2]) {
        let [rotation1, rotation2] = rotations(b);
        let a1 = s.dir();
        let a2 = match s.next(5) {
            0 => a1,
            1 => a1 * -1.0,
            2 => (a1 * -1.0 + s.v(0.0005)).normalized(),
            3 => (a1 + s.v(0.1)).normalized(),
            _ => s.dir(),
        };
        self.part.calculate_constraint_properties(b, rotation1, a1, rotation2, a2);
    }

    fn warm(&mut self, v: &mut VelocityPair, ratio: f32) {
        self.part.warm_start(v, ratio);
    }

    fn solve(&mut self, _: &mut Script, v: &mut VelocityPair) -> bool {
        self.part.solve_velocity_constraint(v)
    }

    fn position(&self, _: &mut Script, b: &[BodyStep; 2]) -> bool {
        self.part.solve_position_constraint(b, 0.2)
    }

    fn is_active(&self) -> bool {
        false
    }
}

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

fn create(s: &mut Script, offset: f32, motion_type: EMotionType) -> Body {
    let half_extent = Vec3::replicate(1.0) + s.v(0.5);
    let position = Vec3::replicate(offset) + s.special(2.0);
    let rotation = s.rot();
    let shape = BoxShape::new(half_extent, 0.05, None).unwrap();
    let mut b = BodyCreationSettings::new(shape, position.into(), rotation, motion_type, ObjectLayer(0));
    if s.next(3) == 0 {
        b.allowed_dofs = EAllowedDOFs(1 + s.next(63) as u8);
    }
    b.linear_velocity = s.special(3.0);
    b.angular_velocity = s.special(3.0);
    Body::new(&b, &Layers).unwrap()
}

/// The little endian words that C++ hashes.
#[derive(Default)]
struct Log(Vec<u8>);

impl Log {
    fn u(&mut self, v: u32) {
        self.0.write_all(&v.to_le_bytes()).unwrap();
    }

    fn velocities(&mut self, b: &[BodyStep; 2]) {
        for v in b.iter().flat_map(|b| [b.get_linear_velocity(), b.get_angular_velocity()]) {
            (0..3).for_each(|i| self.u(v[i].canonical().to_bits()));
        }
    }

    fn poses(&mut self, b: &[BodyStep; 2]) {
        for b in b {
            let (position, rotation) = (b.get_center_of_mass_position(), b.get_rotation().get_xyzw());
            (0..3).for_each(|i| self.0.write_all(&position[i].canonical().to_le_bytes()).unwrap());
            (0..4).for_each(|i| self.u(rotation[i].canonical().to_bits()));
        }
    }
}

fn part<T: Case>(i: &mut In, o: &mut Out) {
    use EMotionType::{Dynamic as D, Kinematic as K, Static as S};
    for [type1, type2] in [[D, D], [D, K], [D, S], [K, D], [S, D]].into_iter().cycle().take(20) {
        let s = &mut Script(i.u32());
        let offset = if s.next(2) == 0 { 0.0 } else { 1000.0 };
        let (mut b1, mut b2) = (create(s, offset, type1), create(s, offset, type2));
        let (b1, b2) = (b1.as_mut(), b2.as_mut());
        let b = &[b1.as_step(), b2.as_step()];
        let mut log = Log::default();
        let mut c = T::default();
        if s.next(3) == 0 {
            let bytes: Vec<u8> = (0..c.save().len() / 4).flat_map(|_| s.lambda().to_le_bytes()).collect();
            c.restore(&bytes);
        }
        for _ in 0..2 {
            c.setup(s, b);
            log.u(c.is_active().into());
            let mut velocities = VelocityPair::load(b);
            c.warm(&mut velocities, [0.0, 0.5, 1.0, 1.0][s.next(4) as usize]);
            velocities.store(b);
            log.velocities(b);
            for _ in 0..3 {
                let mut velocities = VelocityPair::load(b);
                log.u(c.solve(s, &mut velocities).into());
                velocities.store(b);
                log.velocities(b);
            }
            log.0.extend(c.save());
            for _ in 0..2 {
                log.u(c.position(s, b).into());
                log.poses(b);
                c.setup(s, b);
            }
        }
        o.u32(log.0.len() as u32 / 4);
        o.u64(hash_bytes(&log.0, rustyjolt_core::HASH_SEED));
        c.save().chunks_exact(4).for_each(|l| o.u32(u32::from_le_bytes(l.try_into().unwrap())));
    }
}

#[test]
fn constraint_parts() {
    let g = Golden::load("phys.constraint_parts");
    g.check("spring", |i, o| {
        let s = &mut Script(i.u32());
        for _ in 0..4 {
            let Spring { delta_time: dt, bias, c, settings, .. } = Spring::new(s);
            let inv_mass = if s.next(8) == 0 { f32::MIN_POSITIVE } else { s.f(0.01, 5.0) };
            let (frequency, damping) = (std_max(settings.frequency, 0.0) + 0.5, settings.damping);
            let mut part = SpringPart::default();
            let mut log = |part: &SpringPart, effective_mass: f32| {
                o.f32(effective_mass);
                o.bool(part.is_active());
                o.f32s(&[part.get_bias(0.0), part.get_bias(3.0)]);
            };
            log(&part, 0.0);
            for calculate in [
                SpringPart::calculate_spring_properties_with_frequency_and_damping,
                SpringPart::calculate_spring_properties_with_stiffness_and_damping,
                SpringPart::calculate_spring_properties_with_mass_normalized_stiffness_and_damping,
            ] {
                let effective_mass = calculate(&mut part, dt, inv_mass, bias, c, frequency, damping);
                log(&part, effective_mass);
            }
            let mut effective_mass =
                part.clone().calculate_spring_properties_with_mass_normalized_stiffness_and_damping(
                    dt, inv_mass, bias, c, frequency, damping,
                );
            if settings.has_stiffness_or_damping() {
                effective_mass = part.calculate_spring_properties_with_settings(dt, inv_mass, bias, c, &settings);
            }
            log(&part, effective_mass);
            part.calculate_spring_properties_with_bias(bias);
            log(&part, effective_mass);
        }
    });
    g.check("axis", part::<Axis>);
    g.check("angle", part::<Angle>);
    g.check("point", part::<Point>);
    g.check("rotation_euler", part::<RotationEuler>);
    g.check("dual_axis", part::<DualAxis>);
    g.check("hinge_rotation", part::<HingeRotation>);
    g.check("inv_initial_orientation", |i, o| {
        let s = &mut Script(i.u32());
        for _ in 0..8 {
            let x1 = s.dir();
            let y1 = x1.get_normalized_perpendicular();
            let x2 = if s.next(2) == 0 { x1 } else { s.dir() };
            let y2 = x2.get_normalized_perpendicular() * if s.next(2) == 0 { -1.0 } else { 1.0 };
            for q in [
                RotationEulerConstraintPart::get_inv_initial_orientation_xy(x1, y1, x2, y2),
                RotationEulerConstraintPart::get_inv_initial_orientation_xz(x1, y1, x2, y2),
            ] {
                o.f32s(&[q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
            }
        }
    });
}
