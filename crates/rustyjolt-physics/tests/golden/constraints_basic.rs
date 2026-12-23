// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Point, fixed, distance and cone constraints.
//! `oracle/src/PhysConstraintsBasic.cpp` explains the script.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use crate::constraints_hinge::changed_body;
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Canonical, Golden, In, Out};
use std::any::TypeId;
use std::sync::Arc;

struct Script {
    seed: u32,
    center: Vec3,
}

impl Script {
    fn next(&mut self, max: u32) -> u32 {
        self.seed = self.seed.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.seed >> 8) % max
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

    fn points(&mut self) -> (EConstraintSpace, RVec3, RVec3) {
        let space = [EConstraintSpace::LocalToBodyCOM, EConstraintSpace::WorldSpace][self.next(2) as usize];
        let center = if space == EConstraintSpace::WorldSpace { self.center } else { Vec3::zero() };
        let point1 = center + self.special(1.5);
        let point2 = center + self.special(1.5);
        let point2 = if self.next(2) == 0 { point1 } else { point2 };
        (space, point1.into(), point2.into())
    }

    fn spring(&mut self) -> SpringSettings {
        use ESpringMode::*;
        let mode = [FrequencyAndDamping, StiffnessAndDamping, MassNormalizedStiffnessAndDamping][self.next(3) as usize];
        let scale = if mode == FrequencyAndDamping { 1.0 } else { 100.0 };
        let frequency = match self.next(6) {
            0..3 => 0.0,
            3 => -1.0,
            _ => scale * self.f(0.5, 10.0),
        };
        let damping = if self.next(3) == 0 { 0.0 } else { scale * self.f(0.1, 2.0) };
        SpringSettings::new(mode, frequency, damping)
    }
}

/// The little endian words that C++ hashes.
#[derive(Default)]
struct Log(Vec<u8>);

impl Log {
    fn u32(&mut self, v: u32) {
        self.0.extend(v.to_le_bytes());
    }

    fn f32s(&mut self, values: impl IntoIterator<Item = f32>) {
        values.into_iter().for_each(|v| self.u32(v.canonical().to_bits()));
    }

    fn velocities(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.u32(applied.into());
        for v in bodies.iter().flat_map(|b| [b.get_linear_velocity(), b.get_angular_velocity()]) {
            self.f32s([v[0], v[1], v[2]]);
        }
    }

    fn poses(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.u32(applied.into());
        for b in bodies {
            let (position, rotation) = (b.get_center_of_mass_position(), b.get_rotation());
            (0..3).for_each(|i| self.0.extend(position[i].canonical().to_le_bytes()));
            self.f32s([rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()]);
        }
    }

    fn mat44(&mut self, m: Mat44) {
        (0..4).for_each(|column| self.f32s((0..4).map(|row| m.get_column4(column)[row])));
    }
}

trait Case: TwoBodyConstraint + Sized {
    type Settings: TwoBodyConstraintSettings + Default;
    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self;
    fn fill(s: &mut Script, settings: &mut Self::Settings);
    fn change(&mut self, s: &mut Script, body1: BodyRef, body2: BodyRef);
    fn result(&self) -> Vec<f32>;
}

/// Three components each.
fn floats(vectors: &[Vec3]) -> Vec<f32> {
    vectors.iter().flat_map(|v| [v[0], v[1], v[2]]).collect()
}

impl Case for PointConstraint {
    type Settings = PointConstraintSettings;

    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self {
        Self::new(body1, body2, settings)
    }

    fn fill(s: &mut Script, o: &mut Self::Settings) {
        (o.space, o.point1, o.point2) = s.points();
    }

    fn change(&mut self, s: &mut Script, body1: BodyRef, body2: BodyRef) {
        let (space, point1, point2) = s.points();
        if s.next(2) == 0 {
            self.set_point1(space, point1, body1);
        } else {
            self.set_point2(space, point2, body2);
        }
    }

    fn result(&self) -> Vec<f32> {
        floats(&[self.get_total_lambda_position(), self.get_local_space_point1(), self.get_local_space_point2()])
    }
}

impl Case for FixedConstraint {
    type Settings = FixedConstraintSettings;

    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self {
        Self::new(body1, body2, settings)
    }

    fn fill(s: &mut Script, o: &mut Self::Settings) {
        (o.space, o.point1, o.point2) = s.points();
        o.auto_detect_point = s.next(2) == 0;
        o.axis_x1 = s.dir();
        o.axis_y1 = o.axis_x1.get_normalized_perpendicular();
        (o.axis_x2, o.axis_y2) = (o.axis_x1, o.axis_y1);
        match s.next(4) {
            0 => {
                o.axis_x2 = s.dir();
                o.axis_y2 = o.axis_x2.get_normalized_perpendicular();
            }
            1 => o.axis_y2 = o.axis_y1 * -1.0,
            _ => {}
        }
    }

    fn change(&mut self, _: &mut Script, _: BodyRef, _: BodyRef) {}

    fn result(&self) -> Vec<f32> {
        floats(&[self.get_total_lambda_position(), self.get_total_lambda_rotation()])
    }
}

fn distances(s: &mut Script) -> (f32, f32) {
    let kind = s.next(8);
    let (a, b) = (s.f(0.0, 2.0), s.f(0.0, 2.0));
    let (min, max) = (std_min(a, b), std_max(a, b));
    match kind {
        0 | 1 => (-1.0, -1.0),
        2 => (min, 5.0),
        3 => (0.0, 0.0),
        4 => (-1.0, 5.0),
        5 => (a, -1.0),
        6 => (min, min),
        _ => (min, max),
    }
}

impl Case for DistanceConstraint {
    type Settings = DistanceConstraintSettings;

    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self {
        Self::new(body1, body2, settings)
    }

    fn fill(s: &mut Script, o: &mut Self::Settings) {
        (o.space, o.point1, o.point2) = s.points();
        (o.min_distance, o.max_distance) = distances(s);
        o.limits_spring_settings = s.spring();
    }

    fn change(&mut self, s: &mut Script, _: BodyRef, _: BodyRef) {
        match s.next(3) {
            0 => {
                let (min, max) = distances(s);
                let min = std_max(min, 0.0);
                self.set_distance(min, std_max(max, min));
            }
            1 => self.set_limits_spring_settings(s.spring()),
            _ => self.get_limits_spring_settings_mut().frequency = 0.0,
        }
    }

    fn result(&self) -> Vec<f32> {
        let frequency = self.get_limits_spring_settings().frequency;
        vec![self.get_total_lambda_position(), self.get_min_distance(), self.get_max_distance(), frequency]
    }
}

fn cone_angle(s: &mut Script) -> f32 {
    let kind = s.next(5);
    let angle = s.f(0.0, 1.5);
    [0.0, JPH_PI, angle, angle, angle][kind as usize]
}

impl Case for ConeConstraint {
    type Settings = ConeConstraintSettings;

    fn create(body1: BodyRef, body2: BodyRef, settings: &Self::Settings) -> Self {
        Self::new(body1, body2, settings)
    }

    fn fill(s: &mut Script, o: &mut Self::Settings) {
        (o.space, o.point1, o.point2) = s.points();
        o.twist_axis1 = s.dir();
        o.twist_axis2 = match s.next(5) {
            0 => o.twist_axis1,
            1 => o.twist_axis1 * -1.0,
            2 => (o.twist_axis1 + s.v(0.2)).normalized(),
            _ => s.dir(),
        };
        o.half_cone_angle = cone_angle(s);
    }

    fn change(&mut self, s: &mut Script, _: BodyRef, _: BodyRef) {
        self.set_half_cone_angle(cone_angle(s));
    }

    fn result(&self) -> Vec<f32> {
        let mut result = floats(&[self.get_total_lambda_position()]);
        result.extend([self.get_total_lambda_rotation(), self.get_cos_half_cone_angle()]);
        result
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

/// `oracle/src/OffsetShape.h` explains the shapes.
pub fn offset_shape(kind: u32, half_extent: Vec3) -> Shape {
    if kind == 2 {
        let e = 2.0 * half_extent;
        let (x, y, z) = (e.get_x(), e.get_y(), e.get_z());
        let points = [Vec3::zero(), Vec3::new(x, 0.0, 0.0), Vec3::new(0.0, y, 0.0), Vec3::new(0.0, 0.0, z)];
        return ConvexHullShapeSettings::new(points.into(), DEFAULT_CONVEX_RADIUS, None).create().unwrap();
    }
    let cube: Shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    if kind != 1 {
        return cube;
    }
    OffsetCenterOfMassShape::new(cube, Vec3::new(0.5, -0.25, 0.75) * half_extent).unwrap().into()
}

fn body(s: &mut Script, at: bool, no_mass: bool, motion_type: EMotionType) -> Body {
    let half_extent = Vec3::replicate(1.0) + s.v(0.5);
    let (mut position, mut rotation, mut shape) = (s.center + s.special(2.0), s.rot(), s.next(4));
    if at {
        (position, rotation, shape) = (s.center, Quat::identity(), 0);
    }
    let mut b = BodyCreationSettings::new(
        offset_shape(shape, half_extent),
        position.into(),
        rotation,
        motion_type,
        ObjectLayer(0),
    );
    b.allow_dynamic_or_kinematic = s.next(2) == 0;
    let (dofs, any) = (s.next(6), 1 + s.next(63));
    match dofs {
        0 => b.allowed_dofs = EAllowedDOFs(if no_mass { any } else { any | 1 } as u8),
        1 if no_mass => b.allowed_dofs = EAllowedDOFs::ROTATION_X | EAllowedDOFs::ROTATION_Y | EAllowedDOFs::ROTATION_Z,
        _ => {}
    }
    b.linear_velocity = s.special(3.0);
    b.angular_velocity = s.special(3.0);
    Body::new(&b, &Layers).unwrap()
}

fn case<C: Case>(mut s: Script, o: &mut Out, all: Bodies, ids: [BodyID; 2]) {
    let s = &mut s;
    let bodies = &ids.map(|id| all.get_or_fixed_to_world(id));
    let (body1, body2) = (*bodies[0], *bodies[1]);
    let mut settings = C::Settings::default();
    *settings.base_mut() = ConstraintSettingsBase {
        enabled: s.next(2) == 0,
        constraint_priority: s.next(1000),
        num_velocity_steps_override: s.next(256),
        num_position_steps_override: s.next(256),
        ..Default::default()
    };
    C::fill(s, &mut settings);
    let mut c = C::create(body1, body2, &settings);
    assert_eq!([c.get_body1(), c.get_body2()], ids);

    let mut log = Log::default();
    log.mat44(c.get_constraint_to_body1_matrix());
    log.mat44(c.get_constraint_to_body2_matrix());
    log.u32(c.get_sub_type() as u32);
    log.f32s(c.result());
    for _ in 0..3 {
        match s.next(10) {
            0..3 => c.change(s, body1, body2),
            change @ 3..5 => {
                let delta = s.v(0.5);
                c.notify_shape_changed(ids[change as usize - 3], delta);
                c.notify_shape_changed(BodyID::new(7), delta); // Another body
            }
            5 => c.reset_warm_start(),
            6 => {
                let mut state = StateRecorder::default();
                c.save_state(&mut state).unwrap();
                c = C::create(body1, body2, &settings);
                c.restore_state(&mut state).unwrap();
            }
            _ => {}
        }

        let delta_time = if s.next(2) == 0 { 1.0 / 60.0 } else { 1.0 / 30.0 };
        c.setup_velocity_constraint(all, delta_time);
        c.warm_start_velocity_constraint(all, if s.next(2) == 0 { 1.0 } else { 0.5 });
        log.velocities(false, bodies);
        for _ in 0..3 {
            log.velocities(c.solve_velocity_constraint(all, delta_time), bodies);
        }
        log.f32s(c.result());
        for _ in 0..2 {
            log.poses(c.solve_position_constraint(all, delta_time, 0.2), bodies);
        }
        let mut state = StateRecorder::default();
        c.save_state(&mut state).unwrap();
        log.u32(state.get_data().len() as u32);
        log.0.extend(hash_bytes(state.get_data(), HASH_SEED).to_le_bytes());
    }
    o.u32(log.0.len() as u32 / 4);
    o.u64(hash_bytes(&log.0, HASH_SEED));
    o.f32s(&c.result());
    let mut data = Vec::new();
    c.get_constraint_settings().unwrap().save_binary_state(&mut data).unwrap();
    o.u32(data.len() as u32);
    o.u64(hash_bytes(&data, HASH_SEED));
}

fn cases<C: Case>(i: &mut In, o: &mut Out) {
    use EMotionType::{Dynamic, Kinematic, Static};
    const D: Option<EMotionType> = Some(Dynamic);
    const K: Option<EMotionType> = Some(Kinematic);
    const S: Option<EMotionType> = Some(Static);
    const PAIRS: [[Option<EMotionType>; 2]; 7] = [[D, D], [D, K], [D, S], [K, D], [S, D], [None, D], [D, None]];
    for pair in PAIRS.into_iter().cycle().take(21) {
        let mut s = Script { seed: i.u32(), center: Vec3::zero() };
        if s.next(2) == 0 {
            s.center = Vec3::replicate(1000.0);
        }
        let at = s.next(4) == 0;
        let no_mass = TypeId::of::<C>() == TypeId::of::<FixedConstraint>();
        let manager = BodyManager::new(2, 0, Arc::new(Layers));
        let mut add = |motion_type| manager.add_body(body(&mut s, at, no_mass, motion_type)).ok().unwrap();
        let ids = pair.map(|motion_type| motion_type.map_or(BodyID::INVALID, &mut add));
        case::<C>(s, o, manager.lock_all_bodies().bodies(), ids);
    }
}

#[test]
fn constraints_basic() {
    let g = Golden::load("phys.constraints_basic");
    g.check("point", cases::<PointConstraint>);
    g.check("fixed", cases::<FixedConstraint>);
    g.check("distance", cases::<DistanceConstraint>);
    g.check("cone", cases::<ConeConstraint>);
    g.check("point_changed_body", |i, o| {
        changed_body(i, o, |b1, b2| PointConstraint::new(b1, b2, &Default::default()))
    });
    g.check("fixed_changed_body", |i, o| {
        changed_body(i, o, |b1, b2| FixedConstraint::new(b1, b2, &Default::default()))
    });
    g.check("distance_changed_body", |i, o| {
        changed_body(i, o, |b1, b2| DistanceConstraint::new(b1, b2, &Default::default()))
    });
    g.check("cone_changed_body", |i, o| changed_body(i, o, |b1, b2| ConeConstraint::new(b1, b2, &Default::default())));
}
