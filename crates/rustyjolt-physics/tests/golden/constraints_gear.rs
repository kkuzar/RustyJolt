// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Gear, rack and pinion, and pulley constraints and their parts. `oracle/src/PhysConstraintsGear.cpp` explains the script.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use rustyjolt_testkit::{Canonical, Golden, In, Out, canonical_state};
use std::cell::Cell;
use std::io::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;

use EMotionType::{Dynamic as D, Kinematic as K, Static as S};

#[derive(Default)]
struct Script(Cell<u32>);

impl Script {
    fn next(&self, max: u32) -> u32 {
        self.0.set(self.0.get().wrapping_mul(1664525).wrapping_add(1013904223));
        (self.0.get() >> 8) % max
    }

    fn f(&self, min: f32, max: f32) -> f32 {
        min + (max - min) * (self.next(1 << 24) as f32 / 16777216.0)
    }

    fn v(&self, max: f32) -> Vec3 {
        let (x, y, z) = (self.f(-max, max), self.f(-max, max), self.f(-max, max));
        Vec3::new(x, y, z)
    }

    fn dir(&self) -> Vec3 {
        if self.next(3) == 0 {
            return Vec3::axis_y();
        }
        let v = self.v(1.0);
        if v.length_sq() > 0.01 { v.normalized() } else { Vec3::axis_x() }
    }

    fn rot(&self) -> Quat {
        if self.next(4) == 0 {
            return Quat::identity();
        }
        let axis = self.dir();
        Quat::rotation(axis, self.f(-3.0, 3.0))
    }

    fn special(&self, max: f32) -> Vec3 {
        let v = self.v(max);
        match self.next(6) {
            0 => Vec3::zero(),
            1 => Vec3::replicate(-0.0),
            2 => Vec3::new(v.get_x(), 0.0, -0.0),
            _ => v,
        }
    }

    fn ratio(&self) -> f32 {
        const RATIOS: [f32; 11] = [0.0, -0.0, 1.0, -1.0, 1.0e-3, 40.0, -40.0, 1.0e4, 1.0e10, -1.0e25, 1.0e25];
        let kind = self.next(22);
        let v = self.f(-4.0, 4.0);
        RATIOS.get(kind as usize).copied().unwrap_or(v)
    }

    fn lambda(&self) -> f32 {
        let kind = self.next(5);
        let v = self.f(-5.0, 5.0);
        [0.0, -0.0].get(kind as usize).copied().unwrap_or(v)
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

/// The script, the bodies and the little endian words that C++ hashes.
struct Case {
    s: Script,
    plain: bool,
    offset: f32,
    /// The body that `part!` changes.
    changed: Option<usize>,
    manager: BodyManager,
    ids: Vec<BodyID>,
    log: Vec<u8>,
}

impl Case {
    fn new(seed: u32) -> Self {
        let s = Script(Cell::new(seed));
        let plain = s.next(8) == 0;
        let offset = if s.next(3) == 0 { 1000.0 } else { 0.0 };
        let manager = BodyManager::new(4, 0, Arc::new(Layers));
        Self { s, plain, offset, changed: None, manager, ids: Vec::new(), log: Vec::new() }
    }

    fn add(&mut self, motion_type: EMotionType) -> BodyID {
        let s = &self.s;
        let half_extent = Vec3::replicate(1.0) + s.v(0.5);
        let mut shape: Shape = BoxShape::new(half_extent, 0.05, None).unwrap().into();
        let offset = s.v(0.5);
        if s.next(2) == 0 {
            shape = OffsetCenterOfMassShape::new(shape, offset).unwrap().into();
        }
        let position = Vec3::replicate(self.offset) + s.special(2.0);
        let rotation = s.rot();
        let rotation = if self.plain { Quat::identity() } else { rotation };
        let mut b = BodyCreationSettings::new(shape, position.into(), rotation, motion_type, ObjectLayer(0));
        match s.next(6) {
            0 => b.allowed_dofs = EAllowedDOFs(1 + s.next(63) as u8),
            1 => b.allowed_dofs = EAllowedDOFs(56),
            _ => {}
        }
        b.linear_velocity = s.special(3.0);
        b.angular_velocity = s.special(3.0);
        self.ids.push(self.manager.add_body(Body::new(&b, &Layers).unwrap()).ok().unwrap());
        self.ids[self.ids.len() - 1]
    }

    fn add_world(&mut self) -> BodyID {
        self.ids.push(BodyID::INVALID);
        BodyID::INVALID
    }

    fn add_frame(&mut self) -> BodyID {
        match self.s.next(4) {
            0 => self.add_world(),
            kind => self.add([S, K, D][kind as usize - 1]),
        }
    }

    fn with_bodies<R>(&self, ids: [BodyID; 2], f: impl FnOnce(Bodies, &[BodyStep; 2]) -> R) -> R {
        let lock = self.manager.lock_all_bodies();
        f(lock.bodies(), &ids.map(|id| lock.bodies().get_or_fixed_to_world(id)))
    }

    fn u(&mut self, v: u32) {
        self.log.write_all(&v.to_le_bytes()).unwrap();
    }

    fn f(&mut self, v: f32) {
        self.u(if v.is_nan() { 0x7fc00000 } else { v.to_bits() });
    }

    fn vec3(&mut self, v: Vec3) {
        (0..3).for_each(|i| self.f(v[i]));
    }

    fn velocities(&mut self, applied: bool) {
        self.u(applied.into());
        for id in self.ids.clone() {
            let [v, w] = self.with_bodies([id; 2], |_, [b, _]| [b.get_linear_velocity(), b.get_angular_velocity()]);
            self.vec3(v);
            self.vec3(w);
        }
    }

    fn poses(&mut self, applied: bool) {
        self.u(applied.into());
        for id in self.ids.clone() {
            let (position, rotation) =
                self.with_bodies([id; 2], |_, [b, _]| (b.get_center_of_mass_position(), b.get_rotation().get_xyzw()));
            (0..3).for_each(|i| self.log.write_all(&position[i].canonical().to_le_bytes()).unwrap());
            (0..4).for_each(|i| self.f(rotation[i]));
        }
    }

    /// Makes the changed body static, or dynamic with another velocity and mass.
    fn change_body(&self, motion_type: EMotionType) {
        let mut lock = self.manager.lock_all_bodies();
        let mut body = lock.body_mut(self.ids[self.changed.unwrap()]).unwrap();
        body.set_motion_type(motion_type);
        if motion_type == D {
            let (v, w) = (self.s.v(3.0), self.s.v(3.0));
            body.as_step().set_linear_velocity(v);
            body.as_step().set_angular_velocity(w);
            body.set_inverse_mass(0.01);
        }
    }

    fn bytes(&mut self, bytes: &[u8]) {
        self.u(bytes.len() as u32);
        self.log.extend(hash_bytes(bytes, HASH_SEED).to_le_bytes());
    }

    fn step(&mut self, c: &mut dyn Constraint) {
        const NONE: [BodyID; 2] = [BodyID::INVALID; 2];
        const DELTA_TIME: f32 = 1.0 / 60.0;
        let ratio = if self.s.next(4) == 0 { 0.5 } else { 1.0 };
        self.with_bodies(NONE, |all, _| {
            c.setup_velocity_constraint(all, DELTA_TIME);
            c.warm_start_velocity_constraint(all, ratio);
        });
        self.velocities(false);
        for _ in 0..3 {
            let applied = self.with_bodies(NONE, |all, _| c.solve_velocity_constraint(all, DELTA_TIME));
            self.velocities(applied);
        }
        for _ in 0..2 {
            let applied = self.with_bodies(NONE, |all, _| c.solve_position_constraint(all, DELTA_TIME, 0.2));
            self.poses(applied);
        }
        let mut state = StateRecorder::default();
        c.save_state(&mut state).unwrap();
        self.bytes(&canonical_state(state.get_data()));
    }

    fn end(&mut self, c: &dyn TwoBodyConstraint) {
        for m in [c.get_constraint_to_body1_matrix(), c.get_constraint_to_body2_matrix()] {
            (0..4).for_each(|column| (0..4).for_each(|row| self.f(m.get_column4(column)[row])));
        }
        let mut bytes = Vec::new();
        c.get_constraint_settings().unwrap().save_binary_state(&mut bytes).unwrap();
        self.bytes(&bytes);
    }

    fn space_and_base(&self) -> (EConstraintSpace, TwoBodyConstraintSettingsBase) {
        let space = [EConstraintSpace::LocalToBodyCOM, EConstraintSpace::WorldSpace][self.s.next(2) as usize];
        let constraint_priority = self.s.next(1000);
        let enabled = self.s.next(2) != 0;
        let base = ConstraintSettingsBase { constraint_priority, enabled, ..Default::default() };
        (space, TwoBodyConstraintSettingsBase { base })
    }
}

type CaseFn<'a> = &'a dyn Fn(&mut Case, u32) -> f32;

fn run(i: &mut In, o: &mut Out, count: u32, f: impl Fn(&mut Case, u32) -> f32) {
    for n in 0..count {
        let mut case = Case::new(i.u32());
        let lambda = f(&mut case, n);
        o.u32(case.log.len() as u32 / 4);
        o.u64(hash_bytes(&case.log, HASH_SEED));
        o.f32(lambda);
    }
}

/// Two steps of a part. The functions have the same names and other arguments. `static_setup`: a changed body also has a setup
/// while it is static.
macro_rules! part {
    ($c:expr, $ids:expr, $part:expr, $static_setup:expr, ($($setup:expr),*), ($($warm:expr),*), ($($solve:expr),*), ($($position:expr),*)) => {{
        let (c, ids, mut part) = ($c, $ids, $part);
        if c.s.next(3) == 0 {
            let bytes = c.s.lambda().to_le_bytes();
            part.restore_state(&mut StreamIn::without_factory(&mut &bytes[..])).unwrap();
            let mut saved = Vec::new();
            part.save_state(&mut saved).unwrap();
            assert_eq!(saved, bytes);
        }
        for step in 0..2 {
            let changed = step == 1 && c.changed.is_some();
            if changed {
                c.change_body(S);
            }
            if !changed || $static_setup {
                c.with_bodies(ids, |_, b| part.calculate_constraint_properties(b, $($setup),*));
            }
            if changed {
                if $static_setup {
                    let applied = c.with_bodies(ids, |_, b| {
                        let mut velocities = VelocityPair::load(b);
                        let applied = part.solve_velocity_constraint(&mut velocities, $($solve),*);
                        velocities.store(b);
                        applied
                    });
                    c.velocities(applied);
                }
                c.change_body(D);
            }
            c.u(part.is_active().into());
            c.f(part.get_total_lambda());
            let ratio = if c.s.next(3) == 0 { 0.5 } else { 1.0 };
            c.with_bodies(ids, |_, b| {
                let mut velocities = VelocityPair::load(b);
                part.warm_start(&mut velocities, $($warm,)* ratio);
                velocities.store(b);
            });
            c.velocities(false);
            for _ in 0..3 {
                let applied = c.with_bodies(ids, |_, b| {
                    let mut velocities = VelocityPair::load(b);
                    let applied = part.solve_velocity_constraint(&mut velocities, $($solve),*);
                    velocities.store(b);
                    applied
                });
                c.velocities(applied);
            }
            c.f(part.get_total_lambda());
            for _ in 0..2 {
                let error = if c.s.next(4) == 0 { 0.0 } else { c.s.f(-0.3, 0.3) };
                let applied = c.with_bodies(ids, |_, b| part.solve_position_constraint(b, $($position,)* error, 0.2));
                c.poses(applied);
                c.with_bodies(ids, |_, b| part.calculate_constraint_properties(b, $($setup),*));
            }
        }
        part.get_total_lambda()
    }};
}

fn independent_axis_part(c: &mut Case, type1: EMotionType, type2: EMotionType) -> f32 {
    let ids = [c.add(type1), c.add(type2)];
    let (n1, n2) = (c.s.dir(), c.s.dir());
    let (r1, r2) = (c.s.special(2.0), c.s.special(2.0));
    let ratio = c.s.ratio();
    let kind = c.s.next(4);
    let limit = c.s.f(0.0, 5.0);
    let (min, max) = [(0.0, f32::MAX), (-limit, limit), (-f32::MAX, 0.0), (-f32::MAX, f32::MAX)][kind as usize];
    let part = IndependentAxisConstraintPart::default();
    // Each setup has other points, so that an old value is seen
    let setup = Cell::new(0.0);
    let scale = || {
        setup.set(setup.get() + 1.0);
        setup.get()
    };
    part!(
        c,
        ids,
        part,
        true,
        (scale() * r1, n1, setup.get() * r2, n2, ratio),
        (n1, n2, ratio),
        (n1, n2, ratio, min, max),
        (n1, n2, ratio)
    )
}

fn gear_part(c: &mut Case) -> f32 {
    let ids = [c.add(D), c.add(D)];
    let (a1, a2, ratio) = (c.s.dir(), c.s.dir(), c.s.ratio());
    part!(c, ids, GearConstraintPart::default(), false, (a1, a2, ratio), (), (a1, a2, ratio), ())
}

fn rack_and_pinion_part(c: &mut Case) -> f32 {
    let ids = [c.add(D), c.add(D)];
    let (a1, a2, ratio) = (c.s.dir(), c.s.dir(), c.s.ratio());
    part!(c, ids, RackAndPinionConstraintPart::default(), false, (a1, a2, ratio), (), (a1, a2, ratio), ())
}

#[test]
fn gear_parts() {
    let g = Golden::load("phys.gear_parts");
    g.check("gear", |i, o| run(i, o, 20, |c, _| gear_part(c)));
    g.check("rack_and_pinion", |i, o| run(i, o, 20, |c, _| rack_and_pinion_part(c)));
    g.check("independent_axis", |i, o| {
        run(i, o, 21, |c, n| independent_axis_part(c, [D, D, S][n as usize % 3], [D, S, D][n as usize % 3]));
    });
    let changed_body = |name, f: fn(&mut Case) -> f32| {
        g.check(name, |i, o| {
            run(i, o, 4, |c, n| {
                c.changed = Some(n as usize % 2);
                f(c)
            });
        });
    };
    changed_body("changed_body_gear", gear_part);
    changed_body("changed_body_rack_and_pinion", rack_and_pinion_part);
    changed_body("changed_body_independent_axis", |c| independent_axis_part(c, D, D));
}

/// A part that was active stops when it gets bodies that it cannot move.
#[test]
fn gear_parts_become_inactive() {
    let manager = BodyManager::new(4, 0, Arc::new(Layers));
    // Two free bodies, one that only moves and one that only rotates
    let [free1, free2, moves, rotates] =
        [EAllowedDOFs::ALL, EAllowedDOFs::ALL, EAllowedDOFs(7), EAllowedDOFs(56)].map(|dofs| {
            let shape = SphereShape::new(0.5, None).unwrap();
            let mut b = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), D, ObjectLayer(0));
            b.allowed_dofs = dofs;
            manager.add_body(Body::new(&b, &Layers).unwrap()).ok().unwrap()
        });
    let lock = manager.lock_all_bodies();
    let pair = |id1, id2| [id1, id2].map(|id| lock.bodies().get_or_fixed_to_world(id));
    let (axis, zero) = (Vec3::axis_x(), Vec3::zero());
    let mut gear = GearConstraintPart::default();
    let mut rack = RackAndPinionConstraintPart::default();
    let mut independent = IndependentAxisConstraintPart::default();
    for (active, gears, racks, others) in [
        (true, [free1, free2], [free1, free2], [free1, free2]),
        (false, [moves, moves], [moves, rotates], [rotates, rotates]),
    ] {
        gear.calculate_constraint_properties(&pair(gears[0], gears[1]), axis, axis, 1.0);
        rack.calculate_constraint_properties(&pair(racks[0], racks[1]), axis, axis, 1.0);
        independent.calculate_constraint_properties(&pair(others[0], others[1]), zero, axis, zero, axis, 1.0);
        assert_eq!([gear.is_active(), rack.is_active(), independent.is_active()], [active; 3]);
    }
}

/// The bodies, points and axes of a hinge or slider between a frame and a body.
fn reference(c: &mut Case, axis: Vec3, body: BodyID) -> ([BodyID; 2], [RVec3; 2], [Vec3; 2]) {
    let frame = c.add_frame();
    let points = [(); 2].map(|()| (Vec3::replicate(c.offset) + c.s.special(2.0)).into());
    let normal1 = axis.get_normalized_perpendicular();
    let angle = c.s.f(-3.0, 3.0);
    let normal2 = if c.plain { normal1 } else { Quat::rotation(axis, angle) * normal1 };
    let ids = if c.s.next(3) == 0 { [body, frame] } else { [frame, body] };
    (ids, points, [normal1, normal2])
}

fn hinge(c: &mut Case, axis: Vec3, body: BodyID) -> HingeConstraint {
    let (ids, [point1, point2], [normal_axis1, normal_axis2]) = reference(c, axis, body);
    let (hinge_axis1, hinge_axis2) = (axis, axis);
    let settings = HingeConstraintSettings {
        point1,
        hinge_axis1,
        normal_axis1,
        point2,
        hinge_axis2,
        normal_axis2,
        ..Default::default()
    };
    c.with_bodies(ids, |_, [b1, b2]| HingeConstraint::new(**b1, **b2, &settings))
}

fn slider(c: &mut Case, axis: Vec3, body: BodyID) -> SliderConstraint {
    let (ids, [point1, point2], [normal_axis1, normal_axis2]) = reference(c, axis, body);
    let (slider_axis1, slider_axis2) = (axis, axis);
    let settings = SliderConstraintSettings {
        point1,
        slider_axis1,
        normal_axis1,
        point2,
        slider_axis2,
        normal_axis2,
        ..Default::default()
    };
    c.with_bodies(ids, |_, [b1, b2]| SliderConstraint::new(**b1, **b2, &settings))
}

/// Three steps of a gear or a rack and pinion.
fn gear<C: TwoBodyConstraint, R: Constraint>(
    c: &mut Case,
    create: impl Fn(&[BodyStep; 2], (EConstraintSpace, TwoBodyConstraintSettingsBase), [Vec3; 2], f32) -> C,
    create_reference: impl Fn(&mut Case, Vec3, BodyID) -> R,
    set_constraints: impl Fn(&mut C, Option<&HingeConstraint>, Option<&R>),
    get_total_lambda: impl Fn(&C) -> f32,
) -> f32 {
    let ids = [c.add(D), c.add(D)];
    let base = c.space_and_base();
    let axes = [c.s.dir(), c.s.dir()];
    let ratio = c.s.ratio();
    let mut r1 = hinge(c, axes[0], ids[0]);
    let mut r2 = create_reference(c, axes[1], ids[1]);
    let references = c.s.next(8);
    let create = |c: &Case, r1: &HingeConstraint, r2: &R| {
        let mut constraint = c.with_bodies(ids, |_, b| create(b, base.clone(), axes, ratio));
        if references != 0 {
            let (r1, r2) = ((references != 1).then_some(r1), (references != 2).then_some(r2));
            set_constraints(&mut constraint, r1, r2);
        }
        constraint
    };
    let mut constraint = create(c, &r1, &r2);
    for _ in 0..3 {
        match c.s.next(6) {
            0 => constraint.reset_warm_start(),
            1 => {
                constraint = create(c, &r1, &r2);
                let mut state = StateRecorder::default();
                (c.s.next(2) != 0).save_binary_state(&mut state).unwrap();
                c.s.lambda().save_binary_state(&mut state).unwrap();
                constraint.restore_state(&mut state).unwrap();
            }
            2 => {
                let id = c.ids[c.s.next(4) as usize];
                let delta = c.s.v(0.5);
                constraint.notify_shape_changed(id, delta);
                r1.notify_shape_changed(id, delta);
                r2.notify_shape_changed(id, delta);
            }
            3 => set_constraints(&mut constraint, None, None),
            _ => {}
        }
        c.step(&mut constraint);
    }
    c.end(&constraint);
    get_total_lambda(&constraint)
}

fn pulley(c: &mut Case, type1: Option<EMotionType>, type2: Option<EMotionType>) -> f32 {
    let ids = [type1, type2].map(|motion_type| match motion_type {
        Some(motion_type) => c.add(motion_type),
        None => c.add_world(),
    });
    let (space, base) = c.space_and_base();
    let [(body_point1, fixed_point1), (body_point2, fixed_point2)] = ids.map(|id| {
        let point = c.s.special(1.5);
        let to_fixed = c.s.v(4.0);
        let kind = c.s.next(4);
        let (point, world) = c.with_bodies([id; 2], |_, [b, _]| {
            if space == EConstraintSpace::LocalToBodyCOM {
                let point = RVec3::from(point);
                (point, b.get_center_of_mass_transform() * point)
            } else {
                let point = b.get_center_of_mass_position() + point;
                (point, point)
            }
        });
        (point, if kind == 0 { world } else { world + to_fixed })
    });
    let ratio = c.s.ratio();
    let length = c.s.next(6);
    let (a, b) = (c.s.f(0.0, 4.0), c.s.f(0.0, 4.0));
    let settings = PulleyConstraintSettings {
        base,
        space,
        body_point1,
        fixed_point1,
        body_point2,
        fixed_point2,
        ratio,
        min_length: [0.0, 0.0, -1.0, -1.0].get(length as usize).copied().unwrap_or(sse_min(a, b)),
        max_length: if length.is_multiple_of(2) { -1.0 } else { sse_max(a, b) },
    };
    let create = |c: &Case| c.with_bodies(ids, |_, [b1, b2]| PulleyConstraint::new(**b1, **b2, &settings));
    let result = |c: &mut Case, p: &PulleyConstraint| {
        c.f(p.get_current_length());
        c.f(p.get_min_length());
        c.f(p.get_max_length());
        c.f(p.get_total_lambda_position());
    };
    let mut constraint = create(c);
    result(c, &constraint);
    for _ in 0..3 {
        match c.s.next(7) {
            0 => constraint.reset_warm_start(),
            1 => {
                constraint = create(c);
                let mut state = StateRecorder::default();
                (c.s.next(2) != 0).save_binary_state(&mut state).unwrap();
                c.s.lambda().save_binary_state(&mut state).unwrap();
                c.s.dir().save_binary_state(&mut state).unwrap();
                c.s.dir().save_binary_state(&mut state).unwrap();
                constraint.restore_state(&mut state).unwrap();
            }
            2 => {
                let id = ids[c.s.next(2) as usize];
                constraint.notify_shape_changed(id, c.s.v(0.5));
            }
            3 | 4 => {
                let current = std_max(constraint.get_current_length(), 0.0);
                let kind = c.s.next(5);
                let d = c.s.f(0.0, 1.0);
                let below = std_max(current - d, 0.0);
                let min_length = [current, current, below, current + d, 0.0][kind as usize];
                let above = current + 2.0 * d;
                constraint.set_length(min_length, [current, above, current, above, below][kind as usize]);
            }
            _ => {}
        }
        c.step(&mut constraint);
        result(c, &constraint);
    }
    c.end(&constraint);
    constraint.get_total_lambda_position()
}

#[test]
fn constraints_gear() {
    let g = Golden::load("phys.constraints_gear");
    g.check("gear", |i, o| {
        run(i, o, 20, |c, _| {
            gear(
                c,
                |[b1, b2], (space, base), [hinge_axis1, hinge_axis2], ratio| {
                    let settings = GearConstraintSettings { base, space, hinge_axis1, hinge_axis2, ratio };
                    GearConstraint::new(**b1, **b2, &settings)
                },
                hinge,
                |c, r1, r2| c.set_constraints(r1.map(|c| c.get_reference()), r2.map(|c| c.get_reference())),
                GearConstraint::get_total_lambda,
            )
        });
    });
    g.check("rack_and_pinion", |i, o| {
        run(i, o, 20, |c, _| {
            gear(
                c,
                |[b1, b2], (space, base), [hinge_axis, slider_axis], ratio| {
                    let settings = RackAndPinionConstraintSettings { base, space, hinge_axis, slider_axis, ratio };
                    RackAndPinionConstraint::new(**b1, **b2, &settings)
                },
                slider,
                |c, r1, r2| c.set_constraints(r1.map(|c| c.get_reference()), r2.map(|c| c.get_reference())),
                RackAndPinionConstraint::get_total_lambda,
            )
        });
    });
    g.check("pulley", |i, o| {
        const TYPES: [[Option<EMotionType>; 2]; 5] =
            [[Some(D), Some(D)], [Some(D), Some(S)], [Some(S), Some(D)], [None, Some(D)], [Some(D), None]];
        run(i, o, 20, |c, n| {
            let [type1, type2] = TYPES[n as usize % 5];
            pulley(c, type1, type2)
        });
    });
}

/// Debug builds assert that no body is kinematic, and release builds use its mass as C++ does.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn gear_kinematic() {
    let part = |c: &mut Case, n: u32| independent_axis_part(c, [K, D][n as usize % 2], [D, K][n as usize % 2]);
    let constraint = |c: &mut Case, n: u32| pulley(c, Some([K, D][n as usize % 2]), Some([D, K][n as usize % 2]));
    let g = (!cfg!(debug_assertions)).then(|| Golden::load("phys.gear_kinematic"));
    let functions: [(_, CaseFn); 2] = [("independent_axis", &part), ("pulley", &constraint)];
    for (name, f) in functions {
        if let Some(g) = &g {
            g.check(name, |i, o| run(i, o, 4, f));
            continue;
        }
        for n in 0..2 {
            let f = AssertUnwindSafe(|| f(&mut Case::new(1), n));
            assert!(catch_unwind(f).is_err(), "{name} {n}");
        }
    }
}
