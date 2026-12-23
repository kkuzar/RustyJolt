// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Paths and path constraints. `oracle/src/PhysConstraintsPath.cpp` has the cases.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use crate::constraints_hinge::{motor_settings, motor_state, put_mat44};
use crate::{put, vec3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::save_object;
use rustyjolt_testkit::{Canonical, Golden, In, Out, canonical_state};
use std::sync::Arc;

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn path(i: &mut In) -> Arc<PathConstraintPathHermite> {
    let mut path = PathConstraintPathHermite { is_looping: i.u32() != 0, ..Default::default() };
    let mut previous = Vec3::zero();
    for n in 0..i.u32() {
        let mut position = vec3(i) * Vec3::new(1.0, 0.2, 1.0);
        if !path.is_looping && n > 0 && i.u32() == 0 {
            position = previous;
        }
        let mut tangent = vec3(i);
        tangent.set_component(1, 0.25 * tangent.get_y());
        path.add_point(position, tangent, Vec3::new(0.0, 1.0, 0.0) + vec3(i));
        previous = position;
    }
    Arc::new(path)
}

fn put_point(path: &dyn PathConstraintPath, fraction: f32, o: &mut Out) -> Vec3 {
    let p = path.get_point_on_path(fraction);
    [p.position, p.tangent, p.normal, p.binormal].into_iter().for_each(|v| put(o, v));
    p.position
}

fn put_hash(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    o.u64(hash_bytes(bytes, HASH_SEED));
}

/// The paths of small integers of `sGrid`.
fn grid(i: &mut In, o: &mut Out) {
    let point = |i: &mut In| {
        let (x, y, z) = (i.i32(), i.i32(), i.i32());
        Vec3::new(x as f32, y as f32, z as f32)
    };
    let mut path = PathConstraintPathHermite::default();
    for _ in 0..i.u32() {
        let position = point(i);
        let tangent = 2.0 * point(i);
        path.add_point(position, tangent, Vec3::axis_y());
    }
    for _ in 0..4 {
        o.f32(path.get_closest_point(0.5 * point(i), 0.0));
    }
}

fn hermite(i: &mut In, o: &mut Out) {
    let path = path(i);
    let max = path.get_path_max_fraction();
    o.f32(max);
    o.bool(path.is_looping());
    for _ in 0..4 {
        let fraction = if i.u32() == 0 { i.i32() as f32 } else { i.f32() };
        let position = put_point(&*path, fraction, o);
        let search = match i.u32() {
            0 => position,
            1 => position + vec3(i),
            _ => vec3(i),
        };
        let closest = path.get_closest_point(search, i.f32());
        o.f32(closest);
        put_point(&*path, closest, o);
    }
    let mut bytes = Vec::new();
    save_object(&*path, &mut bytes).unwrap();
    put_hash(o, &bytes);
    grid(i, o);
}

fn settings_motor(i: &mut In) -> MotorSettings {
    let mut settings = motor_settings(i);
    if i.u32() == 0 {
        settings.spring_settings.mode = ESpringMode::MassNormalizedStiffnessAndDamping;
    }
    settings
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

fn body(i: &mut In, offset: f32, motion_type: EMotionType) -> Body {
    let mut shape: Shape = BoxShape::new(vec3(i), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    if i.u32() == 0 {
        shape = OffsetCenterOfMassShape::new(shape, vec3(i)).unwrap().into();
    }
    let position = Vec3::replicate(offset) + vec3(i);
    let mut b = BodyCreationSettings::new(shape, position.into(), quat(i), motion_type, ObjectLayer(0));
    if i.u32() == 0 {
        b.allowed_dofs = EAllowedDOFs(i.u32() as u8);
    }
    b.linear_velocity = vec3(i);
    b.angular_velocity = vec3(i);
    Body::new(&b, &Layers).unwrap()
}

fn result(c: &PathConstraint, all: Bodies, o: &mut Out) {
    o.f32s(&[c.get_path_fraction(), c.get_max_friction_force()]);
    o.f32s(&[c.get_target_velocity(), c.get_target_path_fraction()]);
    o.bool(c.is_active(all));
    o.f32s(&c.get_total_lambda_position().0);
    o.f32s(&[c.get_total_lambda_position_limits(), c.get_total_lambda_motor()]);
    o.f32s(&c.get_total_lambda_rotation_hinge().0);
    put(o, c.get_total_lambda_rotation());
}

/// The little endian words that C++ hashes.
#[derive(Default)]
struct Log(Vec<u8>);

impl Log {
    fn velocities(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.0.extend(u32::from(applied).to_le_bytes());
        for v in bodies.iter().flat_map(|b| [b.get_linear_velocity(), b.get_angular_velocity()]) {
            (0..3).for_each(|i| self.0.extend(v[i].canonical().to_le_bytes()));
        }
    }

    fn poses(&mut self, applied: bool, bodies: &[BodyStep; 2]) {
        self.0.extend(u32::from(applied).to_le_bytes());
        for b in bodies {
            let (position, rotation) = (b.get_center_of_mass_position(), b.get_rotation());
            (0..3).for_each(|i| self.0.extend(position[i].canonical().to_le_bytes()));
            let rotation = [rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()];
            rotation.into_iter().for_each(|v| self.0.extend(v.canonical().to_le_bytes()));
        }
    }
}

fn case(i: &mut In, o: &mut Out, manager: &BodyManager, ids: [BodyID; 2], offset: f32) {
    let mut settings = PathConstraintSettings::default();
    *settings.base_mut() = ConstraintSettingsBase {
        enabled: i.u32() != 0,
        constraint_priority: i.u32(),
        num_velocity_steps_override: i.u32(),
        num_position_steps_override: i.u32(),
        ..Default::default()
    };
    settings.path = Some(path(i));
    settings.path_position = vec3(i);
    settings.path_rotation = quat(i);
    settings.path_fraction = if i.u32() == 0 { 0.0 } else { i.f32() };
    settings.max_friction_force = if i.u32() == 0 { 0.0 } else { i.f32() };
    settings.position_motor_settings = settings_motor(i);
    use EPathRotationConstraintType::*;
    settings.rotation_constraint_type = [
        Free,
        ConstrainAroundTangent,
        ConstrainAroundNormal,
        ConstrainAroundBinormal,
        ConstrainToPath,
        FullyConstrained,
    ][i.u32() as usize];
    let mut bytes = Vec::new();
    ConstraintSettings::save_binary_state(&settings, &mut bytes).unwrap();
    put_hash(o, &bytes);

    let create = |all: Bodies| {
        let [body1, body2] = ids.map(|id| *all.get_or_fixed_to_world(id));
        PathConstraint::new(body1, body2, &settings)
    };
    let mut lock = manager.lock_all_bodies();
    let mut c = create(lock.bodies());
    put_mat44(o, c.get_constraint_to_body1_matrix());
    put_mat44(o, c.get_constraint_to_body2_matrix());
    result(&c, lock.bodies(), o);

    let mut log = Log::default();
    for _ in 0..4 {
        match i.u32() {
            0 => {
                let new = path(i);
                let all = lock.bodies();
                let [body1, body2] = ids.map(|id| *all.get_or_fixed_to_world(id));
                c.set_path(Some(new), i.f32(), body1, body2);
            }
            1 => {
                c.set_max_friction_force(if i.u32() == 0 { 0.0 } else { i.f32() });
                *c.get_position_motor_settings_mut() = settings_motor(i);
            }
            change @ (2 | 3) => c.notify_shape_changed(ids[change as usize - 2], vec3(i)),
            4 => c.reset_warm_start(),
            5 => {
                let mut state = StateRecorder::default();
                c.save_state(&mut state).unwrap();
                c = create(lock.bodies());
                c.restore_state(&mut state).unwrap();
            }
            6 => {
                let which = i.u32() as usize;
                let all = lock.bodies();
                let [body, other] = [which, 1 - which].map(|n| *all.get_or_fixed_to_world(ids[n]));
                if !ids[which].is_invalid() && !body.is_static() {
                    let (dynamic, kinematic) = (body.is_dynamic(), body.is_kinematic());
                    let other_dynamic = other.is_dynamic();
                    let mass = (!(kinematic || dynamic && other_dynamic)).then(|| i.f32());
                    let mut body = lock.body_mut(ids[which]).unwrap();
                    match mass {
                        Some(inverse_mass) => body.set_inverse_mass(inverse_mass),
                        None if kinematic => body.set_motion_type(EMotionType::Dynamic),
                        None => body.set_motion_type(EMotionType::Kinematic),
                    }
                }
            }
            7 => c.base_mut().enabled = !c.base().enabled,
            _ => {}
        }

        if i.u32() == 0 {
            let which = i.u32() as usize;
            let position = Vec3::replicate(offset) + vec3(i);
            let rotation = quat(i);
            if let Some(mut body) = lock.body_mut(ids[which]) {
                body.set_position_and_rotation_internal(position.into(), rotation, true);
            }
        }

        c.set_position_motor_state(motor_state(i));
        c.set_target_velocity(i.f32());
        c.set_target_path_fraction(i.f32());

        let all = lock.bodies();
        let bodies = &ids.map(|id| all.get_or_fixed_to_world(id));
        let delta_time = 1.0 / (i.u32() * 30) as f32;
        c.setup_velocity_constraint(all, delta_time);
        c.warm_start_velocity_constraint(all, if i.u32() == 0 { 1.0 } else { i.f32() });
        log.velocities(false, bodies);
        for _ in 0..3 {
            log.velocities(c.solve_velocity_constraint(all, delta_time), bodies);
        }
        result(&c, all, o);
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
    result(&c, lock.bodies(), o);
}

/// Each pair of motion types, `None` for the world.
fn solve(i: &mut In, o: &mut Out) {
    use EMotionType::{Dynamic, Kinematic, Static};
    const D: Option<EMotionType> = Some(Dynamic);
    const K: Option<EMotionType> = Some(Kinematic);
    const S: Option<EMotionType> = Some(Static);
    for pair in [[D, D], [D, K], [D, S], [K, D], [S, D], [None, D], [D, None]] {
        let offset = if i.u32() == 0 { 0.0 } else { 1000.0 };
        let manager = BodyManager::new(2, 0, Arc::new(Layers));
        let mut add = |motion_type| manager.add_body(body(i, offset, motion_type)).ok().unwrap();
        let ids = pair.map(|motion_type| motion_type.map_or(BodyID::INVALID, &mut add));
        case(i, o, &manager, ids, offset);
    }
}

#[test]
fn path_hermite() {
    Golden::load("phys.path_hermite").check("queries", hermite);
}

#[test]
fn constraints_path() {
    Golden::load("phys.constraints_path").check("solve", solve);
}
