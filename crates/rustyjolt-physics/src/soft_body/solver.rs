// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The solver: pressure, integration and the constraints. C++: the `Apply*` functions, `IntegratePositions` and
//! `ProcessGroup`.

use crate::lanes::Lanes;
use crate::soft_body::positions::{Flat, Positions};
use crate::soft_body::shared_settings::UpdateGroup;
use crate::soft_body::{DihedralBend, Edge, LRA, RodBendTwist, SoftBodyMotionProperties, Volume};
use crate::soft_body::{RodStretchShear, Skinned};
use rustyjolt_math::{Quat, Vec3, Vec4, acos_approximate, sign, square, std_max};
use std::f32::consts::PI;
use std::ops::Range;

/// What does not change while the constraints run. The settings, the layout and the skin states are in `motion`; its
/// vertices and rod states are those of the start of the update.
#[derive(Clone, Copy)]
pub(crate) struct ConstraintContext<'a> {
    pub motion: &'a SoftBodyMotionProperties,
    pub sub_step_delta_time: f32,
    /// The counter of C++, which is already increased for this iteration.
    pub next_iteration: u32,
}

/// The values of [`integrate_positions`] that the body and the system give.
#[derive(Clone, Copy)]
pub(crate) struct Forces {
    /// In the space of the soft body, with the gravity factor.
    pub gravity: Vec3,
    /// The accumulated force of the body.
    pub force: Vec3,
    pub linear_damping: f32,
}

/// The position of a vertex and its inverse mass. The position is a [`Vec3`], or [`Lanes`] with a W that has no meaning.
#[inline(always)]
fn load<V: From<Vec4>>(positions: &impl Positions, address: u32) -> (V, f32) {
    (positions.get(address).into(), positions.get_inv_mass(address))
}

#[inline(always)]
fn store(positions: &mut impl Positions, address: u32, position: impl Into<Lanes>) {
    positions.set(address, position.into().into());
}

/// Adds the pressure to the velocities.
pub(crate) fn apply_pressure<P: Positions>(context: &ConstraintContext, positions: &mut P) {
    let pressure = context.motion.pressure;
    if pressure <= 0.0 || pressure.is_nan() {
        return;
    }
    let (table, faces) = (&context.motion.layout.address[..], &context.motion.settings.faces);
    let corners = |positions: &P, vertex: [u32; 3]| vertex.map(|v| Vec3::from(positions.get(P::address(table, v))));

    let mut six_volume = 0.0;
    for f in faces {
        let [x1, x2, x3] = corners(positions, f.vertex);
        // The origin is the center of the bounding box, which gives good accuracy
        six_volume += x1.cross(x2).dot(x3);
    }
    if six_volume > 0.0 {
        // p = F / A = n R T / V, so the impulse is pressure / V * A * dt. The factor 6 of the volume is in it.
        let coefficient = pressure * context.sub_step_delta_time / six_volume;
        for f in faces {
            let [x1, x2, x3] = corners(positions, f.vertex);
            let impulse = coefficient * (x2 - x1).cross(x3 - x1); // Half of it is the area, a third goes to each vertex
            for i in f.vertex {
                let at = P::address(table, i);
                positions.set_velocity(at, positions.get_velocity(at) + positions.get_inv_mass(at) * impulse);
            }
        }
    }
}

/// The velocity of a vertex that the last iteration moved.
#[inline(always)]
fn xpbd_velocity(position: Lanes, previous: Vec3, dt: f32) -> Lanes {
    (position - Lanes::from(previous)) / Lanes::splat(dt)
}

/// The velocities that vertices do not have yet. C++ does this for all vertices in
/// `ApplyCollisionConstraintsAndUpdateVelocities`.
pub(crate) fn update_velocities(context: &ConstraintContext, vertices: Flat) {
    let Flat { positions, inv_masses, velocities, previous_positions, has_velocity, .. } = vertices;
    let vertices = positions.iter().zip(inv_masses).zip(velocities).zip(previous_positions).zip(has_velocity);
    for ((((&position, &inv_mass), velocity), &mut previous), has_velocity) in vertices {
        if inv_mass > 0.0 && !*has_velocity {
            *velocity = xpbd_velocity(position.into(), previous, context.sub_step_delta_time).into();
        }
        *has_velocity = true;
    }
}

/// Moves vertices by their velocities, and stores where they were. Each vertex is independent, so the thread of a
/// parallel group does it for its own. C++: `IntegratePositions`. The velocities that are missing are calculated first,
/// as in [`update_velocities`].
pub(crate) fn integrate_vertices(context: &ConstraintContext, forces: &Forces, vertices: Flat) {
    let dt = context.sub_step_delta_time;
    let linear_damping = std_max(0.0, 1.0 - forces.linear_damping * dt);
    let sub_step_gravity = Lanes::from(forces.gravity * dt);
    let num_vertices = context.motion.vertices.len();
    let sub_step_impulse = Lanes::from(forces.force * dt / std_max(num_vertices as f32, 1.0));
    let Flat { positions, inv_masses, velocities, previous_positions, has_velocity, .. } = vertices;
    let vertices = positions.iter_mut().zip(inv_masses).zip(velocities).zip(previous_positions).zip(has_velocity);
    for ((((position, &inv_mass), stored_velocity), previous), has_velocity) in vertices {
        let start = Lanes::from(*position);
        let mut velocity = Lanes::from(*stored_velocity);
        if inv_mass > 0.0 {
            if !std::mem::take(has_velocity) {
                velocity = xpbd_velocity(start, *previous, dt);
            }
            velocity = (velocity + (sub_step_gravity + sub_step_impulse * inv_mass)) * linear_damping;
            *stored_velocity = velocity.into();
        }
        *previous = start.into();
        *position = (start + velocity * dt).into();
    }
}

/// As [`integrate_vertices`], for the rods.
pub(crate) fn integrate_rods<P: Positions>(
    context: &ConstraintContext,
    forces: &Forces,
    positions: &mut P,
    angular_velocities: &[Vec3],
    previous_rotations: &mut [Quat],
) {
    let dt = context.sub_step_delta_time;
    let linear_damping = std_max(0.0, 1.0 - forces.linear_damping * dt);
    let half_dt = 0.5 * dt;
    for ((&angular_velocity, previous), rod) in angular_velocities.iter().zip(previous_rotations).zip(0..) {
        let rotation = positions.get_rod(rod);
        let delta = half_dt * Quat::multiply_imaginary(angular_velocity * linear_damping, rotation);
        *previous = rotation;
        positions.set_rod(rod, (rotation + delta).normalized());
    }
}

/// All constraints of a group of `optimize`, in the order of C++.
pub(crate) fn process_group<P: Positions>(context: &ConstraintContext, group: u32, positions: &mut P) {
    let settings = &*context.motion.settings;
    let groups = &settings.update_groups;
    let start = if group == 0 { UpdateGroup::default() } else { groups[group as usize - 1] };
    let end = groups[group as usize];
    let range = |start: u32, end: u32| start as usize..end as usize;

    let volume = range(start.volume_end_index, end.volume_end_index);
    apply_volume_constraints(context, &settings.volume_constraints[volume], positions);
    let bend = range(start.dihedral_bend_end_index, end.dihedral_bend_end_index);
    apply_dihedral_bend_constraints(context, &settings.dihedral_bend_constraints[bend], positions);
    let skinned = range(start.skinned_end_index, end.skinned_end_index);
    apply_skin_constraints(context, &settings.skinned_constraints[skinned], positions);
    let edges = range(start.edge_end_index, end.edge_end_index);
    apply_edge_constraints(context, &settings.edge_constraints[edges], positions);
    let rods = range(start.rod_stretch_shear_end_index, end.rod_stretch_shear_end_index);
    apply_rod_stretch_shear_constraints(context, rods, positions);
    let bend_twist = range(start.rod_bend_twist_end_index, end.rod_bend_twist_end_index);
    apply_rod_bend_twist_constraints(context, &settings.rod_bend_twist_constraints[bend_twist], positions);
    let lra = range(start.lra_end_index, end.lra_end_index);
    apply_lra_constraints(context, &settings.lra_constraints[lra], positions);
}

#[inline(always)]
fn inv_dt_sq(context: &ConstraintContext) -> f32 {
    1.0 / square(context.sub_step_delta_time)
}

fn apply_dihedral_bend_constraints<P: Positions>(
    context: &ConstraintContext,
    constraints: &[DihedralBend],
    positions: &mut P,
) {
    let inv_dt_sq = inv_dt_sq(context);
    let table = &context.motion.layout.address[..];
    for b in constraints {
        let at = b.vertex.map(|v| P::address(table, v));
        let [(x0, w0), (x1, w1), (x2, w2), (x3, w3)] = at.map(|a| load::<Lanes>(positions, a));

        /*
           x2
        e1/  \e3
         /    \
        x0----x1
         \ e0 /
        e2\  /e4
           x3
        */
        let e = x1 - x0;
        let e_len = e.length_sq().sqrt();
        if e_len < 1.0e-6 {
            continue;
        }

        // The normals of the triangles
        let x1x2 = x2 - x1;
        let x1x3 = x3 - x1;
        let mut n1 = (x2 - x0).cross_without_w(x1x2);
        let mut n2 = x1x3.cross_without_w(x3 - x0);
        let n1_len_sq = n1.length_sq();
        let n2_len_sq = n2.length_sq();
        let n1_len_sq_n2_len_sq = n1_len_sq * n2_len_sq;
        if n1_len_sq_n2_len_sq < 1.0e-24 {
            continue;
        }

        // As "Strain Based Dynamics" Appendix A the gradients would be negated when (n1 x n2) . e > 0, instead the sign
        // of the constraint equation is made correct
        let sign = sign(n2.cross_without_w(n1).dot(e));
        let d = mul_rsqrt(n1.dot(n2), n1_len_sq_n2_len_sq);
        let mut c = sign * acos_approximate(d) - b.initial_angle;
        if c > PI {
            c -= 2.0 * PI;
        } else if c < -PI {
            c += 2.0 * PI;
        }

        // The gradients, with p1 = x2, p2 = x3, p3 = x0 and p4 = x1. Their sum is zero.
        n1 = n1 / Lanes::splat(n1_len_sq);
        n2 = n2 / Lanes::splat(n2_len_sq);
        let d0c = (x1x2.dot(e) * n1 + x1x3.dot(e) * n2) / Lanes::splat(e_len);
        let d2c = e_len * n1;
        let d3c = e_len * n2;
        let d1c = -d0c - d2c - d3c;

        let denom = w0 * d0c.length_sq()
            + w1 * d1c.length_sq()
            + w2 * d2c.length_sq()
            + w3 * d3c.length_sq()
            + b.compliance * inv_dt_sq;
        if denom < 1.0e-12 {
            continue;
        }
        let minus_lambda = c / denom;

        store(positions, at[0], x0 - minus_lambda * w0 * d0c);
        store(positions, at[1], x1 - minus_lambda * w1 * d1c);
        store(positions, at[2], x2 - minus_lambda * w2 * d2c);
        store(positions, at[3], x3 - minus_lambda * w3 * d3c);
    }
}

fn apply_volume_constraints<P: Positions>(context: &ConstraintContext, constraints: &[Volume], positions: &mut P) {
    let inv_dt_sq = inv_dt_sq(context);
    let table = &context.motion.layout.address[..];
    for v in constraints {
        let at = v.vertex.map(|v| P::address(table, v));
        let [(x1, w1), (x2, w2), (x3, w3), (x4, w4)] = at.map(|a| load::<Lanes>(positions, a));

        let x1x2 = x2 - x1;
        let x1x3 = x3 - x1;
        let x1x4 = x4 - x1;
        let d1c = (x4 - x2).cross_without_w(x3 - x2);
        let d2c = x1x3.cross_without_w(x1x4);
        let d3c = x1x4.cross_without_w(x1x2);
        let d4c = x1x2.cross_without_w(x1x3);
        let c = d4c.dot(x1x4).abs() - v.six_rest_volume;

        let denom = w1 * d1c.length_sq()
            + w2 * d2c.length_sq()
            + w3 * d3c.length_sq()
            + w4 * d4c.length_sq()
            + v.compliance * inv_dt_sq;
        if denom < 1.0e-12 {
            continue;
        }
        let minus_lambda = c / denom;

        store(positions, at[0], x1 - minus_lambda * w1 * d1c);
        store(positions, at[1], x2 - minus_lambda * w2 * d2c);
        store(positions, at[2], x3 - minus_lambda * w3 * d3c);
        store(positions, at[3], x4 - minus_lambda * w4 * d4c);
    }
}

fn apply_skin_constraints<P: Positions>(context: &ConstraintContext, constraints: &[Skinned], positions: &mut P) {
    let motion = context.motion;
    if !motion.enable_skin_constraints {
        return;
    }

    // The skinned position moves over the iterations, so that the first one does not cause a big jump in velocity
    let factor = if motion.skin_state_previous_position_valid {
        context.next_iteration as f32 / motion.num_iterations as f32
    } else {
        1.0
    };
    let prev_factor = 1.0 - factor;

    let table = &motion.layout.address[..];
    for s in constraints {
        let address = P::address(table, s.vertex);
        let mut position = Vec3::from(positions.get(address));
        let skin_state = &motion.skin_state[s.vertex as usize];
        let max_distance = s.max_distance * motion.skinned_max_distance_multiplier;
        let skin_pos = prev_factor * skin_state.previous_position + factor * skin_state.position;

        if max_distance > 0.0 {
            // Push the vertex out of the back stop sphere
            if s.back_stop_distance < max_distance {
                let center = skin_pos - skin_state.normal * (s.back_stop_distance + s.back_stop_radius);
                let delta = position - center;
                let delta_len_sq = delta.length_sq();
                if delta_len_sq < square(s.back_stop_radius) {
                    let delta_len = delta_len_sq.sqrt();
                    position = if delta_len > 0.0 {
                        center + delta * (s.back_stop_radius / delta_len)
                    } else {
                        center + skin_state.normal * s.back_stop_radius
                    };
                }
            }

            // Keep it within the maximum distance of the skinned position
            if max_distance < f32::MAX {
                let delta = position - skin_pos;
                let delta_len_sq = delta.length_sq();
                let max_distance_sq = square(max_distance);
                if delta_len_sq > max_distance_sq {
                    position = skin_pos + delta * (max_distance_sq / delta_len_sq).sqrt();
                }
            }
        } else {
            position = skin_pos; // Kinematic
        }
        store(positions, address, position);
    }
}

fn apply_edge_constraints<P: Positions>(context: &ConstraintContext, constraints: &[Edge], positions: &mut P) {
    let inv_dt_sq = inv_dt_sq(context);
    let table = &context.motion.layout.address[..];
    for e in constraints {
        let at = e.vertex.map(|v| P::address(table, v));
        let [(x0, w0), (x1, w1)] = at.map(|a| load::<Lanes>(positions, a));

        let delta = x1 - x0;
        let length = delta.length_sq().sqrt();
        let denom = length * (w0 + w1 + e.compliance * inv_dt_sq);
        if denom < 1.0e-12 {
            continue;
        }
        let correction = delta * (length - e.rest_length) / Lanes::splat(denom);
        store(positions, at[0], x0 + w0 * correction);
        store(positions, at[1], x1 - w1 * correction);
    }
}

/// Equation 37 of "Position and Orientation Based Cosserat Rods", Kugelstadt and Schoemer. Rod `i` belongs to
/// constraint `i`.
fn apply_rod_stretch_shear_constraints<P: Positions>(
    context: &ConstraintContext,
    range: Range<usize>,
    positions: &mut P,
) {
    let inv_dt_sq = inv_dt_sq(context);
    let table = &context.motion.layout.address[..];
    let constraints = &context.motion.settings.rod_stretch_shear_constraints[range.clone()];
    for (r, rod) in constraints.iter().zip(range.start as u32..) {
        let at = r.vertex.map(|v| P::address(table, v));
        let [(x0, w0), (x1, w1)] = at.map(|a| load::<Vec3>(positions, a));

        let denom = w0 + w1 + 4.0 * r.inv_mass * square(r.length) + r.compliance * inv_dt_sq;
        if denom < 1.0e-12 {
            continue;
        }
        let mut rotation = positions.get_rod(rod);
        let d3 = rotation.rotate_axis_z();
        let delta = (x1 - x0 - d3 * r.length) / denom;
        store(positions, at[0], x0 + w0 * delta);
        store(positions, at[1], x1 - w1 * delta);
        // q * e3_bar = q * (0, 0, -1, 0) = [-qy, qx, -qw, qz]
        let q_e3_bar = Quat::from(rotation.get_xyzw().swizzle::<1, 0, 3, 2>().flip_sign::<-1, 1, -1, 1>());
        rotation += (2.0 * r.inv_mass * r.length) * Quat::multiply_imaginary(delta, q_e3_bar);
        positions.set_rod(rod, rotation.normalized());
    }
}

/// Equation 40 of the same paper.
fn apply_rod_bend_twist_constraints<P: Positions>(
    context: &ConstraintContext,
    constraints: &[RodBendTwist],
    positions: &mut P,
) {
    let inv_dt_sq = inv_dt_sq(context);
    let rods: &[RodStretchShear] = &context.motion.settings.rod_stretch_shear_constraints;
    for r in constraints {
        let [rod1_index, rod2_index] = r.rod;
        let (rod1, rod2) = (&rods[rod1_index as usize], &rods[rod2_index as usize]);

        let denom = rod1.inv_mass + rod2.inv_mass + r.compliance * inv_dt_sq;
        if denom < 1.0e-12 {
            continue;
        }
        let mut rotation1 = positions.get_rod(rod1_index);
        let mut rotation2 = positions.get_rod(rod2_index);
        let omega = rotation1.conjugated() * rotation2;
        let omega_min_omega0 = (omega - r.omega0).get_xyzw();
        let omega_plus_omega0 = (omega + r.omega0).get_xyzw();
        // The shortest of the two rotations
        let shorter = Vec4::less(omega_plus_omega0.dot_v(omega_plus_omega0), omega_min_omega0.dot_v(omega_min_omega0));
        let mut delta_omega = Quat::from(Vec4::select(omega_min_omega0, omega_plus_omega0, shorter));
        delta_omega /= denom;
        delta_omega.set_w(0.0); // The real part of the Darboux vector does not vanish, see the text after equation 39
        let delta_rod2 = rod2.inv_mass * rotation1 * delta_omega;
        rotation1 += rod1.inv_mass * rotation2 * delta_omega;
        rotation2 -= delta_rod2;

        positions.set_rod(rod1_index, rotation1.normalized());
        positions.set_rod(rod2_index, rotation2.normalized());
    }
}

/// `MulRSqrtApproximate` without its assertion: tiny constraints and bodies that explode are valid.
fn mul_rsqrt(a: f32, b: f32) -> f32 {
    a / b.sqrt()
}

fn apply_lra_constraints<P: Positions>(context: &ConstraintContext, constraints: &[LRA], positions: &mut P) {
    let table = &context.motion.layout.address[..];
    for lra in constraints {
        let [at0, at1] = lra.vertex.map(|v| P::address(table, v));
        let x0 = Lanes::from(positions.get(at0));
        let x1 = Lanes::from(positions.get(at1));
        let delta = x1 - x0;
        let delta_len_sq = delta.length_sq();
        if delta_len_sq > square(lra.max_distance) {
            store(positions, at1, x0 + delta * mul_rsqrt(lra.max_distance, delta_len_sq));
        }
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;
    use crate::soft_body::SoftBodySharedSettings;
    use crate::soft_body::layout::Layout;
    use crate::soft_body::motion_properties::{RodState, SkinState};
    use crate::soft_body::positions::{AllChunks, Chunk, FlatStorage, OneChunk};
    use crate::soft_body::{Face, Skinned, SoftBodyVertex};
    use rustyjolt_core::sync::Mutex;
    use rustyjolt_testkit::{Golden, In, Out};
    use std::sync::Arc;

    const VELOCITY: u32 = 1;
    const FACE: u32 = 2;
    const ROD: u32 = 4;
    const EDGE: u32 = 8;
    const BEND: u32 = 16;
    const VOLUME: u32 = 32;
    const SKIN: u32 = 64;
    const BEND_TWIST: u32 = 128;
    const LRA_PART: u32 = 256;
    const MOTION: u32 = 512;
    const GROUPS: u32 = 1024;

    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Which {
        Edge,
        Bend,
        Volume,
        Skin,
        RodStretchShear,
        RodBendTwist,
        Lra,
        Pressure,
        Integrate,
        Group,
    }

    struct World {
        motion: SoftBodyMotionProperties,
        sub_step_delta_time: f32,
        next_iteration: u32,
        forces: Forces,
    }

    fn vec3(i: &mut In) -> Vec3 {
        let [x, y, z] = i.f32s();
        Vec3::new(x, y, z)
    }

    fn quat(i: &mut In) -> Quat {
        let [x, y, z, w] = i.f32s();
        Quat::new(x, y, z, w)
    }

    /// The same order of values as `sRun` of the oracle.
    fn read(parts: u32, i: &mut In) -> World {
        let has = |part: u32| parts & part != 0;
        let _seed = i.u32();
        let mut s = SoftBodySharedSettings::default();
        let mut motion = SoftBodyMotionProperties::default();
        let sub_step_delta_time = i.f32();
        let mut next_iteration = 0;

        let n = i.u32();
        for _ in 0..n {
            let position = vec3(i);
            let inv_mass = i.f32();
            let velocity = if has(VELOCITY) { vec3(i) } else { Vec3::zero() };
            motion.vertices.push(SoftBodyVertex::new(position, velocity, inv_mass));
        }

        let mut num_rods = 0;
        if has(ROD) {
            num_rods = i.u32();
            for _ in 0..num_rods {
                let mut rod = RodStretchShear::new(i.u32(), i.u32(), 0.0);
                rod.length = i.f32();
                rod.inv_mass = i.f32();
                rod.compliance = i.f32();
                s.rod_stretch_shear_constraints.push(rod);
                motion.rod_states.push(RodState { rotation: quat(i), angular_velocity: vec3(i) });
            }
        }

        if has(SKIN) {
            motion.enable_skin_constraints = i.u32() != 0;
            motion.skin_state_previous_position_valid = i.u32() != 0;
            motion.skinned_max_distance_multiplier = i.f32();
            motion.num_iterations = i.u32();
            next_iteration = i.u32();
            motion.skin_state = vec![SkinState::default(); n as usize];
        }

        let num_groups = if has(GROUPS) { 3 } else { 1 };
        for _ in 0..num_groups {
            if has(EDGE) {
                for _ in 0..i.u32() {
                    let mut e = Edge::new(i.u32(), i.u32(), 0.0);
                    e.rest_length = i.f32();
                    e.compliance = i.f32();
                    s.edge_constraints.push(e);
                }
            }
            if has(BEND) {
                for _ in 0..i.u32() {
                    let [a, b, c, d] = i.u32s();
                    let mut bend = DihedralBend::new(a, b, c, d, i.f32());
                    bend.initial_angle = i.f32();
                    s.dihedral_bend_constraints.push(bend);
                }
            }
            if has(VOLUME) {
                for _ in 0..i.u32() {
                    let vertex = i.u32s();
                    let six_rest_volume = i.f32();
                    s.volume_constraints.push(Volume { vertex, six_rest_volume, compliance: i.f32() });
                }
            }
            if has(SKIN) {
                for _ in 0..i.u32() {
                    let vertex = i.u32();
                    let [max_distance, back_stop_distance, back_stop_radius] = i.f32s();
                    s.skinned_constraints.push(Skinned::new(
                        vertex,
                        max_distance,
                        back_stop_distance,
                        back_stop_radius,
                    ));
                    let state = &mut motion.skin_state[i.u32() as usize];
                    *state = SkinState { previous_position: vec3(i), position: vec3(i), normal: vec3(i) };
                }
            }
            if has(BEND_TWIST) {
                for _ in 0..i.u32() {
                    let mut r = RodBendTwist::new(i.u32(), i.u32(), i.f32());
                    r.omega0 = quat(i);
                    s.rod_bend_twist_constraints.push(r);
                }
            }
            if has(LRA_PART) {
                for _ in 0..i.u32() {
                    s.lra_constraints.push(LRA::new(i.u32(), i.u32(), i.f32()));
                }
            }
            let rod_end = if has(GROUPS) { i.u32() } else { num_rods };
            s.update_groups.push(UpdateGroup {
                edge_end_index: s.edge_constraints.len() as u32,
                lra_end_index: s.lra_constraints.len() as u32,
                rod_stretch_shear_end_index: rod_end,
                rod_bend_twist_end_index: s.rod_bend_twist_constraints.len() as u32,
                dihedral_bend_end_index: s.dihedral_bend_constraints.len() as u32,
                volume_end_index: s.volume_constraints.len() as u32,
                skinned_end_index: s.skinned_constraints.len() as u32,
            });
        }

        if has(FACE) {
            motion.pressure = i.f32();
            for _ in 0..i.u32() {
                let [a, b, c] = i.u32s();
                s.faces.push(Face::new(a, b, c, 0));
            }
        }

        let mut forces = Forces { gravity: Vec3::zero(), force: Vec3::zero(), linear_damping: 0.0 };
        if has(MOTION) {
            forces = Forces { gravity: vec3(i), force: vec3(i), linear_damping: i.f32() };
        }

        motion.settings = Arc::new(s);
        World { motion, sub_step_delta_time, next_iteration, forces }
    }

    /// What a run changes.
    struct State {
        positions: Vec<Vec3>,
        velocities: Vec<Vec3>,
        previous_positions: Vec<Vec3>,
        rods: Vec<Quat>,
        previous_rotations: Vec<Quat>,
    }

    impl State {
        fn new<P: Positions>(world: &World, positions: &P, previous_rotations: Vec<Quat>) -> Self {
            let addresses =
                || (0..world.motion.vertices.len() as u32).map(|v| P::address(&world.motion.layout.address, v));
            Self {
                positions: addresses().map(|a| positions.get(a).into()).collect(),
                velocities: addresses().map(|a| positions.get_velocity(a)).collect(),
                previous_positions: addresses().map(|a| positions.get_previous(a)).collect(),
                rods: (0..previous_rotations.len() as u32).map(|r| positions.get_rod(r)).collect(),
                previous_rotations,
            }
        }
    }

    /// Returns the previous rotations. `Integrate` is only for the rods here.
    fn apply<P: Positions>(which: Which, world: &World, positions: &mut P) -> Vec<Quat> {
        let mut previous_rotations = vec![Quat::identity(); world.motion.rod_states.len()];
        let motion = &world.motion;
        let (sub_step_delta_time, next_iteration) = (world.sub_step_delta_time, world.next_iteration);
        let context = &ConstraintContext { motion, sub_step_delta_time, next_iteration };
        let s = &*motion.settings;
        match which {
            Which::Edge => apply_edge_constraints(context, &s.edge_constraints, positions),
            Which::Bend => apply_dihedral_bend_constraints(context, &s.dihedral_bend_constraints, positions),
            Which::Volume => apply_volume_constraints(context, &s.volume_constraints, positions),
            Which::Skin => apply_skin_constraints(context, &s.skinned_constraints, positions),
            Which::RodStretchShear => {
                apply_rod_stretch_shear_constraints(context, 0..s.rod_stretch_shear_constraints.len(), positions)
            }
            Which::RodBendTwist => apply_rod_bend_twist_constraints(context, &s.rod_bend_twist_constraints, positions),
            Which::Lra => apply_lra_constraints(context, &s.lra_constraints, positions),
            Which::Pressure => apply_pressure(context, positions),
            Which::Integrate => {
                let angular_velocities: Vec<_> = motion.rod_states.iter().map(|r| r.angular_velocity).collect();
                integrate_rods(context, &world.forces, positions, &angular_velocities, &mut previous_rotations)
            }
            Which::Group => (0..3).for_each(|group| process_group(context, group, positions)),
        }
        previous_rotations
    }

    /// The bits of a run with the positions of the three kinds.
    fn run(which: Which, parts: u32, world: &mut World, out: &mut Out) {
        let n = world.motion.vertices.len();
        let vertices = world.motion.vertices.clone();
        let rods: Vec<Quat> = world.motion.rod_states.iter().map(|r| r.rotation).collect();
        let integrate = |world: &World, vertices: Flat| {
            if which == Which::Integrate {
                let (sub_step_delta_time, next_iteration) = (world.sub_step_delta_time, world.next_iteration);
                let context = &ConstraintContext { motion: &world.motion, sub_step_delta_time, next_iteration };
                integrate_vertices(context, &world.forces, vertices);
            }
        };

        // In the order of the vertices
        let mut storage = FlatStorage::new(&vertices, rods.clone());
        integrate(world, storage.as_flat());
        let previous_rotations = apply(which, world, &mut storage.as_flat());
        let flat = State::new(world, &storage.as_flat(), previous_rotations);

        // One chunk, with the vertices in the opposite order
        let address: Box<[u32]> = (0..n as u32).rev().collect();
        world.motion.layout = Arc::new(Layout { address: address.clone(), ..Default::default() });
        let mut chunk = Chunk::new(rods.clone());
        address.iter().zip(&vertices).for_each(|(&a, v)| chunk.set_vertex(a, v));
        integrate(world, chunk.as_flat());
        let mut positions = OneChunk { chunk: &mut chunk, first_rod: 0 };
        let previous_rotations = apply(which, world, &mut positions);
        let one = State::new(world, &positions, previous_rotations);

        // Three chunks, with the rods split between them
        let address: Box<[u32]> = (0..n as u32).map(|v| (v % 3) << 8 | (v / 3 + 7)).collect();
        world.motion.layout = Arc::new(Layout { address: address.clone(), ..Default::default() });
        let r = rods.len() as u32;
        let ranges = [0..r / 3, r / 3..r / 3 * 2, r / 3 * 2..r];
        let chunks = ranges.clone().map(|r| Mutex::new(Chunk::new(rods[r.start as usize..r.end as usize].to_vec())));
        let guards = chunks.iter().map(|c| c.lock().unwrap()).collect();
        let mut positions = AllChunks { chunks: guards, rods: &ranges };
        address.iter().zip(&vertices).for_each(|(&a, v)| positions.chunks[a as usize >> 8].set_vertex(a, v));
        positions.chunks.iter_mut().for_each(|c| integrate(world, c.as_flat()));
        let previous_rotations = apply(which, world, &mut positions);
        let all = State::new(world, &positions, previous_rotations);

        // The sign of a NaN differs between the three on x86, because the compiler orders the operands
        let bits = |v: f32| if v.is_nan() { f32::NAN.to_bits() } else { v.to_bits() };
        let [flat_bits, one, all] = [&flat, &one, &all].map(|state| -> Vec<u32> {
            let vectors = state.positions.iter().chain(&state.velocities).chain(&state.previous_positions);
            let vectors = vectors.flat_map(|v| [v.get_x(), v.get_y(), v.get_z()]);
            let rods = state.rods.iter().flat_map(|q| [q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
            vectors.chain(rods).map(bits).collect()
        });
        assert_eq!(flat_bits, one, "{which:?}: one chunk");
        assert_eq!(flat_bits, all, "{which:?}: all chunks");

        let State { positions, velocities, previous_positions, rods, previous_rotations } = flat;
        let has = |part: u32| parts & part != 0;
        let vec3 = |out: &mut Out, v: Vec3| out.f32s(&[v.get_x(), v.get_y(), v.get_z()]);
        for i in 0..n {
            vec3(out, positions[i]);
            if has(VELOCITY | FACE) {
                vec3(out, velocities[i]);
            }
            if has(MOTION) {
                vec3(out, previous_positions[i]);
            }
        }
        for (rotation, previous) in rods.into_iter().zip(previous_rotations) {
            out.f32s(&[rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()]);
            if has(MOTION) {
                out.f32s(&[previous.get_x(), previous.get_y(), previous.get_z(), previous.get_w()]);
            }
        }
    }

    /// One function on `vertices` with an inverse mass of 1; the positions and rod rotations after it.
    fn apply_to(
        which: Which,
        settings: SoftBodySharedSettings,
        vertices: &[Vec3],
        rods: &[Quat],
        skin_state: Vec<SkinState>,
    ) -> (Vec<Vec3>, Vec<Quat>) {
        let mut motion = SoftBodyMotionProperties::default();
        motion.vertices = vertices.iter().map(|&p| SoftBodyVertex::new(p, Vec3::zero(), 1.0)).collect();
        motion.layout = Arc::new(Layout { address: (0..vertices.len() as u32).collect(), ..Default::default() });
        motion.settings = Arc::new(settings);
        motion.skin_state = skin_state;
        let forces = Forces { gravity: Vec3::zero(), force: Vec3::zero(), linear_damping: 0.0 };
        let world = World { motion, sub_step_delta_time: 0.01, next_iteration: 1, forces };
        let mut storage = FlatStorage::new(&world.motion.vertices, rods.to_vec());
        apply(which, &world, &mut storage.as_flat());
        (storage.positions.into_iter().map(Vec3::from).collect(), storage.rods)
    }

    /// An edge shorter than 1e-6 has no direction for a bend.
    #[test]
    fn bend_edge_threshold() {
        for (length, moves) in [(1.0e-6_f32, true), (1.0e-6_f32.next_down(), false)] {
            let mut settings = SoftBodySharedSettings::default();
            settings.dihedral_bend_constraints.push(DihedralBend::new(0, 1, 2, 3, 0.0));
            let x1 = Vec3::new(length, 0.0, 0.0);
            let vertices = [Vec3::zero(), x1, Vec3::new(0.0, 10.0, 0.0), Vec3::new(0.0, 0.0, 10.0)];
            let (positions, _) = apply_to(Which::Bend, settings, &vertices, &[], Vec::new());
            assert_eq!(positions != vertices, moves, "{length}");
        }
    }

    /// A vertex on the back stop sphere stays where it is, and a back stop at the maximum distance is off.
    #[test]
    fn back_stop_ties() {
        let skin = |max_distance, back_stop_distance, back_stop_radius, position: Vec3| {
            let mut settings = SoftBodySharedSettings::default();
            settings.skinned_constraints.push(Skinned::new(0, max_distance, back_stop_distance, back_stop_radius));
            let state = SkinState { previous_position: Vec3::zero(), position: Vec3::zero(), normal: Vec3::axis_x() };
            apply_to(Which::Skin, settings, &[position], &[], vec![state]).0[0]
        };
        // The distance from the center rounds to the radius, and the center plus it is not the position again
        let radius = 16_777_216.0;
        let position = Vec3::new(0.25, 0.0, 0.0);
        assert_eq!(skin(f32::MAX, 0.0, radius, position), position);
        // Only the maximum distance moves the vertex
        let position = Vec3::new(-1.5, 0.5, 0.0);
        assert_eq!(skin(1.0, 1.0, 1.0, position), position * (1.0 / position.length_sq()).sqrt());
    }

    /// When both rotations are as far, the difference is used and not the sum.
    #[test]
    fn bend_twist_tie() {
        let rod_stretch_shear_constraints = vec![RodStretchShear::new(0, 1, 0.0); 2];
        let mut settings = SoftBodySharedSettings { rod_stretch_shear_constraints, ..Default::default() };
        let mut bend_twist = RodBendTwist::new(0, 1, 0.0);
        bend_twist.omega0 = Quat::new(1.0, 0.0, 0.0, 0.0);
        settings.rod_bend_twist_constraints.push(bend_twist);
        let (_, rods) = apply_to(Which::RodBendTwist, settings, &[], &[Quat::identity(); 2], Vec::new());
        assert_eq!(rods, [-0.5, 0.5].map(|x| Quat::new(x, 0.0, 0.0, 1.0).normalized()));
    }

    /// A parallel group that is not the first one: its rods do not start at 0.
    #[test]
    fn rods_of_a_later_group() {
        let rods = vec![Quat::identity(), Quat::zero()];
        let mut chunk = Chunk::new(rods);
        let mut positions = OneChunk { chunk: &mut chunk, first_rod: 5 };
        assert_eq!(positions.get_rod(6), Quat::zero());
        positions.set_rod(5, Quat::new(1.0, 2.0, 3.0, 4.0));
        assert_eq!(chunk.rods, [Quat::new(1.0, 2.0, 3.0, 4.0), Quat::zero()]);
    }

    /// States that the settings have no rods for, see [`AllChunks`].
    #[test]
    fn rods_beyond_the_layout() {
        let chunk = |rods| Mutex::new(Chunk::new(rods));
        let chunks = [chunk(vec![Quat::identity()]), chunk(vec![Quat::zero(), Quat::identity()])];
        let guards = chunks.iter().map(|c| c.lock().unwrap()).collect();
        let positions = AllChunks { chunks: guards, rods: &[0..1, 1..1] };
        assert_eq!([0, 1, 2].map(|r| positions.get_rod(r)), [Quat::identity(), Quat::zero(), Quat::identity()]);
    }

    #[test]
    fn golden() {
        let golden = Golden::load("phys.soft_body_solver");
        let functions = [
            ("edge", Which::Edge, EDGE),
            ("bend", Which::Bend, BEND),
            ("volume", Which::Volume, VOLUME),
            ("skin", Which::Skin, SKIN),
            ("rod_stretch_shear", Which::RodStretchShear, ROD),
            ("rod_bend_twist", Which::RodBendTwist, ROD | BEND_TWIST),
            ("lra", Which::Lra, LRA_PART),
            ("pressure", Which::Pressure, VELOCITY | FACE),
            ("integrate", Which::Integrate, VELOCITY | ROD | MOTION),
            ("group", Which::Group, GROUPS | EDGE | BEND | VOLUME | SKIN | ROD | BEND_TWIST | LRA_PART),
        ];
        for (name, which, parts) in functions {
            golden.check(name, |i, o| run(which, parts, &mut read(parts, i), o));
        }
    }
}
