// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Solves contacts. See the functions with `VelocityConstraints` and `PositionConstraints` in
//! `ContactConstraintManager.cpp`.
//!
//! The speed depends on small things: the machine code of [`Lanes::sum`], four lanes everywhere (so that the compiler
//! cannot split a vector), one function for each pair of motion types (LLVM splits the vectors when they are all in one),
//! and functions out of line for what is rare. Measure after each change.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_core::{
    quick_sort,
    sync::{AtomicU32, Ordering::Relaxed},
};
use rustyjolt_math::{UVec4, Vec3, Vec4, clamp, mul_rsqrt_approximate, square};
use std::hint::black_box;

/// The velocities of both bodies. W has no meaning.
pub(crate) struct Velocities {
    pub linear1: Lanes,
    pub angular1: Lanes,
    pub linear2: Lanes,
    pub angular2: Lanes,
}

impl Velocities {
    #[inline(always)]
    fn load<const A: u8, const B: u8>(velocities: &[[Quad; 2]], [place1, place2]: [u32; 2]) -> Self {
        let get = |place: u32| {
            let [linear, angular] = &velocities[place as usize];
            (Lanes::from(*linear), Lanes::from(*angular))
        };
        // When the compiler knows that a body does not move, it splits the vectors of the other body
        let zero = (black_box(Lanes::zero()), Lanes::zero());
        let (linear1, angular1) = if A != STATIC { get(place1) } else { zero };
        let (linear2, angular2) = if B != STATIC { get(place2) } else { zero };
        Self { linear1, angular1, linear2, angular2 }
    }

    #[inline(always)]
    fn store<const A: u8, const B: u8>(self, velocities: &mut [[Quad; 2]], [place1, place2]: [u32; 2], c: &Contact) {
        let mut set = |place: u32, linear: Lanes, angular: Lanes, dofs| {
            let velocity = &mut velocities[place as usize];
            *velocity = [Quad::from(linear), Quad::from(angular)];
            if dofs & 7 != 7 {
                velocity[0] = lock_translation_slow(&velocity[0], dofs);
            }
        };
        if A == DYNAMIC {
            set(place1, self.linear1, self.angular1, c.dofs1);
        }
        if B == DYNAMIC {
            set(place2, self.linear2, self.angular2, c.dofs2);
        }
    }
}

/// Bodies with locked axes are rare. Out of line, because the masks make the compiler split all vectors of the caller.
#[cold]
#[inline(never)]
fn lock_translation_slow(v: &Quad, dofs: u8) -> Quad {
    and(*v, dofs_mask(dofs, UVec4::new(1, 2, 4, 0)))
}

/// Clears the locked directions of a velocity.
#[inline(always)]
pub(crate) fn lock_translation(v: Lanes, dofs: u8) -> Lanes {
    if dofs & 7 == 7 { v } else { lock_translation_slow(&v.into(), dofs).into() }
}

fn and(Quad([x, y, z, w]): Quad, mask: Vec4) -> Quad {
    let v = Vec4::and(Vec4::new(x, y, z, w), mask);
    Quad([v.get_x(), v.get_y(), v.get_z(), v.get_w()])
}

fn dofs_mask(dofs: u8, bits: UVec4) -> Vec4 {
    UVec4::equals(UVec4::and(UVec4::replicate(dofs.into()), bits), bits).reinterpret_as_float()
}

impl ContactPart {
    /// C++ `ApplyVelocityStep`.
    #[inline(always)]
    fn apply<const A: u8, const B: u8>(&self, v: &mut Velocities, c: &Contact, axis: Lanes, lambda: f32) -> bool {
        if lambda == 0.0 {
            return false;
        }
        if A == DYNAMIC {
            v.linear1 -= (lambda * c.inv_mass1) * axis;
            v.angular1 -= lambda * Lanes::from(self.i1);
        }
        if B == DYNAMIC {
            v.linear2 += (lambda * c.inv_mass2) * axis;
            v.angular2 += lambda * Lanes::from(self.i2);
        }
        true
    }

    /// C++ `WarmStart`.
    #[inline(always)]
    fn warm_start<const A: u8, const B: u8>(
        &self,
        v: &mut Velocities,
        c: &Contact,
        axis: Lanes,
        lambda: &mut f32,
        ratio: f32,
    ) -> bool {
        *lambda *= ratio;
        self.apply::<A, B>(v, c, axis, *lambda)
    }

    /// C++ `SolveVelocityConstraintGetTotalLambda`.
    #[inline(always)]
    pub(crate) fn get_total_lambda<const A: u8, const B: u8>(&self, v: &Velocities, axis: Lanes, lambda: f32) -> f32 {
        // For a static body C++ has `axis * v1` or `axis * -v2`. The difference to 0 has other signs of zeros, which `sum`
        // removes.
        let mut acc = axis * (v.linear1 - v.linear2);
        if A != STATIC {
            acc += Lanes::from(self.r1) * v.angular1;
        }
        if B != STATIC {
            acc -= Lanes::from(self.r2) * v.angular2;
        }
        lambda + self.r1.0[3] * (acc.sum() - self.r2.0[3])
    }

    /// C++ `SolveVelocityConstraintApplyLambda`.
    #[inline(always)]
    pub(crate) fn apply_total_lambda<const A: u8, const B: u8>(
        &self,
        v: &mut Velocities,
        c: &Contact,
        axis: Lanes,
        lambda: &mut f32,
        total: f32,
    ) -> bool {
        let delta = total - *lambda;
        *lambda = total;
        self.apply::<A, B>(v, c, axis, delta)
    }
}

impl AngularPart {
    /// C++ `ApplyVelocityStep`.
    #[inline(always)]
    fn apply<const A: u8, const B: u8>(&self, v: &mut Velocities, lambda: f32) -> bool {
        if lambda == 0.0 {
            return false;
        }
        if A == DYNAMIC {
            v.angular1 -= lambda * Lanes::from(self.i1);
        }
        if B == DYNAMIC {
            v.angular2 += lambda * Lanes::from(self.i2);
        }
        true
    }

    /// C++ `SolveVelocityConstraint`.
    #[inline(always)]
    pub(crate) fn solve_velocity<const A: u8, const B: u8>(
        &self,
        v: &mut Velocities,
        axis: Lanes,
        lambda: &mut f32,
        max: f32,
    ) -> bool {
        let jv = if B == STATIC {
            axis.dot(v.angular1)
        } else if A == STATIC {
            -axis.dot(v.angular2)
        } else {
            axis.dot(v.angular1 - v.angular2)
        };
        let total = clamp(*lambda + self.effective_mass * (jv - self.bias), -max, max);
        let delta = total - *lambda;
        *lambda = total;
        self.apply::<A, B>(v, delta)
    }
}

#[inline(never)]
fn warm_start<const A: u8, const B: u8>(
    c: &Contact,
    places: [u32; 2],
    l: &mut Lambdas,
    velocities: &mut [[Quad; 2]],
    ratio: f32,
) {
    let mut v = Velocities::load::<A, B>(velocities, places);
    let mut any = false;
    if c.flags & 1 != 0 {
        any |= c.friction1.warm_start::<A, B>(&mut v, c, Lanes::from(c.tangent1), &mut l[FRICTION1], ratio);
    }
    if c.flags & 2 != 0 {
        any |= c.friction2.warm_start::<A, B>(&mut v, c, Lanes::from(c.tangent2), &mut l[FRICTION2], ratio);
    }
    if c.flags & 4 != 0 {
        l[ANGULAR_FRICTION] *= ratio;
        any |= c.angular_friction.apply::<A, B>(&mut v, l[ANGULAR_FRICTION]);
    }
    let normal = Lanes::from(c.normal);
    for (point, l) in c.points.iter().zip(&mut l[POINTS..]).take(c.num_points.into()) {
        any |= point.warm_start::<A, B>(&mut v, c, normal, l, ratio);
    }
    if any {
        v.store::<A, B>(velocities, places, c);
    }
}

#[inline(never)]
fn solve_velocity<const A: u8, const B: u8>(
    c: &Contact,
    places: [u32; 2],
    l: &mut Lambdas,
    velocities: &mut [[Quad; 2]],
) -> bool {
    let (tangent1, tangent2, normal) = (Lanes::from(c.tangent1), Lanes::from(c.tangent2), Lanes::from(c.normal));
    let mut v = Velocities::load::<A, B>(velocities, places);
    let mut any = false;
    let num_points = c.num_points.into();

    // The highest friction, with the normal impulses of the iteration before. The normal comes last, because the last
    // things that are solved have the most effect.
    let (mut max_linear, mut max_angular) = (0.0, 0.0);
    if c.flags & 7 != 0 {
        for (lambda, distance) in l[POINTS..].iter().zip(&c.distances.0).take(num_points) {
            max_linear += lambda;
            max_angular += distance * lambda;
        }
        max_linear *= c.friction;
        max_angular *= c.friction;
    }

    if c.flags & 3 != 0 {
        // Also for a direction without mass, as C++: an infinite velocity gives 0 * infinity = NaN
        let mut lambda1 = c.friction1.get_total_lambda::<A, B>(&v, tangent1, l[FRICTION1]);
        let mut lambda2 = c.friction2.get_total_lambda::<A, B>(&v, tangent2, l[FRICTION2]);
        let total_sq = square(lambda1) + square(lambda2);
        if total_sq > square(max_linear) + f32::MIN_POSITIVE {
            let scale = mul_rsqrt_approximate(max_linear, total_sq);
            lambda1 *= scale;
            lambda2 *= scale;
        }
        any |= c.friction1.apply_total_lambda::<A, B>(&mut v, c, tangent1, &mut l[FRICTION1], lambda1);
        any |= c.friction2.apply_total_lambda::<A, B>(&mut v, c, tangent2, &mut l[FRICTION2], lambda2);
    }
    if c.flags & 4 != 0 {
        any |= c.angular_friction.solve_velocity::<A, B>(&mut v, normal, &mut l[ANGULAR_FRICTION], max_angular);
    }
    for (point, l) in c.points.iter().zip(&mut l[POINTS..]).take(num_points) {
        // A contact can only push
        let total = point.get_total_lambda::<A, B>(&v, normal, *l);
        // `std_max(total, 0.0)` with a branch: the CPU guesses it well, and then the next point does not wait for the sum.
        // The owner allowed this exception to the rule for min and max. The test `push_keeps_zero_and_nan` fails when a
        // compiler makes one instruction of it that gives other bits.
        if total < 0.0 {
            any |= point.apply_total_lambda::<A, B>(&mut v, c, normal, l, 0.0);
        } else {
            any |= point.apply_total_lambda::<A, B>(&mut v, c, normal, l, total);
        }
    }
    if any {
        v.store::<A, B>(velocities, places, c);
    }
    any
}

/// Solves the velocities of an island on its own copy of velocities and impulses. Keep it for the next island, to use its
/// memory again. For a batch of a large island it only has the impulses: see the functions with `batch`.
///
/// Order: [`load`](Self::load), [`warm_start`](Self::warm_start), several times
/// [`solve_velocity`](Self::solve_velocity), then [`store_velocities`](Self::store_velocities). When other constraints
/// change the same bodies, store after each function and call [`load_velocities`](Self::load_velocities)
/// before the next one.
#[derive(Default)]
pub struct ContactSolver {
    /// The handles of the contacts.
    contacts: Vec<u32>,
    /// For each contact the places of its bodies in `velocities`.
    places: Vec<[u32; 2]>,
    /// The bodies that the contacts change or read: the index, and [`KINEMATIC_BODY`].
    bodies: Vec<u32>,
    velocities: Vec<[Quad; 2]>,
    lambdas: Vec<Lambdas>,
    /// The place of a body by its index. It has old values: a place is only right when `bodies` has the body there.
    table: Vec<u32>,
}

/// Calls `f` with a copy of the velocities of both bodies, and writes those of dynamic bodies back. For a batch this is
/// faster than a copy for all its contacts: the CPU solves a contact while it waits for the velocities of the next one.
#[inline(always)]
fn with_velocities(c: &Contact, bodies: Bodies, f: impl FnOnce(&mut [[Quad; 2]])) {
    let (arrays, index1, index2) = (bodies.arrays(), c.body1.get_index(), c.body2.get_index());
    let mut v = [arrays.get_velocities(index1).map(Quad), arrays.get_velocities(index2).map(Quad)];
    f(&mut v);
    if c.kind / 3 == DYNAMIC {
        arrays.set_velocities(index1, v[0].map(|v| v.0));
    }
    if c.kind % 3 == DYNAMIC {
        arrays.set_velocities(index2, v[1].map(|v| v.0));
    }
}

/// The bit of a body that does not change.
const KINEMATIC_BODY: u32 = 1 << 31;

impl ContactSolver {
    /// Starts with these contacts, and copies the velocities of their bodies.
    pub fn load(&mut self, contacts: &Contacts, handles: &[AtomicU32], bodies: Bodies) {
        self.contacts.clear();
        self.places.clear();
        self.bodies.clear();
        self.lambdas.clear();
        let max_bodies = bodies.arrays().len() as usize;
        if self.table.len() < max_bodies {
            // Not with `resize`: this gets zeroed memory of the system, and pages that nobody reads cost nothing
            self.table = vec![0; max_bodies];
        }
        for handle in handles {
            let handle = handle.load(Relaxed);
            let c = contacts.get(handle);
            let places = [self.place(c.body1, c.kind / 3), self.place(c.body2, c.kind % 3)];
            self.contacts.push(handle);
            self.places.push(places);
            self.lambdas.push(c.lambdas);
        }
        self.load_velocities(bodies);
    }

    /// The place for the velocities of a body, 0 for a static body because it has none.
    fn place(&mut self, body: BodyID, motion_type: u8) -> u32 {
        if motion_type == STATIC {
            return 0;
        }
        let index = body.get_index() as usize;
        let body = body.get_index() | if motion_type == KINEMATIC { KINEMATIC_BODY } else { 0 };
        let place = self.table[index];
        if self.bodies.get(place as usize) == Some(&body) {
            return place;
        }
        let place = self.bodies.len() as u32;
        self.table[index] = place;
        self.bodies.push(body);
        place
    }

    /// Copies the velocities again.
    pub fn load_velocities(&mut self, bodies: Bodies) {
        let arrays = bodies.arrays();
        self.velocities.clear();
        let velocity = |body: &u32| arrays.get_velocities(body & !KINEMATIC_BODY).map(Quad);
        self.velocities.extend(self.bodies.iter().map(velocity));
    }

    /// The dynamic bodies and their places.
    fn dynamic_bodies(&self) -> impl Iterator<Item = (u32, &[Quad; 2])> {
        self.bodies.iter().copied().zip(&self.velocities).filter(|(body, _)| body & KINEMATIC_BODY == 0)
    }

    /// Writes the velocities of the dynamic bodies.
    pub fn store_velocities(&self, bodies: Bodies) {
        for (body, velocities) in self.dynamic_bodies() {
            bodies.arrays().set_velocities(body, velocities.map(|v| v.0));
        }
    }

    /// Applies the impulses of the last step. C++ calls it `WarmStartVelocityConstraints`.
    pub fn warm_start(
        &mut self,
        contacts: &Contacts,
        bodies: Bodies,
        warm_start_impulse_ratio: f32,
        steps: Option<&mut CalculateSolverSteps>,
    ) {
        profile!("ContactConstraintManager::WarmStartVelocityConstraints");
        for ((&handle, &places), l) in self.contacts.iter().zip(&self.places).zip(&mut self.lambdas) {
            let c = contacts.get(handle);
            dispatch!(c.kind, warm_start(c, places, l, &mut self.velocities, warm_start_impulse_ratio));
        }
        if let Some(steps) = steps {
            // C++ adds a body once for each contact, which gives the same
            self.dynamic_bodies().for_each(|(body, _)| steps.add_body(bodies.get(body)));
            let reports =
                self.contacts.iter().filter(|&&handle| contacts.get(handle).flags & Contact::REPORT_SOLVED != 0);
            reports.for_each(|_| steps.mark_on_contact_solved_callback());
        }
    }

    /// [`load`](Self::load) for a batch of a large island: the velocities stay with the bodies.
    pub fn load_batch(&mut self, contacts: &Contacts, handles: &[AtomicU32]) {
        self.contacts.clear();
        self.contacts.extend(handles.iter().map(|handle| handle.load(Relaxed)));
        self.lambdas.clear();
        self.lambdas.extend(self.contacts.iter().map(|&handle| contacts.get(handle).lambdas));
    }

    /// [`warm_start`](Self::warm_start) for a batch.
    pub fn warm_start_batch(&mut self, contacts: &Contacts, bodies: Bodies, ratio: f32) {
        profile!("ContactConstraintManager::WarmStartVelocityConstraints");
        for (&handle, l) in self.contacts.iter().zip(&mut self.lambdas) {
            let c = contacts.get(handle);
            with_velocities(c, bodies, |v| dispatch!(c.kind, warm_start(c, [0, 1], l, v, ratio)));
        }
    }

    /// [`solve_velocity`](Self::solve_velocity) for a batch.
    pub fn solve_velocity_batch(&mut self, contacts: &Contacts, bodies: Bodies) {
        profile!("ContactConstraintManager::SolveVelocityConstraints");
        for (&handle, l) in self.contacts.iter().zip(&mut self.lambdas) {
            let c = contacts.get(handle);
            with_velocities(c, bodies, |v| {
                dispatch!(c.kind, solve_velocity(c, [0, 1], l, v));
            });
        }
    }

    /// One iteration. Returns true when an impulse was applied. C++ calls it `SolveVelocityConstraints`.
    pub fn solve_velocity(&mut self, contacts: &Contacts) -> bool {
        profile!("ContactConstraintManager::SolveVelocityConstraints");
        let mut any = false;
        for ((&handle, &places), l) in self.contacts.iter().zip(&self.places).zip(&mut self.lambdas) {
            let c = contacts.get(handle);
            any |= dispatch!(c.kind, solve_velocity(c, places, l, &mut self.velocities));
        }
        any
    }

    /// The contacts.
    pub fn handles(&self) -> &[u32] {
        &self.contacts
    }

    /// The impulses, in the order of [`handles`](Self::handles).
    pub fn lambdas(&self) -> &[Lambdas] {
        &self.lambdas
    }
}

/// X, Y and Z of the 4 points of a contact.
pub(crate) type Points = [Lanes; 3];

/// Point `i`.
#[inline(always)]
pub(crate) fn point(p: &Points, i: usize) -> Vec3 {
    Vec3::new(p[0].to_array()[i], p[1].to_array()[i], p[2].to_array()[i])
}

#[inline(always)]
pub(crate) fn load_points(p: &[Quad; 3]) -> Points {
    [p[0].into(), p[1].into(), p[2].into()]
}

/// The same vector in all lanes.
#[inline(always)]
pub(crate) fn normals(v: Vec3) -> Points {
    [Lanes::splat(v.get_x()), Lanes::splat(v.get_y()), Lanes::splat(v.get_z())]
}

/// `Mat44::multiply_3x3` with each point.
#[inline(always)]
pub(crate) fn multiply(m: &Columns, p: &Points) -> Points {
    let (a, b, c) = (m.0[0].to_array(), m.0[1].to_array(), m.0[2].to_array());
    let row = |k: usize| p[0] * a[k] + p[1] * b[k] + p[2] * c[k];
    [row(0), row(1), row(2)]
}

/// `Vec3::cross` of each point with `v`.
#[inline(always)]
pub(crate) fn cross(p: &Points, v: &Points) -> Points {
    let [x, y, z] = *v;
    [z * p[1] - p[2] * y, x * p[2] - p[0] * z, y * p[0] - p[1] * x]
}

/// `Vec3::dot` for each point.
#[inline(always)]
pub(crate) fn dot(a: &Points, b: &Points) -> Lanes {
    (a[0] * b[0] + a[1] * b[1]) + (a[2] * b[2] + Lanes::zero())
}

/// `effective_mass` for each lane.
#[inline(always)]
pub(crate) fn effective_masses(inverse: Lanes) -> Lanes {
    Lanes::select_less(inverse, Lanes::splat(f32::MIN_POSITIVE), Lanes::zero(), Lanes::splat(1.0) / inverse)
}

/// [`BodyRef::get_inverse_inertia_for_rotation`] times `scale`, faster when no axis is locked.
#[inline(always)]
pub(crate) fn inverse_inertia(body: BodyRef, rotation: &Columns, scale: f32, dofs: u8) -> Columns {
    let (axes, d) = (body.get_inertia().get_axes(), body.get_inertia().get_inverse_diagonal());
    let r = rotation.multiply(&Columns([axes[0].into(), axes[1].into(), axes[2].into()]));
    let s = Columns([d.get_x() * r.0[0], d.get_y() * r.0[1], d.get_z() * r.0[2]]);
    let m = r.multiply_right_transposed(&s).scaled(scale);
    if dofs & 56 == 56 {
        return m;
    }
    // One by one, or the compiler has `m` in memory in both cases
    let [x, y, z] = lock_inertia_slow(&[m.0[0].into(), m.0[1].into(), m.0[2].into()], dofs);
    Columns([x.into(), y.into(), z.into()])
}

/// The masks before or after the scale give the same bits, because the scale is not negative.
#[cold]
#[inline(never)]
fn lock_inertia_slow(m: &[Quad; 3], dofs: u8) -> [Quad; 3] {
    let mask = dofs_mask(dofs, UVec4::new(8, 16, 32, 0));
    let rows = [mask.splat_x(), mask.splat_y(), mask.splat_z()];
    [0, 1, 2].map(|i| and(m[i], Vec4::and(mask, rows[i])))
}

/// The poses do not change while C++ goes over the points, so all of them are calculated together, one in each lane.
fn solve_position<const A: u8, const B: u8>(c: &Contact, bodies: Bodies, settings: &PhysicsSettings) -> bool {
    let (index1, index2) = (c.body1.get_index(), c.body2.get_index());
    let arrays = bodies.arrays();
    let delta = Vec3::from(arrays.get_center_of_mass_position(index1) - arrays.get_center_of_mass_position(index2));
    let rotations =
        [Columns::rotation(arrays.get_rotation_lanes(index1)), Columns::rotation(arrays.get_rotation_lanes(index2))];
    let r = [
        multiply(&rotations[0], &load_points(&c.local_points[0])),
        multiply(&rotations[1], &load_points(&c.local_points[1])),
    ];
    let (delta, normal) = (normals(delta), c.normal.0);
    let axis = |k: usize| (r[1][k] - r[0][k] - delta[k]) * normal[k];
    // Negative when the bodies are in each other. A little of that is allowed, or the contact would come and go. The
    // maximum prevents a large impulse.
    let separations = (axis(0) + axis(1)) + (axis(2) + Lanes::zero()) + Lanes::splat(settings.penetration_slop);
    let min = Lanes::splat(-settings.max_penetration_distance);
    let separations = Lanes::select_less(separations, min, min, separations);
    let hits = separations.less(Lanes::zero()) & ((1 << c.num_points) - 1);
    if hits != 0 {
        correct_position::<A, B>(c, bodies, settings.baumgarte, &r, &separations, hits, &rotations);
    }
    hits != 0
}

/// `hits` has a bit for each point to correct.
#[inline(never)]
fn correct_position<const A: u8, const B: u8>(
    c: &Contact,
    bodies: Bodies,
    baumgarte: f32,
    [r1, r2]: &[Points; 2],
    separations: &Lanes,
    mut hits: u32,
    rotations: &[Columns; 2],
) {
    let (index1, index2) = (c.body1.get_index(), c.body2.get_index());
    let arrays = bodies.arrays();
    let (mut position1, mut position2) =
        (arrays.get_center_of_mass_position(index1), arrays.get_center_of_mass_position(index2));
    let (mut rotation1, mut rotation2) = (arrays.get_rotation_lanes(index1), arrays.get_rotation_lanes(index2));

    let mut inverse = Lanes::zero();
    // The steps of the rotations for an impulse of 1, by point
    let (mut i1, mut i2) = ([Lanes::zero(); 4], [Lanes::zero(); 4]);
    let axis = normals(Vec3::from(Lanes::from(c.normal)));
    if A == DYNAMIC {
        let r1_axis = cross(r1, &axis);
        let inertia = inverse_inertia(bodies.get(index1), &rotations[0], c.inv_inertia_scale1, c.dofs1);
        let [x, y, z] = multiply(&inertia, &r1_axis);
        inverse = Lanes::splat(c.inv_mass1) + dot(&[x, y, z], &r1_axis);
        i1 = Lanes::transpose([x, y, z, Lanes::zero()]);
    }
    if B == DYNAMIC {
        let r2_axis = cross(r2, &axis);
        let inertia = inverse_inertia(bodies.get(index2), &rotations[1], c.inv_inertia_scale2, c.dofs2);
        let [x, y, z] = multiply(&inertia, &r2_axis);
        inverse += Lanes::splat(c.inv_mass2) + dot(&[x, y, z], &r2_axis);
        i2 = Lanes::transpose([x, y, z, Lanes::zero()]);
    }
    let (effective_masses, separations) = (effective_masses(inverse).to_array(), separations.to_array());

    let normal = Lanes::from(c.normal);
    while hits != 0 {
        let i = hits.trailing_zeros() as usize & 3;
        hits &= hits - 1;
        let lambda = -effective_masses[i] * baumgarte * separations[i];
        if A == DYNAMIC {
            position1 -= Vec3::from(lock_translation((lambda * c.inv_mass1) * normal, c.dofs1));
            debug_assert!(!position1.is_nan());
            rotation1 = rotation_step(rotation1, lambda * i1[i], -1.0);
        }
        if B == DYNAMIC {
            position2 += Vec3::from(lock_translation((lambda * c.inv_mass2) * normal, c.dofs2));
            debug_assert!(!position2.is_nan());
            rotation2 = rotation_step(rotation2, lambda * i2[i], 1.0);
        }
    }
    if A == DYNAMIC {
        arrays.set_center_of_mass_position(index1, position1);
        arrays.set_rotation_lanes(index1, rotation1);
    }
    if B == DYNAMIC {
        arrays.set_center_of_mass_position(index2, position2);
        arrays.set_rotation_lanes(index2, rotation2);
    }
}

/// The bits of [`Vec4::sin_cos`]. Most steps are small: the quadrant is then 0, and what depends on it changes nothing.
/// Not for an angle of 0, because the sine of -0 has another sign here.
#[inline(always)]
fn sin_cos(angle: f32) -> (f32, f32) {
    debug_assert!(angle != 0.0);
    if angle.abs() < 0.78 {
        let x2 = angle * angle;
        let c =
            ((2.443315711809948e-5 * x2 - 1.388731625493765e-3) * x2 + 4.166664568298827e-2) * x2 * x2 - 0.5 * x2 + 1.0;
        let s = ((-1.9515295891e-4 * x2 + 8.3321608736e-3) * x2 - 1.6666654611e-1) * x2 * angle + angle;
        (s, c)
    } else {
        let (s, c) = Vec4::replicate(angle).sin_cos();
        (s.get_x(), c.get_x())
    }
}

/// Rotates by the angle `sign * |step|` around `step`.
#[inline(always)]
pub(crate) fn rotation_step(rotation: Lanes, step: Lanes, sign: f32) -> Lanes {
    // The first order approximation R(t + dt) = R(t) + 1/2 * w(t) * R(t) * dt is not good enough for kinematic bodies
    // that go to a new pose, so make a quaternion from the axis and the angle. Shorter steps than 1.0e-15 are skipped:
    // above that, components whose square is denormal do not matter for the length of the axis.
    let len = step.dot(step).sqrt();
    if len > 1.0e-15 {
        // `Quat::rotation(step / len, sign * len)`
        let (s, c) = sin_cos(0.5 * (sign * len));
        let [x, y, z, _] = (step / Lanes::splat(len) * s).to_array();
        let rotation = Lanes::new(x, y, z, c).multiply_quat(rotation).normalized_quat();
        // Before the body has it: the cleanup after the panic calculates the bounding box
        debug_assert!(!rotation.is_nan());
        rotation
    } else {
        rotation
    }
}

impl Contacts {
    /// Sorts the contacts of an island into an order that does not depend on the threads. C++ calls it `SortContacts`.
    pub fn sort(&self, handles: &[AtomicU32]) {
        profile!("ContactConstraintManager::SortContacts");
        let key = |handle: &AtomicU32| {
            let handle = handle.load(Relaxed);
            let [low, high] = self.get(handle).sort_key;
            (u64::from(high) << 32 | u64::from(low), handle)
        };
        let mut sorted: Vec<_> = handles.iter().map(key).collect();
        quick_sort(&mut sorted, |a, b| {
            if a.0 != b.0 {
                return a.0 < b.0;
            }
            // A hash can be equal for two contacts
            let ids = |handle| (self.get(handle).body1, self.get(handle).body2);
            debug_assert!(a.1 == b.1 || ids(a.1) != ids(b.1), "Hash collision, ordering will be inconsistent");
            ids(a.1) < ids(b.1)
        });
        handles.iter().zip(sorted).for_each(|(to, (_, handle))| to.store(handle, Relaxed));
    }

    /// One iteration for the positions. Returns true when an impulse was applied. C++ calls it
    /// `SolvePositionConstraints`.
    pub fn solve_position(&self, handles: &[AtomicU32], bodies: Bodies, settings: &PhysicsSettings) -> bool {
        profile!("ContactConstraintManager::SolvePositionConstraints");
        let mut any = false;
        for handle in handles {
            let c = self.get(handle.load(Relaxed));
            any |= dispatch!(c.kind, solve_position(c, bodies, settings));
        }
        any
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_math::{Mat44, Quat};

    /// Small and large angles, with both signs.
    #[test]
    fn sin_cos_has_the_bits_of_the_math_library() {
        for i in 1..200_000 {
            let angle = f32::from_bits(i * 5387);
            for angle in [angle, -angle] {
                let (s, c) = sin_cos(angle);
                let (expected_s, expected_c) = Vec4::replicate(angle).sin_cos();
                assert_eq!(s.to_bits(), expected_s.get_x().to_bits(), "sin {angle}");
                assert_eq!(c.to_bits(), expected_c.get_x().to_bits(), "cos {angle}");
            }
        }
    }

    /// `std_max(-0, 0)` is -0 and `std_max(NaN, 0)` is NaN. `fmaxnm` of arm64 gives 0 for both.
    #[test]
    fn push_keeps_zero_and_nan() {
        // Without mass and with a bias, the total impulse is the old one minus 0. NaN is the last, because it spreads.
        let old = [-0.0, -1.0, 2.0, f32::NAN];
        for kind in [2, 5, 6, 7, 8] {
            let mut contact = Contact { kind, num_points: 4, ..Contact::default() };
            contact.points.iter_mut().for_each(|point| point.r2.0[3] = 1.0);
            let mut lambdas = Lambdas::default();
            lambdas[POINTS..POINTS + 4].copy_from_slice(&old);
            let (c, l) = (black_box(&contact), black_box(&mut lambdas));
            let mut velocities = black_box([[Quad::default(); 2]; 2]);
            dispatch!(c.kind, solve_velocity(c, [0, 1], l, &mut velocities));

            let [zero, negative, positive, nan] = [0, 1, 2, 3].map(|i| l[POINTS + i]);
            assert_eq!(zero.to_bits(), (-0.0_f32).to_bits(), "kind {kind}: {zero}");
            assert_eq!((negative.to_bits(), positive), (0, 2.0), "kind {kind}");
            assert!(nan.is_nan(), "kind {kind}: {nan}");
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

    /// C++ corrects only a separation below 0.
    #[test]
    fn bodies_that_touch_need_no_correction() {
        let manager = BodyManager::new(2, 0, std::sync::Arc::new(Layers));
        let [body1, body2] = [EMotionType::Static, EMotionType::Dynamic].map(|motion_type| {
            let shape = SphereShape::new(1.0, None).unwrap();
            let (position, rotation) = (rustyjolt_math::RVec3::zero(), Quat::identity());
            let settings = BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer(0));
            manager.add_body(Body::new(&settings, &Layers).unwrap()).ok().unwrap()
        });
        let lock = manager.lock_all_bodies();
        let normal = Quad([0.0, 1.0, 0.0, 0.0]);
        let c = Contact { body1, body2, kind: 2, num_points: 1, normal, ..Contact::default() };
        for (separation, is_corrected) in [(0.0, false), (-0.0, false), (0.1, false), (-0.1, true)] {
            let settings = PhysicsSettings { penetration_slop: separation, ..PhysicsSettings::default() };
            let result = solve_position::<STATIC, DYNAMIC>(&c, lock.bodies(), &settings);
            assert_eq!(result, is_corrected, "{separation}");
        }
    }

    /// With a lever that is almost 0, the angle is too large for `sin_cos`.
    #[test]
    #[cfg_attr(panic = "abort", ignore = "catches a panic")]
    #[cfg(debug_assertions)]
    fn a_pose_that_is_nan_does_not_reach_the_body() {
        let manager = BodyManager::new(2, 0, std::sync::Arc::new(Layers));
        let [body1, body2] = [EMotionType::Static, EMotionType::Dynamic].map(|motion_type| {
            let shape = SphereShape::new(1.0, None).unwrap();
            let (position, rotation) = (rustyjolt_math::RVec3::zero(), Quat::identity());
            let settings = BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer(0));
            manager.add_body(Body::new(&settings, &Layers).unwrap()).ok().unwrap()
        });
        let lock = manager.lock_all_bodies();
        let mut c =
            Contact { body1, body2, kind: 2, num_points: 1, dofs2: 63, inv_inertia_scale2: 1.0, ..Contact::default() };
        c.normal = Quad([0.0, 1.0, 0.0, 0.0]);
        c.local_points[1][0] = Quad([1.0e-15, 0.0, 0.0, 0.0]);
        let settings = PhysicsSettings { penetration_slop: -0.1, ..PhysicsSettings::default() };
        // The second makes only the position NaN
        for inv_mass2 in [0.0, f32::INFINITY] {
            c.inv_mass2 = inv_mass2;
            let solve = || solve_position::<STATIC, DYNAMIC>(&c, lock.bodies(), &settings);
            assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(solve)).is_err(), "{inv_mass2}");
            let body = lock.bodies().get(body2.get_index());
            assert_eq!(body.get_rotation(), Quat::identity());
            assert_eq!(body.get_center_of_mass_position(), rustyjolt_math::RVec3::zero());
        }
    }

    /// The functions for four points give the bits of the math library, also the sign of 0.
    #[test]
    fn points_have_the_bits_of_the_math_library() {
        const VALUES: [f32; 5] = [0.0, -0.0, 0.3, -0.7, 1.9];
        let vectors: Vec<_> =
            (0..128).map(|i| Vec3::new(VALUES[i % 5], VALUES[i / 5 % 5], VALUES[i / 25 % 5])).collect();
        let bits = |v: Vec3| [0, 1, 2].map(|k| v[k].to_bits());
        for (n, p) in vectors.as_chunks::<4>().0.iter().enumerate() {
            let [x, y, z, _] = Lanes::transpose([p[0].into(), p[1].into(), p[2].into(), p[3].into()]);
            let points = [x, y, z];
            for &v in &vectors {
                let q = Quat::new(v[0], v[1], v[2], VALUES[n % 4] + 0.1).normalized();
                let m = Mat44::rotation(q);
                let (rotated, crossed) = (multiply(&Columns::rotation(q), &points), cross(&points, &normals(v)));
                let dots = dot(&points, &normals(v));
                let steps = [1.0, -1.0].map(|sign| (sign, p[n % 4], rotation_step(q.into(), p[n % 4].into(), sign)));
                for i in 0..4 {
                    assert_eq!(bits(point(&points, i)), bits(p[i]));
                    assert_eq!(bits(point(&rotated, i)), bits(m.multiply_3x3(p[i])), "multiply {q:?} {:?}", p[i]);
                    assert_eq!(bits(point(&crossed, i)), bits(p[i].cross(v)), "cross {:?} {v:?}", p[i]);
                    assert_eq!(dots.to_array()[i].to_bits(), p[i].dot(v).to_bits(), "dot {:?} {v:?}", p[i]);
                }
                for (sign, step, result) in steps {
                    let len = step.length();
                    let expected =
                        if len > 1.0e-15 { (Quat::rotation(step / len, sign * len) * q).normalized() } else { q };
                    let bits = |q: Lanes| q.to_array().map(f32::to_bits);
                    assert_eq!(bits(result), bits(expected.into()), "rotation_step {q:?} {step:?} {sign}");
                }
            }
        }
    }
}
