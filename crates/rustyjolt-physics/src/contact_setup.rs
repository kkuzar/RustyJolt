// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Makes a [`Contact`] from a manifold. See `CreateConstraint` and the functions `Calculate...ConstraintProperties` in
//! `ContactConstraintManager.cpp` and `ContactConstraintPart.h`.

use crate::*;
use contact_constraint::*;
use contact_solver::{Points, columns, cross, dot, inverse_inertia, lanes, multiply, point};
use rustyjolt_math::{Mat44, Vec3, Vec4, std_max, std_min};

/// The values of the step for a new contact.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct ContactSetup<'a> {
    pub settings: &'a PhysicsSettings,
    pub gravity: Vec3,
    pub delta_time: f32,
}

/// The contact points with their impulses of the last step. A quad has a value of each point, so that all are calculated
/// together. What is behind the last point is not used.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ContactSetupPoints {
    pub num_points: usize,
    /// Relative to the center of mass of body 1 and of body 2, in world space.
    pub r: [Points; 2],
    /// How deep the bodies are in each other at each point.
    pub penetration: Quad,
    /// In the space of body 1 and of body 2.
    pub local: [Points; 2],
    /// The impulses of the last step.
    pub lambdas: Quad,
}

#[inline(always)]
pub(crate) fn quad(v: Vec3, w: f32) -> Quad {
    Quad([v.get_x(), v.get_y(), v.get_z(), w])
}

/// Mass and inertia with the scale of the settings.
struct Masses {
    inv_mass1: f32,
    inv_mass2: f32,
    inv_inertia1: [Vec4; 3],
    inv_inertia2: [Vec4; 3],
}

#[inline(always)]
pub(crate) fn effective_mass(inverse: f32) -> f32 {
    if inverse < f32::MIN_POSITIVE { 0.0 } else { 1.0 / inverse }
}

impl Masses {
    /// The parts for 4 axes, one in each lane: for `r1 x axis` and `r2 x axis` the products with the inverse inertia, and the
    /// effective mass. C++ `ContactConstraintPart::CalculateConstraintProperties`.
    #[inline(always)]
    fn parts<const A: u8, const B: u8>(&self, r1_axis: &Points, r2_axis: &Points) -> ([Points; 2], Quad) {
        let mut i = [Points::default(); 2];
        let mut inverse = Quad::default();
        if A == DYNAMIC {
            i[0] = multiply(&self.inv_inertia1, r1_axis);
            let d = dot(&i[0], r1_axis);
            inverse = lanes(|k| self.inv_mass1 + d.0[k]);
        }
        if B == DYNAMIC {
            i[1] = multiply(&self.inv_inertia2, r2_axis);
            let d = dot(&i[1], r2_axis);
            inverse = lanes(|k| inverse.0[k] + (self.inv_mass2 + d.0[k]));
        }
        (i, lanes(|k| effective_mass(inverse.0[k])))
    }
}

/// Four vectors with W, from their X, Y, Z and W.
#[inline(always)]
fn transpose([x, y, z]: &Points, w: &Quad) -> [Quad; 4] {
    let row = |i: usize| Quad([x.0[i], y.0[i], z.0[i], w.0[i]]);
    [row(0), row(1), row(2), row(3)]
}

/// The parts of a contact from the values in lanes.
#[inline(always)]
fn contact_parts(r: [&Points; 2], i: &[Points; 2], effective_mass: &Quad, bias: &Quad) -> [ContactPart; 4] {
    let (r1, r2) = (transpose(r[0], effective_mass), transpose(r[1], bias));
    let (i1, i2) = (transpose(&i[0], &Quad::default()), transpose(&i[1], &Quad::default()));
    let part = |k: usize| ContactPart { r1: r1[k], r2: r2[k], i1: i1[k], i2: i2[k] };
    [part(0), part(1), part(2), part(3)]
}

impl ContactSetup<'_> {
    /// Calculates the parts of a contact, for the solver and for the position phase. One of the bodies is dynamic.
    /// `rotations` are the matrices of the rotations of the bodies. `contact` can have old values, and this sets all but its
    /// sort key and its handle.
    pub(crate) fn create(
        &self,
        contact: &mut Contact,
        bodies: [BodyRef; 2],
        rotations: [Mat44; 2],
        normal: Vec3,
        points: &ContactSetupPoints,
        friction_lambdas: [f32; 3],
        settings: &ContactSettings,
    ) {
        let kind = bodies[0].get_motion_type() as u8 * 3 + bodies[1].get_motion_type() as u8;
        contact.kind = kind;
        dispatch!(kind, create(self, contact, bodies, rotations, normal, points, friction_lambdas, settings));
    }

    /// The velocity along the normal that the contact must have, with restitution. C++
    /// `CalculateNonPenetrationConstraintProperties`.
    fn restitution_bias<const A: u8, const B: u8>(
        &self,
        [body1, body2]: [BodyRef; 2],
        [r1, r2]: [Vec3; 2],
        normal: Vec3,
        restitution: f32,
        speculative_bias: f32,
    ) -> f32 {
        let velocity = |body: BodyRef, r| body.get_linear_velocity() + body.get_angular_velocity().cross(r);
        let relative_velocity = if B == STATIC {
            -velocity(body1, r1)
        } else if A == STATIC {
            velocity(body2, r2)
        } else {
            velocity(body2, r2) - velocity(body1, r1)
        };
        let normal_velocity = relative_velocity.dot(normal);
        // Restitution only if the bodies will touch in this step. When other constraints prevent that, it is wrong.
        // The body also bounces from where it is, so it seems to move faster for one frame.
        if normal_velocity < -self.settings.min_velocity_for_restitution && normal_velocity < -speculative_bias {
            // The forces were already applied for the whole step, which would add energy: cancel their velocity
            let mut acceleration = if B == STATIC {
                -self.gravity * body1.get_gravity_factor()
            } else if A == STATIC {
                self.gravity * body2.get_gravity_factor()
            } else {
                self.gravity * (body2.get_gravity_factor() - body1.get_gravity_factor())
            };
            if A == DYNAMIC {
                acceleration -= body1.get_accumulated_force() * body1.get_inverse_mass();
            }
            if B == DYNAMIC {
                acceleration += body2.get_accumulated_force() * body2.get_inverse_mass();
            }
            // Only the forces towards the contact
            let force_delta_velocity = std_min(0.0, acceleration.dot(normal) * self.delta_time);
            return restitution * (normal_velocity - force_delta_velocity);
        }
        speculative_bias
    }
}

#[inline(never)]
fn create<const A: u8, const B: u8>(
    setup: &ContactSetup,
    c: &mut Contact,
    bodies: [BodyRef; 2],
    rotations: [Mat44; 2],
    normal: Vec3,
    points: &ContactSetupPoints,
    friction_lambdas: [f32; 3],
    settings: &ContactSettings,
) {
    let [body1, body2] = bodies;
    let (mut inv_mass1, mut inv_mass2) = (0.0, 0.0);
    (c.dofs1, c.dofs2) = (0, 0);
    c.lambdas = Lambdas::default();
    let (mut inv_inertia1, mut inv_inertia2) = ([Vec4::zero(); 3], [Vec4::zero(); 3]);
    if A == DYNAMIC {
        inv_mass1 = settings.inv_mass_scale1 * body1.get_inverse_mass();
        c.dofs1 = body1.get_allowed_dofs().0;
        inv_inertia1 = inverse_inertia(body1, &columns(rotations[0]), settings.inv_inertia_scale1, c.dofs1);
    }
    if B == DYNAMIC {
        inv_mass2 = settings.inv_mass_scale2 * body2.get_inverse_mass();
        c.dofs2 = body2.get_allowed_dofs().0;
        inv_inertia2 = inverse_inertia(body2, &columns(rotations[1]), settings.inv_inertia_scale2, c.dofs2);
    }
    let masses = Masses { inv_mass1, inv_mass2, inv_inertia1, inv_inertia2 };

    c.body1 = body1.get_id();
    c.body2 = body2.get_id();
    c.num_points = points.num_points as u8;
    c.normal = quad(normal, 0.0);
    c.inv_mass1 = inv_mass1;
    c.inv_mass2 = inv_mass2;
    c.inv_inertia_scale1 = settings.inv_inertia_scale1;
    c.inv_inertia_scale2 = settings.inv_inertia_scale2;
    c.friction = settings.combined_friction;
    c.flags = if settings.report_contact_solved { Contact::REPORT_SOLVED } else { 0 };
    let tangent1 = normal.get_normalized_perpendicular();
    let tangent2 = normal.cross(tangent1);
    c.tangent1 = quad(tangent1, 0.0);
    c.tangent2 = quad(tangent2, 0.0);

    debug_assert!(normal.is_normalized(1.0e-5));

    let ([r1, r2], num_points) = (&points.r, points.num_points);
    // Without penetration the bodies can come closer until they touch.
    // See: GDC 2013: "Physics for Game Programmers; Continuous Collision" - Erin Catto
    let mut bias = lanes(|i| std_max(0.0, -points.penetration.0[i] / setup.delta_time));
    if settings.combined_restitution > 0.0 {
        for i in 0..num_points {
            let r = [point(r1, i), point(r2, i)];
            let restitution = settings.combined_restitution;
            bias.0[i] = setup.restitution_bias::<A, B>(bodies, r, normal, restitution, bias.0[i]);
        }
    }
    let r1_axis = if A != STATIC { cross(r1, &c.normal) } else { Points::default() };
    let r2_axis = if B != STATIC { cross(r2, &c.normal) } else { Points::default() };
    let (i, masses1) = masses.parts::<A, B>(&r1_axis, &r2_axis);
    c.points = contact_parts([&r1_axis, &r2_axis], &i, &masses1, &bias);
    c.local_points = points.local;
    // An impulse without mass is 0, here and below
    let lambdas = lanes(|i| if masses1.0[i] != 0.0 { points.lambdas.0[i] } else { 0.0 });
    c.lambdas[POINTS..POINTS + MAX_CONTACT_POINTS].copy_from_slice(&lambdas.0);

    // Without friction all of it is 0
    c.angular_friction = AngularPart::default();
    if settings.combined_friction > 0.0 {
        debug_assert!(tangent1.is_normalized(1.0e-5) && tangent2.is_normalized(1.0e-5));
        // The average of the points of each body. A point in the middle of both bodies would be wrong for a contact that
        // does not touch yet.
        let average = |r: &Points| (1..num_points).fold(point(r, 0), |sum, i| sum + point(r, i)) / num_points as f32;
        let (friction1, friction2) = (average(r1), average(r2));

        let n = c.normal.0;
        let delta = |k: usize| lanes(|i| r1[k].0[i] - friction1[k]);
        let delta = [delta(0), delta(1), delta(2)];
        let along = dot(&delta, &normals(normal));
        let across = |k: usize| lanes(|i| delta[k].0[i] - along.0[i] * n[k]);
        let across = [across(0), across(1), across(2)];
        let length_sq = dot(&across, &across);
        c.distances = lanes(|i| length_sq.0[i].sqrt());

        // The lanes: along both tangents, and around the normal
        let angular_velocity = settings.relative_angular_surface_velocity;
        let surface_velocity = settings.relative_linear_surface_velocity + angular_velocity.cross(friction1);
        let column = |a: Vec3, b: Vec3, c: Vec3| {
            let column = |k: usize| Quad([a[k], b[k], c[k], 0.0]);
            [column(0), column(1), column(2)]
        };
        let axes = column(tangent1, tangent2, normal);
        let bias = dot(&axes, &column(surface_velocity, surface_velocity, angular_velocity));
        let r1_axis = column(friction1.cross(tangent1), friction1.cross(tangent2), normal);
        let r2_axis = column(friction2.cross(tangent1), friction2.cross(tangent2), normal);
        let r1_axis = if A != STATIC { r1_axis } else { Points::default() };
        let r2_axis = if B != STATIC { r2_axis } else { Points::default() };
        let (i, effective_masses) = masses.parts::<A, B>(&r1_axis, &r2_axis);
        let parts = contact_parts([&r1_axis, &r2_axis], &i, &effective_masses, &bias);
        (c.friction1, c.friction2) = (parts[0], parts[1]);
        let mut effective_masses = effective_masses.0;
        effective_masses[2] = 0.0;
        // One point has no friction around the normal
        if num_points > 1 {
            // C++ `AngularFrictionConstraintPart::CalculateConstraintProperties`
            debug_assert!(normal.is_normalized(1.0e-4));
            let (i1, i2) = (point(&i[0], 2), point(&i[1], 2));
            let sum = if A != DYNAMIC {
                i2
            } else if B != DYNAMIC {
                i1
            } else {
                i1 + i2
            };
            effective_masses[2] = effective_mass(normal.dot(sum));
            c.angular_friction =
                AngularPart { i1: parts[2].i1, i2: parts[2].i2, effective_mass: effective_masses[2], bias: bias.0[2] };
        }
        for (i, place) in [FRICTION1, FRICTION2, ANGULAR_FRICTION].into_iter().enumerate() {
            if effective_masses[i] != 0.0 {
                c.flags |= 1 << i;
                c.lambdas[place] = friction_lambdas[i];
            }
        }
    } else {
        (c.friction1, c.friction2, c.distances) = Default::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_math::{Quat, RVec3};

    struct Layers;

    impl BroadPhaseLayerInterface for Layers {
        fn get_num_broad_phase_layers(&self) -> u32 {
            1
        }

        fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
            BroadPhaseLayer(0)
        }
    }

    fn body(motion_type: EMotionType, allowed_dofs: EAllowedDOFs) -> Body {
        let shape = SphereShape::new(1.0, None).unwrap();
        let (position, rotation) = (RVec3::zero(), Quat::identity());
        let mut settings = BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer(0));
        settings.allowed_dofs = allowed_dofs;
        Body::new(&settings, &Layers).unwrap()
    }

    /// The memory of a contact is used again, and nothing of the old contact may stay.
    #[test]
    fn reused_contact_is_like_a_new_one() {
        // It can still turn around the normal, so that all parts of the friction are active
        let dofs = EAllowedDOFs::TRANSLATION_X.0 | EAllowedDOFs::TRANSLATION_Y.0 | EAllowedDOFs::ROTATION_Y.0;
        let locked = body(EMotionType::Dynamic, EAllowedDOFs(dofs));
        let free = body(EMotionType::Dynamic, EAllowedDOFs::ALL);
        let fixed = body(EMotionType::Static, EAllowedDOFs::ALL);
        let physics_settings = PhysicsSettings::default();
        let setup = ContactSetup { settings: &physics_settings, gravity: Vec3::new(0.0, -9.8, 0.0), delta_time: 0.1 };
        let create = |contact: &mut Contact, bodies: [&Body; 2], num_points, combined_friction| {
            let r = [Quad([1.0, 1.0, -1.0, -1.0]), Quad([-1.0; 4]), Quad([1.0, -1.0, 1.0, -1.0])];
            let lambdas = Quad([1.0, 2.0, 3.0, 4.0]);
            let points =
                ContactSetupPoints { num_points, r: [r; 2], penetration: Quad([0.1; 4]), local: [r; 2], lambdas };
            let settings = ContactSettings { combined_friction, ..ContactSettings::default() };
            let bodies = bodies.map(Body::as_ref);
            setup.create(contact, bodies, [Mat44::identity(); 2], Vec3::axis_y(), &points, [5.0, 6.0, 7.0], &settings);
        };
        for bodies in [[&free, &fixed], [&fixed, &free], [&free, &free]] {
            for (num_points, friction) in [(4, 0.0), (1, 0.0), (1, 0.5), (4, 0.5)] {
                let (mut reused, mut new) = (Contact::default(), Contact::default());
                create(&mut reused, [&locked, &locked], 4, 0.8);
                assert!(reused.flags == 7 && reused.dofs1 == dofs && reused.dofs2 == dofs);
                create(&mut reused, bodies, num_points, friction);
                create(&mut new, bodies, num_points, friction);
                assert_eq!(format!("{reused:?}"), format!("{new:?}"), "{num_points} points, friction {friction}");
            }
        }
    }
}
