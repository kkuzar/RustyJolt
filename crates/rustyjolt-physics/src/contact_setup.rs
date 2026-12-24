// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Makes a [`Contact`] from a manifold. See `CreateConstraint` and the functions `Calculate...ConstraintProperties` in
//! `ContactConstraintManager.cpp` and `ContactConstraintPart.h`.

use crate::*;
use contact_constraint::*;
use contact_solver::{Points, cross, dot, effective_masses, inverse_inertia, multiply, normals};
use rustyjolt_math::{Vec3, std_min};

/// The values of the step for a new contact.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct ContactSetup<'a> {
    pub settings: &'a PhysicsSettings,
    pub gravity: Vec3,
    pub delta_time: f32,
}

/// The contact points with their impulses of the last step. Each lane is a point, so that all are calculated together.
/// What is behind the last point is not used.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ContactSetupPoints {
    pub num_points: usize,
    /// Relative to the center of mass of body 1 and of body 2, in world space.
    pub r: [Points; 2],
    /// How deep the bodies are in each other at each point.
    pub penetration: Lanes,
    /// In the space of body 1 and of body 2.
    pub local: [Points; 2],
    /// The impulses of the last step.
    pub lambdas: Lanes,
}

#[inline(always)]
pub(crate) fn quad(v: Vec3, w: f32) -> Quad {
    Quad([v.get_x(), v.get_y(), v.get_z(), w])
}

/// Mass and inertia with the scale of the settings.
struct Masses {
    inv_mass1: f32,
    inv_mass2: f32,
    inv_inertia1: Columns,
    inv_inertia2: Columns,
}

#[inline(always)]
pub(crate) fn effective_mass(inverse: f32) -> f32 {
    if inverse < f32::MIN_POSITIVE { 0.0 } else { 1.0 / inverse }
}

impl Masses {
    /// The parts for 4 axes, one in each lane: for `r1 x axis` and `r2 x axis` the products with the inverse inertia, and the
    /// effective mass. C++ `ContactConstraintPart::CalculateConstraintProperties`.
    #[inline(always)]
    fn parts<const A: u8, const B: u8>(&self, r1_axis: &Points, r2_axis: &Points) -> ([Points; 2], Lanes) {
        let mut i = [Points::default(); 2];
        let mut inverse = Lanes::zero();
        if A == DYNAMIC {
            i[0] = multiply(&self.inv_inertia1, r1_axis);
            inverse = Lanes::splat(self.inv_mass1) + dot(&i[0], r1_axis);
        }
        if B == DYNAMIC {
            i[1] = multiply(&self.inv_inertia2, r2_axis);
            inverse += Lanes::splat(self.inv_mass2) + dot(&i[1], r2_axis);
        }
        (i, effective_masses(inverse))
    }
}

/// Four vectors with W, from their X, Y, Z and W.
#[inline(always)]
fn rows(&[x, y, z]: &Points, w: Lanes) -> [Lanes; 4] {
    Lanes::transpose([x, y, z, w])
}

/// The parts of a contact from the values in lanes.
#[inline(always)]
fn contact_parts(r: [&Points; 2], i: &[Points; 2], effective_mass: Lanes, bias: Lanes) -> [ContactPart; 4] {
    let (r1, r2) = (rows(r[0], effective_mass), rows(r[1], bias));
    let (i1, i2) = (rows(&i[0], Lanes::zero()), rows(&i[1], Lanes::zero()));
    let part = |k: usize| ContactPart { r1: r1[k].into(), r2: r2[k].into(), i1: i1[k].into(), i2: i2[k].into() };
    [part(0), part(1), part(2), part(3)]
}

impl ContactSetup<'_> {
    /// Calculates the parts of a contact, for the solver and for the position phase. One of the bodies is dynamic.
    /// `A` and `B` are their motion types. `rotations` are the matrices of the rotations of the bodies. `contact` can have
    /// old values, and this sets all but its sort key and its handle.
    #[inline(always)]
    pub(crate) fn create<const A: u8, const B: u8>(
        &self,
        contact: &mut Contact,
        bodies: [BodyRef; 2],
        rotations: &[Columns; 2],
        normal: Vec3,
        points: &ContactSetupPoints,
        friction_lambdas: [f32; 3],
        settings: &ContactSettings,
    ) {
        contact.kind = A * 3 + B;
        create::<A, B>(self, contact, bodies, rotations, normal, points, friction_lambdas, settings);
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

#[inline(always)]
fn create<const A: u8, const B: u8>(
    setup: &ContactSetup,
    c: &mut Contact,
    bodies: [BodyRef; 2],
    rotations: &[Columns; 2],
    normal: Vec3,
    points: &ContactSetupPoints,
    friction_lambdas: [f32; 3],
    settings: &ContactSettings,
) {
    let [body1, body2] = bodies;
    let (mut inv_mass1, mut inv_mass2) = (0.0, 0.0);
    (c.dofs1, c.dofs2) = (0, 0);
    c.lambdas = Lambdas::default();
    let (mut inv_inertia1, mut inv_inertia2) = (Columns::default(), Columns::default());
    if A == DYNAMIC {
        inv_mass1 = settings.inv_mass_scale1 * body1.get_inverse_mass();
        c.dofs1 = body1.get_allowed_dofs().0;
        inv_inertia1 = inverse_inertia(body1, &rotations[0], settings.inv_inertia_scale1, c.dofs1);
    }
    if B == DYNAMIC {
        inv_mass2 = settings.inv_mass_scale2 * body2.get_inverse_mass();
        c.dofs2 = body2.get_allowed_dofs().0;
        inv_inertia2 = inverse_inertia(body2, &rotations[1], settings.inv_inertia_scale2, c.dofs2);
    }
    let masses = Masses { inv_mass1, inv_mass2, inv_inertia1, inv_inertia2 };

    c.body1 = body1.get_id();
    c.body2 = body2.get_id();
    c.num_points = points.num_points as u8;
    c.normal = Lanes::from(normal).into();
    c.inv_mass1 = inv_mass1;
    c.inv_mass2 = inv_mass2;
    c.inv_inertia_scale1 = settings.inv_inertia_scale1;
    c.inv_inertia_scale2 = settings.inv_inertia_scale2;
    c.friction = settings.combined_friction;
    c.flags = if settings.report_contact_solved { Contact::REPORT_SOLVED } else { 0 };
    let tangent1 = normal.get_normalized_perpendicular();
    let (normal4, tangent1) = (Lanes::from(normal), Lanes::from(tangent1));
    let tangent2 = normal4.cross(tangent1);
    c.tangent1 = tangent1.into();
    c.tangent2 = tangent2.into();

    debug_assert!(normal.is_normalized(1.0e-5));

    let ([r1, r2], num_points) = (&points.r, points.num_points);
    // The points relative to each body
    let (rows1, rows2) = (rows(r1, Lanes::zero()), rows(r2, Lanes::zero()));
    // Without penetration the bodies can come closer until they touch: `std_max(0.0, -penetration / delta_time)`.
    // See: GDC 2013: "Physics for Game Programmers; Continuous Collision" - Erin Catto
    let speed = -points.penetration / Lanes::splat(setup.delta_time);
    let mut bias = Lanes::select_less(Lanes::zero(), speed, speed, Lanes::zero());
    if settings.combined_restitution > 0.0 {
        let mut biases = bias.to_array();
        for i in 0..num_points {
            let r = [rows1[i].into(), rows2[i].into()];
            let restitution = settings.combined_restitution;
            biases[i] = setup.restitution_bias::<A, B>(bodies, r, normal, restitution, biases[i]);
        }
        bias = Quad(biases).into();
    }
    let axis = normals(normal);
    let r1_axis = if A != STATIC { cross(r1, &axis) } else { Points::default() };
    let r2_axis = if B != STATIC { cross(r2, &axis) } else { Points::default() };
    let (i, masses1) = masses.parts::<A, B>(&r1_axis, &r2_axis);
    c.points = contact_parts([&r1_axis, &r2_axis], &i, masses1, bias);
    let [local1, local2] = points.local;
    c.local_points = [
        [local1[0].into(), local1[1].into(), local1[2].into()],
        [local2[0].into(), local2[1].into(), local2[2].into()],
    ];
    // An impulse without mass is 0, here and below. No mass is negative, and this is the smallest positive number
    let smallest = Lanes::splat(f32::from_bits(1));
    let lambdas = Lanes::select_less(masses1, smallest, Lanes::zero(), points.lambdas);
    c.lambdas[POINTS..POINTS + MAX_CONTACT_POINTS].copy_from_slice(&lambdas.to_array());

    // Without friction all of it is 0
    c.angular_friction = AngularPart::default();
    if settings.combined_friction > 0.0 {
        debug_assert!(Vec3::from(tangent1).is_normalized(1.0e-5) && Vec3::from(tangent2).is_normalized(1.0e-5));
        // The average of the points of each body. A point in the middle of both bodies would be wrong for a contact that
        // does not touch yet.
        let average =
            |r: &[Lanes; 4]| r[1..num_points].iter().fold(r[0], |sum, &r| sum + r) / Lanes::splat(num_points as f32);
        let (friction1, friction2) = (average(&rows1), average(&rows2));

        let middle = normals(friction1.into());
        let delta = [r1[0] - middle[0], r1[1] - middle[1], r1[2] - middle[2]];
        let along = dot(&delta, &axis);
        let across = [delta[0] - along * axis[0], delta[1] - along * axis[1], delta[2] - along * axis[2]];
        c.distances = dot(&across, &across).sqrt().into();

        // The lanes: along both tangents, and around the normal
        let angular_velocity = settings.relative_angular_surface_velocity;
        let surface_velocity = settings.relative_linear_surface_velocity + angular_velocity.cross(friction1.into());
        let (angular_velocity, surface_velocity) = (Lanes::from(angular_velocity), Lanes::from(surface_velocity));
        let column = |a: Lanes, b: Lanes, c: Lanes| {
            let [x, y, z, _] = Lanes::transpose([a, b, c, Lanes::zero()]);
            [x, y, z]
        };
        let axes = column(tangent1, tangent2, normal4);
        let bias = dot(&axes, &column(surface_velocity, surface_velocity, angular_velocity));
        let (mut r1_axis, mut r2_axis) = (Points::default(), Points::default());
        if A != STATIC {
            r1_axis = column(friction1.cross(tangent1), friction1.cross(tangent2), normal4);
        }
        if B != STATIC {
            r2_axis = column(friction2.cross(tangent1), friction2.cross(tangent2), normal4);
        }
        let (i, effective_masses) = masses.parts::<A, B>(&r1_axis, &r2_axis);
        let parts = contact_parts([&r1_axis, &r2_axis], &i, effective_masses, bias);
        (c.friction1, c.friction2) = (parts[0], parts[1]);
        let mut effective_masses = effective_masses.to_array();
        effective_masses[2] = 0.0;
        // One point has no friction around the normal
        if num_points > 1 {
            // C++ `AngularFrictionConstraintPart::CalculateConstraintProperties`
            debug_assert!(normal.is_normalized(1.0e-4));
            let (i1, i2) = (Lanes::from(parts[2].i1), Lanes::from(parts[2].i2));
            let sum = if A != DYNAMIC {
                i2
            } else if B != DYNAMIC {
                i1
            } else {
                i1 + i2
            };
            effective_masses[2] = effective_mass(normal4.dot(sum));
            c.angular_friction = AngularPart {
                i1: parts[2].i1,
                i2: parts[2].i2,
                effective_mass: effective_masses[2],
                bias: bias.to_array()[2],
            };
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
    use rustyjolt_math::{Mat44, Quat, RVec3};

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

    fn create(contact: &mut Contact, bodies: [&Body; 2], num_points: usize, combined_friction: f32, penetration: f32) {
        let physics_settings = PhysicsSettings::default();
        let setup = ContactSetup { settings: &physics_settings, gravity: Vec3::new(0.0, -9.8, 0.0), delta_time: 0.1 };
        let r = [Lanes::new(1.0, 1.0, -1.0, -1.0), Lanes::splat(-1.0), Lanes::new(1.0, -1.0, 1.0, -1.0)];
        let (penetration, lambdas) = (Lanes::splat(penetration), Lanes::new(1.0, 2.0, 3.0, 4.0));
        let points = ContactSetupPoints { num_points, r: [r; 2], penetration, local: [r; 2], lambdas };
        let settings = ContactSettings { combined_friction, ..ContactSettings::default() };
        let (rotations, bodies) = ([Mat44::identity().into(); 2], bodies.map(Body::as_ref));
        let (normal, lambdas) = (Vec3::axis_y(), [5.0, 6.0, 7.0]);
        match bodies.map(BodyRef::is_dynamic) {
            [true, true] => {
                setup.create::<DYNAMIC, DYNAMIC>(contact, bodies, &rotations, normal, &points, lambdas, &settings)
            }
            [true, false] => {
                setup.create::<DYNAMIC, STATIC>(contact, bodies, &rotations, normal, &points, lambdas, &settings)
            }
            _ => setup.create::<STATIC, DYNAMIC>(contact, bodies, &rotations, normal, &points, lambdas, &settings),
        }
    }

    /// `max(0, -penetration / delta_time)` of C++ is 0 for NaN.
    #[test]
    fn bias_without_a_penetration_is_zero() {
        let [body1, body2] = [(); 2].map(|()| body(EMotionType::Dynamic, EAllowedDOFs::ALL));
        for (penetration, bias) in [(f32::NAN, 0.0_f32), (0.0, 0.0), (0.1, 0.0), (-0.1, 1.0)] {
            let mut contact = Contact::default();
            create(&mut contact, [&body1, &body2], 4, 0.0, penetration);
            assert_eq!(contact.points.map(|p| p.r2.0[3].to_bits()), [bias.to_bits(); 4], "{penetration}");
        }
    }

    /// The memory of a contact is used again, and nothing of the old contact may stay.
    #[test]
    fn reused_contact_is_like_a_new_one() {
        // It can still turn around the normal, so that all parts of the friction are active
        let dofs = EAllowedDOFs::TRANSLATION_X.0 | EAllowedDOFs::TRANSLATION_Y.0 | EAllowedDOFs::ROTATION_Y.0;
        let locked = body(EMotionType::Dynamic, EAllowedDOFs(dofs));
        let free = body(EMotionType::Dynamic, EAllowedDOFs::ALL);
        let fixed = body(EMotionType::Static, EAllowedDOFs::ALL);
        for bodies in [[&free, &fixed], [&fixed, &free], [&free, &free]] {
            for (num_points, friction) in [(4, 0.0), (1, 0.0), (1, 0.5), (4, 0.5)] {
                let (mut reused, mut new) = (Contact::default(), Contact::default());
                create(&mut reused, [&locked, &locked], 4, 0.8, 0.1);
                assert!(reused.flags == 7 && reused.dofs1 == dofs && reused.dofs2 == dofs);
                create(&mut reused, bodies, num_points, friction, 0.1);
                create(&mut new, bodies, num_points, friction, 0.1);
                assert_eq!(format!("{reused:?}"), format!("{new:?}"), "{num_points} points, friction {friction}");
            }
        }
    }
}
