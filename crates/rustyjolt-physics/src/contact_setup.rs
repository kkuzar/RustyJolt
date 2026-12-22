// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Makes a [`Contact`] from a manifold. See `CreateConstraint` and the functions `Calculate...ConstraintProperties` in
//! `ContactConstraintManager.cpp` and `ContactConstraintPart.h`.

use crate::*;
use contact_constraint::*;
use rustyjolt_math::{Float3, Mat44, Vec3, std_max, std_min};

/// The values of the step for a new contact.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct ContactSetup<'a> {
    pub settings: &'a PhysicsSettings,
    pub gravity: Vec3,
    pub delta_time: f32,
}

/// A contact point with its impulse of the last step.
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactSetupPoint {
    /// Relative to the center of mass of body 1, in world space.
    pub r1: Vec3,
    /// Relative to the center of mass of body 2, in world space.
    pub r2: Vec3,
    /// How deep the bodies are in each other at this point.
    pub penetration: f32,
    /// The point in the space of body 1.
    pub local1: Float3,
    /// The point in the space of body 2.
    pub local2: Float3,
    /// The impulse of the last step.
    pub lambda: f32,
}

fn quad(v: Vec3, w: f32) -> Quad {
    Quad([v.get_x(), v.get_y(), v.get_z(), w])
}

/// Mass and inertia with the scale of the settings.
struct Masses {
    inv_mass1: f32,
    inv_mass2: f32,
    inv_inertia1: Mat44,
    inv_inertia2: Mat44,
}

fn effective_mass(inverse: f32) -> f32 {
    if inverse < f32::MIN_POSITIVE { 0.0 } else { 1.0 / inverse }
}

impl Masses {
    /// C++ `ContactConstraintPart::CalculateConstraintProperties`.
    #[inline(always)]
    fn part<const A: u8, const B: u8>(&self, r1: Vec3, r2: Vec3, axis: Vec3, bias: f32) -> ContactPart {
        debug_assert!(axis.is_normalized(1.0e-5));
        let [mut r1_axis, mut r2_axis, mut i1, mut i2] = [Vec3::zero(); 4];
        let mut inverse = 0.0;
        if A != STATIC {
            r1_axis = r1.cross(axis);
            if A == DYNAMIC {
                i1 = self.inv_inertia1.multiply_3x3(r1_axis);
                inverse = self.inv_mass1 + i1.dot(r1_axis);
            }
        }
        if B != STATIC {
            r2_axis = r2.cross(axis);
            if B == DYNAMIC {
                i2 = self.inv_inertia2.multiply_3x3(r2_axis);
                inverse += self.inv_mass2 + i2.dot(r2_axis);
            }
        }
        ContactPart {
            r1: quad(r1_axis, effective_mass(inverse)),
            r2: quad(r2_axis, bias),
            i1: quad(i1, 0.0),
            i2: quad(i2, 0.0),
        }
    }

    /// C++ `AngularFrictionConstraintPart::CalculateConstraintProperties`.
    #[inline(always)]
    fn angular_part<const A: u8, const B: u8>(&self, axis: Vec3, bias: f32) -> AngularPart {
        debug_assert!(axis.is_normalized(1.0e-4));
        let [mut i1, mut i2] = [Vec3::zero(); 2];
        if A == DYNAMIC {
            i1 = self.inv_inertia1.multiply_3x3(axis);
        }
        if B == DYNAMIC {
            i2 = self.inv_inertia2.multiply_3x3(axis);
        }
        let sum = if A != DYNAMIC {
            i2
        } else if B != DYNAMIC {
            i1
        } else {
            i1 + i2
        };
        let effective_mass = effective_mass(axis.dot(sum));
        AngularPart { i1: quad(i1, 0.0), i2: quad(i2, 0.0), effective_mass, bias, ..Default::default() }
    }
}

impl ContactSetup<'_> {
    /// Calculates the parts of a contact, for the solver and for the position phase. One of the bodies is dynamic.
    /// `rotations` are the matrices of the rotations of the bodies. `contact` is new; its sort key and handle do not
    /// change.
    pub fn create(
        &self,
        contact: &mut Contact,
        bodies: [BodyRef; 2],
        rotations: [Mat44; 2],
        normal: Vec3,
        points: &[ContactSetupPoint],
        friction_lambdas: [f32; 3],
        settings: &ContactSettings,
    ) {
        let kind = bodies[0].get_motion_type() as u8 * 3 + bodies[1].get_motion_type() as u8;
        contact.kind = kind;
        dispatch!(kind, create(self, contact, bodies, rotations, normal, points, friction_lambdas, settings));
    }

    /// The velocity along the normal that the contact must have. C++ `CalculateNonPenetrationConstraintProperties`.
    #[inline(always)]
    fn normal_velocity_bias<const A: u8, const B: u8>(
        &self,
        [body1, body2]: [BodyRef; 2],
        velocities: [[Vec3; 2]; 2],
        point: &ContactSetupPoint,
        normal: Vec3,
        restitution: f32,
    ) -> f32 {
        // Without penetration the bodies can come closer until they touch.
        // See: GDC 2013: "Physics for Game Programmers; Continuous Collision" - Erin Catto
        let speculative_bias = std_max(0.0, -point.penetration / self.delta_time);
        if restitution > 0.0 {
            let velocity = |[linear, angular]: [Vec3; 2], r| linear + angular.cross(r);
            let relative_velocity = if B == STATIC {
                -velocity(velocities[0], point.r1)
            } else if A == STATIC {
                velocity(velocities[1], point.r2)
            } else {
                velocity(velocities[1], point.r2) - velocity(velocities[0], point.r1)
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
    points: &[ContactSetupPoint],
    friction_lambdas: [f32; 3],
    settings: &ContactSettings,
) {
    let [body1, body2] = bodies;
    let (mut inv_mass1, mut inv_mass2) = (0.0, 0.0);
    let (mut inv_inertia1, mut inv_inertia2) = (Mat44::zero(), Mat44::zero());
    if A == DYNAMIC {
        inv_mass1 = settings.inv_mass_scale1 * body1.get_inverse_mass();
        inv_inertia1 = settings.inv_inertia_scale1 * body1.get_inverse_inertia_for_rotation(rotations[0]);
        c.dofs1 = body1.get_allowed_dofs().0;
    }
    if B == DYNAMIC {
        inv_mass2 = settings.inv_mass_scale2 * body2.get_inverse_mass();
        inv_inertia2 = settings.inv_inertia_scale2 * body2.get_inverse_inertia_for_rotation(rotations[1]);
        c.dofs2 = body2.get_allowed_dofs().0;
    }
    let masses = Masses { inv_mass1, inv_mass2, inv_inertia1, inv_inertia2 };
    let velocities = bodies.map(|body| [body.get_linear_velocity(), body.get_angular_velocity()]);

    c.body1 = body1.get_id();
    c.body2 = body2.get_id();
    c.num_points = points.len() as u8;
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

    for (i, point) in points.iter().enumerate() {
        for (local, p) in c.local_points.iter_mut().zip([point.local1, point.local2]) {
            (local[0].0[i], local[1].0[i], local[2].0[i]) = (p.x, p.y, p.z);
        }
        let bias = setup.normal_velocity_bias::<A, B>(bodies, velocities, point, normal, settings.combined_restitution);
        c.points[i] = masses.part::<A, B>(point.r1, point.r2, normal, bias);
        // An impulse without mass is 0, here and below
        c.lambdas[POINTS + i] = if c.points[i].r1.0[3] != 0.0 { point.lambda } else { 0.0 };
    }

    // Without friction all of it is 0
    if settings.combined_friction > 0.0 {
        // The average of the points of each body. A point in the middle of both bodies would be wrong for a contact that
        // does not touch yet.
        let (mut friction1, mut friction2) = (points[0].r1, points[0].r2);
        for point in &points[1..] {
            friction1 += point.r1;
            friction2 += point.r2;
        }
        friction1 /= points.len() as f32;
        friction2 /= points.len() as f32;

        for (distance, point) in c.distances.0.iter_mut().zip(points) {
            let delta = point.r1 - friction1;
            *distance = (delta - delta.dot(normal) * normal).length();
        }

        let angular_velocity = settings.relative_angular_surface_velocity;
        let surface_velocity = settings.relative_linear_surface_velocity + angular_velocity.cross(friction1);
        let part = |tangent: Vec3| masses.part::<A, B>(friction1, friction2, tangent, tangent.dot(surface_velocity));
        c.friction1 = part(tangent1);
        c.friction2 = part(tangent2);
        // One point has no friction around the normal
        if points.len() > 1 {
            c.angular_friction = masses.angular_part::<A, B>(normal, angular_velocity.dot(normal));
        }
        let effective_masses = [c.friction1.r1.0[3], c.friction2.r1.0[3], c.angular_friction.effective_mass];
        for (i, place) in [FRICTION1, FRICTION2, ANGULAR_FRICTION].into_iter().enumerate() {
            if effective_masses[i] != 0.0 {
                c.flags |= 1 << i;
                c.lambdas[place] = friction_lambdas[i];
            }
        }
    }
}
