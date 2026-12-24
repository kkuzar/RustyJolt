// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The end of an iteration and of an update. C++: `ApplyCollisionConstraintsAndUpdateVelocities` and
//! `UpdateSoftBodyState`.

use crate::soft_body::positions::Positions;
use crate::soft_body::solver::ConstraintContext;
use crate::soft_body::{CollidingBodies, SoftBodyMotionProperties};
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Quat, RMat44, Vec3, square, std_max, std_min};

/// A vertex that can hit a shape.
#[derive(Clone, Copy)]
pub(crate) struct VertexHit {
    pub vertex: u32,
    pub plane: Plane,
    pub shape: i32,
    /// If the vertex was behind the plane.
    pub has_contact: bool,
}

/// What only the thread uses that ends an iteration.
#[derive(Default)]
pub(crate) struct Serial {
    /// In the order of the vertices.
    pub hits: Vec<VertexHit>,
    pub angular_velocities: Vec<Vec3>,
    pub previous_rotations: Vec<Quat>,
    pub bodies: CollidingBodies,
    pub need_contact_callback: bool,
}

/// The part of `ApplyCollisionConstraintsAndUpdateVelocities` that needs the vertices in their order, because they change
/// the velocities of the shapes. The velocities of the vertices that touch no shape are for
/// [`update_velocities`](super::solver::update_velocities). `gravity` is in the space of the soft body.
pub(crate) fn apply_collision_constraints<P: Positions>(
    context: &ConstraintContext,
    gravity: Vec3,
    positions: &mut P,
    serial: &mut Serial,
) {
    let dt = context.sub_step_delta_time;
    let restitution_threshold = -2.0 * gravity.length() * dt;
    let vertex_radius = context.motion.vertex_radius;
    let table = &context.motion.layout.address[..];
    for hit in &mut serial.hits {
        let address = P::address(table, hit.vertex);
        let inv_mass = positions.get_inv_mass(address);
        if inv_mass <= 0.0 || inv_mass.is_nan() {
            continue;
        }
        let mut position = Vec3::from(positions.get(address));
        let projected_distance = -hit.plane.signed_distance(position) + vertex_radius;
        if projected_distance <= 0.0 || projected_distance.is_nan() {
            continue;
        }
        hit.has_contact = true;
        serial.need_contact_callback = true;
        let prev_v = positions.get_velocity(address); // For the restitution
        let mut velocity = (position - positions.get_previous(address)) / dt;

        // The velocity is already calculated, so this does not change it: the next iteration starts at this position
        let shape = &mut serial.bodies.shapes[hit.shape as usize];
        let contact_normal = hit.plane.get_normal();
        position += contact_normal * projected_distance;
        positions.set(address, position.into());

        // Friction as in section 3.6 of "Detailed Rigid Body Simulation with Extended Position Based Dynamics", Müller et
        // al., with a mass term that the paper does not have (https://github.com/matthias-research/pages/issues/29):
        // Inverse mass: w1 = 1 / m1, w2 = 1 / m2 + (r2 x n)^T I^-1 (r2 x n), 0 for a static body
        // r2 is the contact point relative to the center of mass of body 2
        // Lagrange multiplier: lambda = -c / (w1 + w2), where c is the negative distance to the plane
        // Normal force: fn = lambda / dt^2
        // Friction: dv = -vt / |vt| * min(dt * friction * fn * (w1 + w2), |vt|) = -vt * min(-friction * c / (|vt| * dt), 1)
        // Relative velocity: vr = v1 - v2 - omega2 x r2, normal: vn = vr . n, tangential: vt = vr - n * vn
        // Impulse: p = dv / (w1 + w2), with v1 += p / m1, v2 -= p / m2 and omega2 -= I^-1 (r2 x p)
        let friction = shape.friction;
        let friction = |length: f32| std_min(friction * projected_distance / (length * dt), 1.0);
        if shape.motion_type == EMotionType::Dynamic {
            // Equation 30
            let r2 = position - shape.center_of_mass_transform.get_translation();
            let v2 = shape.linear_velocity + shape.angular_velocity.cross(r2);
            let relative_velocity = velocity - v2;
            let v_normal = contact_normal * contact_normal.dot(relative_velocity);
            let v_tangential = relative_velocity - v_normal;
            let v_tangential_length = v_tangential.length();

            let vertex_inv_mass = shape.soft_body_inv_mass_scale * inv_mass;
            let r2_cross_n = r2.cross(contact_normal);
            let w2 = shape.inv_mass + r2_cross_n.dot(shape.inv_inertia * r2_cross_n);
            let w1_plus_w2 = vertex_inv_mass + w2;
            if w1_plus_w2 > 0.0 {
                // Equation 31 for the friction, changed
                let mut dv =
                    if v_tangential_length > 0.0 { v_tangential * friction(v_tangential_length) } else { Vec3::zero() };

                // Equation 35 for the restitution
                dv += v_normal;
                let prev_v_normal = (prev_v - v2).dot(contact_normal);
                if prev_v_normal < restitution_threshold {
                    dv += shape.restitution * prev_v_normal * contact_normal;
                }

                let p = dv / w1_plus_w2;
                velocity -= p * vertex_inv_mass;
                shape.linear_velocity += p * shape.inv_mass;
                shape.angular_velocity += shape.inv_inertia * r2.cross(p);
                shape.update_velocities = true;
            }
        } else if shape.soft_body_inv_mass_scale > 0.0 {
            // The same for a body that cannot move
            let v_normal = contact_normal * contact_normal.dot(velocity);
            let v_tangential = velocity - v_normal;
            let v_tangential_length = v_tangential.length();
            if v_tangential_length > 0.0 {
                velocity -= v_tangential * friction(v_tangential_length);
            }
            velocity -= v_normal;
            let prev_v_normal = prev_v.dot(contact_normal);
            if prev_v_normal < restitution_threshold {
                velocity -= shape.restitution * prev_v_normal * contact_normal;
            }
        }
        positions.set_velocity(address, velocity);
    }

    let two_div_dt = 2.0 / dt;
    for ((velocity, previous), rod) in serial.angular_velocities.iter_mut().zip(&serial.previous_rotations).zip(0..) {
        *velocity = two_div_dt * (positions.get_rod(rod) * previous.conjugated()).get_xyz();
    }
}

/// The end of an update, without the callback: bounds, velocity and sleep timer of the body. The result is how far the
/// body moves, in world space, and if it can sleep.
pub(crate) fn update_soft_body_state(
    motion: &mut SoftBodyMotionProperties,
    body: BodyStep,
    center_of_mass_transform: RMat44,
    displacement_due_to_gravity: Vec3,
    delta_time: f32,
    settings: &PhysicsSettings,
) -> (Vec3, ECanSleep) {
    let max_linear_velocity_sq = square(body.get_max_linear_velocity());
    let mut max_v_sq = 0.0;
    let (mut linear_velocity, mut angular_velocity) = (Vec3::zero(), Vec3::zero());
    motion.local_bounds = AABox::default();
    motion.local_predicted_bounds = AABox::default();
    for v in &mut motion.vertices {
        let v_sq = v.velocity.length_sq();
        max_v_sq = std_max(max_v_sq, v_sq);
        if v_sq > max_linear_velocity_sq {
            v.velocity *= (max_linear_velocity_sq / v_sq).sqrt();
        }
        linear_velocity += v.velocity;
        angular_velocity += v.position.cross(v.velocity);

        motion.local_bounds.encapsulate(v.position);
        // Where the vertex is in the next step, to find collisions before they happen
        motion.local_predicted_bounds.encapsulate(v.position + v.velocity * delta_time + displacement_due_to_gravity);
        v.reset_collision();
    }

    // The velocity of the body is the average
    let num_vertices = motion.vertices.len().max(1) as f32;
    body.set_linear_velocity_clamped(center_of_mass_transform.multiply_3x3(linear_velocity / num_vertices));
    body.set_angular_velocity(center_of_mass_transform.multiply_3x3(angular_velocity / num_vertices));

    let mut delta_position = Vec3::zero();
    if motion.update_position {
        // The body moves to the center of the bounds
        let delta = motion.local_bounds.get_center();
        delta_position = center_of_mass_transform.multiply_3x3(delta);
        for v in &mut motion.vertices {
            v.position -= delta;
        }
        // In the next update this is the previous position
        for s in &mut motion.skin_state {
            s.position -= delta;
        }
        let transform = &mut motion.skin_state_transform;
        transform.set_translation(transform.get_translation() + delta_position);
        motion.local_bounds.translate(-delta);
        motion.local_predicted_bounds.translate(-delta);
    }

    let mut can_sleep = ECanSleep::CannotSleep;
    if body.get_allow_sleeping() {
        // As C++, the square of the velocity is compared with a velocity
        if max_v_sq > settings.point_velocity_sleep_threshold {
            body.reset_sleep_test_timer();
        } else {
            can_sleep = body.accumulate_sleep_time(delta_time, settings.time_before_sleep);
        }
    }

    // Without a call of `skin_vertices` before the next update the skin does not move
    motion.skin_state_previous_position_valid = false;
    body.reset_force();
    (delta_position, can_sleep)
}
