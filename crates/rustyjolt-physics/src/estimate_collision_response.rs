// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::contact_constraint::{AngularPart, Contact, ContactPart, DYNAMIC};
use crate::contact_setup::{effective_mass, quad};
use crate::contact_solver::{Velocities, columns, inverse_inertia, v4};
use crate::*;
use rustyjolt_core::StaticArray;
use rustyjolt_math::{Mat44, Vec3, Vec4, clamp, mul_rsqrt_approximate, square};

/// The result of [`estimate_collision_response`].
#[derive(Clone, Debug, Default)]
pub struct CollisionEstimationResult {
    /// The linear velocity of body 1 after the collision.
    pub linear_velocity1: Vec3,
    /// The angular velocity of body 1 after the collision.
    pub angular_velocity1: Vec3,
    /// The linear velocity of body 2 after the collision.
    pub linear_velocity2: Vec3,
    /// The angular velocity of body 2 after the collision.
    pub angular_velocity2: Vec3,
    /// Where friction works, relative to [`ContactManifold::base_offset`].
    pub friction_point: Vec3,
    /// The friction impulse (unit: kg m/s).
    pub friction_impulse: Vec3,
    /// The angular friction impulse around the normal (unit: kg m^2/s).
    pub angular_friction_impulse: f32,
    /// The impulse of each contact point along the normal (unit: kg m/s).
    pub contact_impulse: StaticArray<f32, 64>,
}

/// A contact point of the estimation.
#[derive(Default)]
struct Point {
    part: ContactPart,
    lambda: f32,
    distance_to_friction_center: f32,
}

/// The mass and the inertia of both bodies with the scale of the settings, 0 for a body that is not dynamic.
struct Masses {
    inv_mass: [f32; 2],
    inv_inertia: [[Vec4; 3]; 2],
}

impl Masses {
    /// `Mat44::multiply_3x3` with the inverse inertia of a body.
    fn multiply(&self, body: usize, v: Vec3) -> Vec3 {
        let m = &self.inv_inertia[body];
        Vec3::from(v.get_x() * m[0] + v.get_y() * m[1] + v.get_z() * m[2])
    }

    /// C++ `ContactConstraintPart::CalculateConstraintProperties`. The step calculates 4 axes at once instead.
    fn part(&self, r: [Vec3; 2], axis: Vec3, bias: f32) -> ContactPart {
        debug_assert!(axis.is_normalized(1.0e-5));
        let [r1, r2] = r.map(|r| r.cross(axis));
        let (i1, i2) = (self.multiply(0, r1), self.multiply(1, r2));
        let inverse = (self.inv_mass[0] + i1.dot(r1)) + (self.inv_mass[1] + i2.dot(r2));
        ContactPart { r1: quad(r1, effective_mass(inverse)), r2: quad(r2, bias), i1: quad(i1, 0.0), i2: quad(i2, 0.0) }
    }

    /// C++ `AngularFrictionConstraintPart::CalculateConstraintProperties`.
    fn angular_part(&self, axis: Vec3, bias: f32) -> AngularPart {
        debug_assert!(axis.is_normalized(1.0e-4));
        let (i1, i2) = (self.multiply(0, axis), self.multiply(1, axis));
        AngularPart { i1: quad(i1, 0.0), i2: quad(i2, 0.0), effective_mass: effective_mass(axis.dot(i1 + i2)), bias }
    }
}

/// Estimates the impulses and the velocities after a collision. Use it in [`ContactListener::on_contact_added`], for
/// example for the volume of a sound.
///
/// It does not know other collisions of the two bodies at the same time, and then it is not accurate. It also ignores
/// [`EAllowedDOFs`] for the linear velocities, as C++.
///
/// The defaults of C++: 1.0 for `min_velocity_for_restitution`, see [`PhysicsSettings::min_velocity_for_restitution`], and
/// 10 for `num_iterations`. A lower number is often sufficient, but 1 gives no friction. A manifold without points gives
/// NaN.
pub fn estimate_collision_response(
    body1: BodyRef,
    body2: BodyRef,
    manifold: &ContactManifold,
    settings: &ContactSettings,
    min_velocity_for_restitution: f32,
    num_iterations: u32,
) -> CollisionEstimationResult {
    let (points1, points2) = (&manifold.relative_contact_points_on1, &manifold.relative_contact_points_on2);
    debug_assert_eq!(points1.len(), points2.len());
    let num_points = points1.len();
    let normal = manifold.world_space_normal;
    let mut result = CollisionEstimationResult {
        linear_velocity1: body1.get_linear_velocity(),
        angular_velocity1: body1.get_angular_velocity(),
        linear_velocity2: body2.get_linear_velocity(),
        angular_velocity2: body2.get_angular_velocity(),
        ..Default::default()
    };
    result.contact_impulse.resize(num_points);
    if settings.is_sensor {
        return result;
    }

    // As in C++ both bodies count as dynamic, but here without mass when they are not
    let mass = |body: BodyRef, mass_scale: f32, inertia_scale: f32| {
        if !body.is_dynamic() {
            return (0.0, [Vec4::zero(); 3]);
        }
        let rotation = columns(Mat44::rotation(body.get_rotation()));
        let inertia = inverse_inertia(body, &rotation, inertia_scale, body.get_allowed_dofs().0);
        (mass_scale * body.get_inverse_mass(), inertia)
    };
    let (inv_mass1, inv_inertia1) = mass(body1, settings.inv_mass_scale1, settings.inv_inertia_scale1);
    let (inv_mass2, inv_inertia2) = mass(body2, settings.inv_mass_scale2, settings.inv_inertia_scale2);
    let masses = Masses { inv_mass: [inv_mass1, inv_mass2], inv_inertia: [inv_inertia1, inv_inertia2] };
    let contact = Contact { inv_mass1, inv_mass2, ..Default::default() }; // The solver needs only these

    // The normal impulses
    let com1 = Vec3::from(body1.get_center_of_mass_position() - manifold.base_offset);
    let com2 = Vec3::from(body2.get_center_of_mass_position() - manifold.base_offset);
    // Each body has its own friction point, because the distance of a speculative contact must not change the levers
    let (mut friction_point1, mut friction_point2) = (Vec3::zero(), Vec3::zero());
    let mut points = StaticArray::<Point, 64>::default();
    for (&p1, &p2) in points1.iter().zip(points2.iter()) {
        friction_point1 += p1;
        friction_point2 += p2;
        let (r1, r2) = (p1 - com1, p2 - com2);
        let mut bias = 0.0;
        if settings.combined_restitution > 0.0 {
            let relative_velocity = result.linear_velocity2 + result.angular_velocity2.cross(r2)
                - result.linear_velocity1
                - result.angular_velocity1.cross(r1);
            let normal_velocity = relative_velocity.dot(normal);
            if normal_velocity < -min_velocity_for_restitution {
                bias = settings.combined_restitution * normal_velocity;
            }
        }
        let part = masses.part([r1, r2], normal, bias);
        points.push(Point { part, lambda: 0.0, distance_to_friction_center: 0.0 });
    }
    friction_point1 /= num_points as f32;
    friction_point2 /= num_points as f32;
    for (point, &p1) in points.iter_mut().zip(points1.iter()) {
        let delta = p1 - friction_point1;
        point.distance_to_friction_center = (delta - delta.dot(normal) * normal).length();
    }
    result.friction_point = 0.5 * (friction_point1 + friction_point2);

    let has_friction = settings.combined_friction > 0.0;
    let tangent1 = normal.get_normalized_perpendicular();
    let tangent2 = normal.cross(tangent1);
    let (mut friction1, mut friction2) = (ContactPart::default(), ContactPart::default());
    let mut angular_friction = AngularPart::default();
    if has_friction {
        let (r1, r2) = (friction_point1 - com1, friction_point2 - com2);
        let angular_velocity = settings.relative_angular_surface_velocity;
        let surface_velocity = settings.relative_linear_surface_velocity + angular_velocity.cross(r1);
        let part = |tangent: Vec3| masses.part([r1, r2], tangent, tangent.dot(surface_velocity));
        (friction1, friction2) = (part(tangent1), part(tangent2));
        if num_points > 1 {
            angular_friction = masses.angular_part(normal, angular_velocity.dot(normal));
        }
    }

    let xyz0 = |v: Vec3| v4(&quad(v, 0.0));
    let mut v = Velocities {
        linear1: xyz0(result.linear_velocity1),
        angular1: xyz0(result.angular_velocity1),
        linear2: xyz0(result.linear_velocity2),
        angular2: xyz0(result.angular_velocity2),
    };
    let (normal_axis, axis1, axis2) = (xyz0(normal), xyz0(tangent1), xyz0(tangent2));
    let (mut friction_lambda1, mut friction_lambda2, mut angular_lambda) = (0.0, 0.0, 0.0);
    // One point without friction is exact after one iteration
    let num_iterations = if settings.combined_friction <= 0.0 && num_points == 1 { 1 } else { num_iterations };
    for _ in 0..num_iterations {
        // Friction first, with the normal impulses of the iteration before
        if has_friction {
            let (mut max_linear, mut max_angular) = (0.0, 0.0);
            for point in points.iter() {
                max_linear += point.lambda;
                max_angular += point.distance_to_friction_center * point.lambda;
            }
            max_linear *= settings.combined_friction;
            max_angular *= settings.combined_friction;

            let mut lambda1 = friction1.get_total_lambda::<DYNAMIC, DYNAMIC>(&v, axis1, friction_lambda1);
            let mut lambda2 = friction2.get_total_lambda::<DYNAMIC, DYNAMIC>(&v, axis2, friction_lambda2);
            let total_sq = square(lambda1) + square(lambda2);
            if total_sq > square(max_linear) + f32::MIN_POSITIVE {
                let scale = mul_rsqrt_approximate(max_linear, total_sq);
                lambda1 *= scale;
                lambda2 *= scale;
            }
            friction1.apply_total_lambda::<DYNAMIC, DYNAMIC>(&mut v, &contact, axis1, &mut friction_lambda1, lambda1);
            friction2.apply_total_lambda::<DYNAMIC, DYNAMIC>(&mut v, &contact, axis2, &mut friction_lambda2, lambda2);
            if num_points > 1 {
                angular_friction.solve_velocity::<DYNAMIC, DYNAMIC>(
                    &mut v,
                    normal_axis,
                    &mut angular_lambda,
                    max_angular,
                );
            }
        }
        for Point { part, lambda, .. } in points.iter_mut() {
            let total = clamp(part.get_total_lambda::<DYNAMIC, DYNAMIC>(&v, normal_axis, *lambda), 0.0, f32::MAX);
            part.apply_total_lambda::<DYNAMIC, DYNAMIC>(&mut v, &contact, normal_axis, lambda, total);
        }
    }

    result.linear_velocity1 = v.linear1.into();
    result.angular_velocity1 = v.angular1.into();
    result.linear_velocity2 = v.linear2.into();
    result.angular_velocity2 = v.angular2.into();
    result.contact_impulse.iter_mut().zip(points.iter()).for_each(|(impulse, point)| *impulse = point.lambda);
    result.friction_impulse = friction_lambda1 * tangent1 + friction_lambda2 * tangent2;
    result.angular_friction_impulse = angular_lambda;
    result
}
