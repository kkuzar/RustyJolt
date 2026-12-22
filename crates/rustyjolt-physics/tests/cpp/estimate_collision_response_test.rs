// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `f32` to `Real`

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

/// Predicts the collision response.
struct MyListener {
    inv_mass_scale1: f32,
    linear_surface_velocity: Vec3,
    angular_surface_velocity: Vec3,
    result: Mutex<Option<CollisionEstimationResult>>,
}

impl ContactListener for MyListener {
    fn on_contact_added(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        settings.relative_linear_surface_velocity = self.linear_surface_velocity;
        settings.relative_angular_surface_velocity = self.angular_surface_velocity;
        settings.inv_mass_scale1 = self.inv_mass_scale1;
        settings.inv_inertia_scale1 = self.inv_mass_scale1;
        *self.result.lock().unwrap() = Some(estimate_collision_response(body1, body2, manifold, settings, 1.0, 10));
    }
}

/// All combinations of two lists.
fn product<A: Copy, B: Copy>(a: &[A], b: &[B]) -> Vec<(A, B)> {
    a.iter().flat_map(|&a| b.iter().map(move |&b| (a, b))).collect()
}

// CPP: EstimateCollisionResponseTest::TestEstimateCollisionResponse
#[test]
fn estimate_collision_response_equals_the_step() {
    use EMotionType::{Dynamic, Kinematic, Static};
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    c.zero_gravity();
    let bodies = c.system.get_body_interface();

    let box1_half_extents = Vec3::new(0.1, 1.0, 2.0);
    let box2_half_extents = Vec3::new(0.2, 3.0, 4.0);

    // Test different motion types, restitution, positions and angular velocities
    let materials = product(&[0.0, 0.3, 1.0], &[0.0, 0.3, 1.0]);
    let places = product(&[0.0, 0.5, box2_half_extents.get_y()], &[0.0, 0.5, box2_half_extents.get_z()]);
    let motions = product(&[0.0, -1.0, 1.0], &[1.0, 2.0]);
    let surface_velocities =
        product(&[Vec3::zero(), Vec3::new(2.0, 2.5, 3.0)], &[Vec3::zero(), Vec3::new(2.5, 3.0, 3.5)]);
    let bodies_and_places = product(&product(&[Static, Kinematic, Dynamic], &materials), &places);
    for ((motion_type, (restitution, friction)), (y, z)) in bodies_and_places {
        for ((w, inv_m1), (linear_surface_velocity, angular_surface_velocity)) in product(&motions, &surface_velocities)
        {
            let listener = Arc::new(MyListener {
                inv_mass_scale1: inv_m1,
                linear_surface_velocity,
                angular_surface_velocity,
                result: Mutex::new(None),
            });
            c.system.set_contact_listener(Some(listener.clone()));

            let base_offset = RVec3::new(1.0, 2.0, 3.0);
            const EPSILON: Real = 0.0001;

            let create = |position, motion_type, layer, half_extents| {
                let (rotation, quality) = (Quat::identity(), EMotionQuality::Discrete);
                let activation = EActivation::Activate;
                let id = c.create_box(position, rotation, motion_type, quality, layer, half_extents, activation);
                bodies.set_friction(id, friction);
                bodies.set_restitution(id, restitution);
                id
            };
            let box1 = create(base_offset, Dynamic, layers::MOVING, box1_half_extents);
            bodies.set_linear_velocity(box1, Vec3::new(1.0, 1.0, 0.0));
            bodies.set_angular_velocity(box1, Vec3::new(0.0, w, 0.0));

            let distance = Real::from(box1_half_extents.get_x() + box2_half_extents.get_x()) - EPSILON;
            let layer = if motion_type == Static { layers::NON_MOVING } else { layers::MOVING };
            let position2 = base_offset + RVec3::new(distance, y.into(), z.into());
            let box2 = create(position2, motion_type, layer, box2_half_extents);
            if motion_type != Static {
                bodies.set_linear_velocity(box2, Vec3::new(-1.0, 0.0, 0.0));
            }

            // Step the simulation
            assert_eq!(c.simulate_single_step(), EPhysicsUpdateError::NONE);

            // Check that the predicted velocities are correct
            let result = listener.result.lock().unwrap().take().expect("the bodies collide");
            assert_approx!(result.linear_velocity1, bodies.get_linear_velocity(box1), 2.0e-6);
            assert_approx!(result.angular_velocity1, bodies.get_angular_velocity(box1));
            assert_approx!(result.linear_velocity2, bodies.get_linear_velocity(box2));
            assert_approx!(result.angular_velocity2, bodies.get_angular_velocity(box2));

            // Remove the bodies in reverse order
            for id in [box2, box1] {
                bodies.remove_body(id);
            }
            for id in [box2, box1] {
                bodies.destroy_body(id);
            }
        }
    }
}
