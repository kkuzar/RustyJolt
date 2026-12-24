// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[path = "../common/threads.rs"]
mod threads;

use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::sync::Arc;

/// Steps two simulations for `total_time` and tests after each step that they are the same.
fn compare_simulations(c1: &PhysicsTestContext, c2: &PhysicsTestContext, total_time: f32) {
    assert_eq!(c1.delta_time, c2.delta_time);
    let mut t = 0.0;
    while t <= total_time {
        c1.simulate_single_step();
        c2.simulate_single_step();
        let bodies = c1.system.get_bodies();
        assert_eq!(bodies, c2.system.get_bodies());
        for id in bodies {
            let [properties1, properties2] = [c1, c2].map(|c| {
                let lock = c.system.get_body_lock_interface().read(id).unwrap();
                let body = lock.body();
                assert!(body.is_in_broad_phase());
                let bounds = body.get_world_space_bounds();
                let velocities = (body.get_linear_velocity(), body.get_angular_velocity());
                let pose = (body.get_center_of_mass_position(), body.get_rotation());
                (body.is_active(), pose, velocities, bounds.min, bounds.max)
            });
            assert_eq!(properties1, properties2);
        }
        t += c1.delta_time;
    }
}

fn create_grid_of_boxes(num_threads: usize, quality: EMotionQuality, add_velocity: Vec3) -> PhysicsTestContext {
    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, num_threads, [1024, 4096, 1024]);
    let mut random = Random::default();
    c.create_floor();
    for x in 0..5 {
        for z in 0..5 {
            let position = RVec3::new(x as Real, 5.0, z as Real);
            let (rotation, half_extent) = (Quat::random(|| random.bits()), Vec3::replicate(0.1));
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let id = c.create_box(position, rotation, motion, quality, layer, half_extent, EActivation::Activate);
            let bodies = c.system.get_body_interface();
            bodies.set_restitution(id, random.range(0.0, 1.0));
            bodies.set_linear_velocity(id, Vec3::random(|| random.bits()) + add_velocity);
        }
    }
    c
}

// CPP: PhysicsDeterminismTests::TestGridOfBoxesDiscrete
#[test]
fn test_grid_of_boxes_discrete() {
    let [c1, c2] = [0, 15].map(|threads| create_grid_of_boxes(threads, EMotionQuality::Discrete, Vec3::zero()));
    compare_simulations(&c1, &c2, 5.0);
}

// CPP: PhysicsDeterminismTests::TestGridOfBoxesLinearCast
#[test]
fn test_grid_of_boxes_linear_cast() {
    let [c1, c2] =
        [0, 15].map(|threads| create_grid_of_boxes(threads, EMotionQuality::LinearCast, Vec3::new(0.0, 5.0, 0.0)));
    compare_simulations(&c1, &c2, 5.0);
}

fn create_grid_of_boxes_constrained(num_threads: usize) -> PhysicsTestContext {
    const NUM_PER_AXIS: u32 = 5;
    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, num_threads, [1024, 4096, 1024]);
    let mut random = Random::default();
    c.create_floor();
    // Adjacent bodies do not collide
    let mut group_filter = GroupFilterTable::new(NUM_PER_AXIS);
    (0..NUM_PER_AXIS - 1).for_each(|i| group_filter.disable_collision(i, i + 1));
    let group_filter: Arc<dyn GroupFilter> = Arc::new(group_filter);
    for x in 0..NUM_PER_AXIS {
        let mut prev_body = None;
        for z in 0..NUM_PER_AXIS {
            let position = RVec3::new(x as Real, 5.0, (0.2 * z as f32) as Real);
            let (rotation, half_extent) = (Quat::random(|| random.bits()), Vec3::replicate(0.1));
            let (motion, quality, layer) = (EMotionType::Dynamic, EMotionQuality::Discrete, layers::MOVING);
            let id = c.create_box(position, rotation, motion, quality, layer, half_extent, EActivation::Activate);
            let bodies = c.system.get_body_interface();
            bodies.set_restitution(id, random.range(0.0, 1.0));
            bodies.set_linear_velocity(id, Vec3::random(|| random.bits()));
            let group_filter = Some(group_filter.clone());
            bodies.set_collision_group(id, CollisionGroup { group_filter, group_id: x, sub_group_id: z });

            if let Some(prev_body) = prev_body {
                let position = position - Vec3::new(0.0, 0.0, 0.1);
                let settings = SwingTwistConstraintSettings {
                    position1: position,
                    position2: position,
                    twist_axis1: Vec3::axis_z(),
                    twist_axis2: Vec3::axis_z(),
                    plane_axis1: Vec3::axis_x(),
                    plane_axis2: Vec3::axis_x(),
                    normal_half_cone_angle: degrees_to_radians(45.0),
                    plane_half_cone_angle: degrees_to_radians(30.0),
                    twist_min_angle: degrees_to_radians(-15.0),
                    twist_max_angle: degrees_to_radians(15.0),
                    ..Default::default()
                };
                c.create_constraint(prev_body, id, &settings);
            }
            prev_body = Some(id);
        }
    }
    c
}

// CPP: PhysicsDeterminismTests::TestGridOfBoxesConstrained
#[test]
fn test_grid_of_boxes_constrained() {
    let [c1, c2] = [0, 15].map(create_grid_of_boxes_constrained);
    compare_simulations(&c1, &c2, 5.0);
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn the_context_has_its_threads() {
    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 15, [1024, 4096, 1024]);
    threads::check_threads(&c.jobs, 16);
}
