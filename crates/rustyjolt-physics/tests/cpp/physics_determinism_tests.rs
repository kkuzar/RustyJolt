// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;

/// Steps two simulations and checks after each step that they are equal.
fn compare_simulations(context1: &PhysicsTestContext, context2: &PhysicsTestContext, total_time: f32) {
    assert_eq!(context1.delta_time, context2.delta_time);
    let mut t = 0.0;
    while t <= total_time {
        context1.simulate_single_step();
        context2.simulate_single_step();
        let bodies1 = context1.system.get_bodies();
        assert_eq!(bodies1, context2.system.get_bodies());
        for id in bodies1 {
            let [properties1, properties2] = [context1, context2].map(|context| {
                let lock = context.system.get_body_lock_interface().read(id).unwrap();
                let body = lock.body();
                assert!(body.is_in_broad_phase());
                let bounds = body.get_world_space_bounds();
                (
                    body.is_active(),
                    body.get_center_of_mass_position(),
                    body.get_rotation(),
                    [body.get_linear_velocity(), body.get_angular_velocity(), bounds.min, bounds.max],
                )
            });
            assert_eq!(properties1, properties2, "{id:?} at {t} s");
        }
        t += context1.delta_time;
    }
}

fn create_grid_of_boxes_discrete(context: &PhysicsTestContext) {
    let mut random = Random::default();
    context.create_floor();
    for x in 0..5 {
        for z in 0..5 {
            let position = RVec3::new(x as Real, 5.0, z as Real);
            let rotation = Quat::random(|| random.bits());
            let (dynamic, discrete) = (EMotionType::Dynamic, EMotionQuality::Discrete);
            let half_extent = Vec3::replicate(0.1);
            let activate = EActivation::Activate;
            let id = context.create_box(position, rotation, dynamic, discrete, layers::MOVING, half_extent, activate);
            let bodies = context.system.get_body_interface();
            bodies.set_restitution(id, random.range(0.0, 1.0));
            bodies.set_linear_velocity(id, Vec3::random(|| random.bits()));
        }
    }
}

// CPP: PhysicsDeterminismTests::TestGridOfBoxesDiscrete
#[test]
fn test_grid_of_boxes_discrete() {
    let limits = [1024, 4096, 1024];
    let context1 = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, limits);
    create_grid_of_boxes_discrete(&context1);
    let context2 = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 15, limits);
    create_grid_of_boxes_discrete(&context2);
    compare_simulations(&context1, &context2, 5.0);
}
