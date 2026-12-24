// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[path = "../common/physics_test_context.rs"]
pub mod physics_test_context;

use crate::test_layers::layers;
use physics_test_context::PhysicsTestContext;
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Counts its calls.
struct TestStepListener {
    count: AtomicU32,
    expected_steps: u32,
    expected_delta_time: f32,
}

impl PhysicsStepListener for TestStepListener {
    fn on_step(&self, context: &StepListenerContext) {
        assert_eq!(context.delta_time, self.expected_delta_time);
        assert_eq!(context.is_first_step, self.count.load(Relaxed).is_multiple_of(self.expected_steps));
        let new_count = self.count.fetch_add(1, Relaxed) + 1;
        assert_eq!(context.is_last_step, new_count.is_multiple_of(self.expected_steps));
    }
}

fn do_test(collision_steps: u32) {
    let c = PhysicsTestContext::new(1.0 / 60.0, collision_steps);
    let listeners: [_; 10] = std::array::from_fn(|_| {
        Arc::new(TestStepListener {
            count: AtomicU32::new(0),
            expected_steps: collision_steps,
            expected_delta_time: 1.0 / 60.0 / collision_steps as f32,
        })
    });
    listeners.iter().for_each(|l| c.system.add_step_listener(l.clone()));
    let check = |count| listeners.iter().for_each(|l| assert_eq!(l.count.load(Relaxed), count));

    // Without time there is no step
    c.simulate_no_delta_time();
    check(0);

    // Without an active body the listeners get calls, because they can activate one
    c.simulate_single_step();
    check(collision_steps);

    // An active body changes nothing
    let (dynamic, discrete) = (EMotionType::Dynamic, EMotionQuality::Discrete);
    c.create_box(
        RVec3::zero(),
        Quat::identity(),
        dynamic,
        discrete,
        layers::MOVING,
        Vec3::one(),
        EActivation::Activate,
    );
    c.simulate_single_step();
    check(2 * collision_steps);

    // No calls after the removal
    for l in &listeners {
        let l: Arc<dyn PhysicsStepListener> = l.clone();
        c.system.remove_step_listener(&l);
    }
    c.simulate_single_step();
    check(2 * collision_steps);
}

// CPP: PhysicsStepListenerTests::TestStepListener1
#[test]
fn test_step_listener1() {
    do_test(1);
}

// CPP: PhysicsStepListenerTests::TestStepListener2
#[test]
fn test_step_listener2() {
    do_test(2);
}

// CPP: PhysicsStepListenerTests::TestStepListener4
#[test]
fn test_step_listener4() {
    do_test(4);
}

// CPP: PhysicsStepListenerTests::TestActivateInStepListener
#[test]
fn test_activate_in_step_listener() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 2);
    c.zero_gravity();
    // It has no damping
    let body_id = c.create_box(
        RVec3::zero(),
        Quat::identity(),
        EMotionType::Dynamic,
        EMotionQuality::Discrete,
        layers::MOVING,
        Vec3::one(),
        EActivation::DontActivate,
    );
    let velocity = Vec3::new(10.0, 0.0, 0.0);

    struct MyStepListener(BodyID, Vec3);

    impl PhysicsStepListener for MyStepListener {
        fn on_step(&self, context: &StepListenerContext) {
            if context.is_first_step {
                // Activate the body with a velocity in the first step
                assert!(!context.body_interface().is_active(self.0));
                context.body_interface().set_linear_velocity(self.0, self.1);
            }
            assert!(context.body_interface().is_active(self.0));
        }
    }

    c.system.add_step_listener(Arc::new(MyStepListener(body_id, velocity)));
    c.simulate_single_step();

    let bodies = c.system.get_body_interface();
    assert!(bodies.is_active(body_id));
    assert_eq!(bodies.get_linear_velocity(body_id), velocity);
    assert_eq!(bodies.get_position(body_id), RVec3::from(c.delta_time * velocity));
}
