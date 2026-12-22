// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::contact_listener_tests::logging_contact_listener::{EType, LoggingContactListener, contains};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use EActivation::{Activate, DontActivate};
use EMotionType::{Dynamic, Static};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

const BOX_EXTENT: f32 = 0.5;
const FREQUENCY: f32 = 60.0;
/// Fast enough to step 2 meters in a single simulation step.
const VELOCITY: Vec3 = Vec3::new(2.0 * FREQUENCY, 0.0, 0.0);
const POS1: RVec3 = RVec3::new(-1.0, 0.0, 0.0);
const POS2: RVec3 = RVec3::new(1.0, 0.0, 0.0);
const DISCRETE: EMotionQuality = EMotionQuality::Discrete;
const LINEAR_CAST: EMotionQuality = EMotionQuality::LinearCast;

/// The activated bodies: the part of `LoggingBodyActivationListener.h` that these tests use.
#[derive(Default)]
struct Activations(Mutex<Vec<BodyID>>);

impl BodyActivationListener for Activations {
    fn on_body_activated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push(id);
    }

    fn on_body_deactivated(&self, _: BodyID, _: u64) {}
}

/// No gravity, a step of 1 / `FREQUENCY` and a contact listener.
fn context() -> (PhysicsTestContext, Arc<LoggingContactListener>, f32) {
    let c = PhysicsTestContext::new(1.0 / FREQUENCY, 1);
    c.zero_gravity();
    let listener = Arc::new(LoggingContactListener::default());
    c.system.set_contact_listener(Some(listener.clone()));
    let slop = c.system.get_physics_settings().penetration_slop;
    (c, listener, slop)
}

/// For the calls on a body that the body interface does with other effects.
fn step(c: &PhysicsTestContext, id: BodyID, f: impl FnOnce(BodyStep)) {
    f(c.system.get_body_lock_interface().write(id).unwrap().body().as_step());
}

fn add_box(c: &PhysicsTestContext, position: RVec3, quality: EMotionQuality, activation: EActivation) -> BodyID {
    let (rotation, half_extent) = (Quat::identity(), Vec3::replicate(BOX_EXTENT));
    c.create_box(position, rotation, Dynamic, quality, layers::MOVING, half_extent, activation)
}

fn add_moving_box(c: &PhysicsTestContext, position: RVec3, quality: EMotionQuality, velocity: Vec3) -> BodyID {
    let id = add_box(c, position, quality, Activate);
    step(c, id, |b| b.set_linear_velocity(velocity));
    id
}

/// Checks position, linear and angular velocity.
fn check(c: &PhysicsTestContext, id: BodyID, position: RVec3, tolerance: f32, velocity: Vec3) {
    let bi = c.system.get_body_interface();
    assert_approx!(bi.get_position(id), position, tolerance);
    assert_approx!(bi.get_linear_velocity(id), velocity);
    assert_approx!(bi.get_angular_velocity(id), Vec3::zero());
}

/// The two boxes tunnel through each other in one step.
fn tunnel_through(quality1: EMotionQuality) {
    let (c, listener, _) = context();
    let box1 = add_moving_box(&c, POS1, quality1, VELOCITY);
    if quality1 == DISCRETE {
        // Linear cast uses the inner radius
        let lock = c.system.get_body_lock_interface().read(box1).unwrap();
        assert_approx!(lock.body().get_shape().get_inner_radius(), BOX_EXTENT);
    }
    let box2 = add_moving_box(&c, POS2, DISCRETE, -VELOCITY);

    c.simulate_single_step();

    assert_eq!(listener.take().len(), 0);
    check(&c, box1, POS1 + RVec3::from(VELOCITY / FREQUENCY), 1.0e-6, VELOCITY);
    check(&c, box2, POS2 - RVec3::from(VELOCITY / FREQUENCY), 1.0e-6, -VELOCITY);
}

// CPP: MotionQualityLinearCastTests::TestDiscreteBoxVsDiscreteBox
#[test]
fn test_discrete_box_vs_discrete_box() {
    tunnel_through(DISCRETE);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxVsLinearCastBoxElastic
#[test]
fn test_linear_cast_box_vs_linear_cast_box_elastic() {
    let (c, listener, slop) = context();
    let box1 = add_moving_box(&c, POS1, LINEAR_CAST, VELOCITY);
    let box2 = add_moving_box(&c, POS2, LINEAR_CAST, -VELOCITY);
    for id in [box1, box2] {
        c.system.get_body_interface().set_restitution(id, 1.0);
    }
    // The boxes touch at the center and then move `steps` steps apart
    let check_both = |steps: f32| {
        let moved = RVec3::from(VELOCITY * steps / FREQUENCY);
        check(&c, box1, RVec3::new(-BOX_EXTENT as Real, 0.0, 0.0) - moved, slop, -VELOCITY);
        check(&c, box2, RVec3::new(BOX_EXTENT as Real, 0.0, 0.0) + moved, slop, VELOCITY);
    };

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, box1, box2));
    assert!(contains(&log, EType::Add, box1, box2));
    check_both(0.0);

    // They overlapped at the start of the step, so the contact persists
    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, box1, box2));
    assert!(contains(&log, EType::Persist, box1, box2));
    check_both(1.0);

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 1);
    assert!(contains(&log, EType::Remove, box1, box2));
    check_both(2.0);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxVsLinearCastBoxInelastic
#[test]
fn test_linear_cast_box_vs_linear_cast_box_inelastic() {
    let (c, listener, slop) = context();
    let box1 = add_moving_box(&c, POS1, LINEAR_CAST, VELOCITY);
    let box2 = add_moving_box(&c, POS2, LINEAR_CAST, -VELOCITY);
    let check_both = || {
        check(&c, box1, RVec3::new(-BOX_EXTENT as Real, 0.0, 0.0), slop, Vec3::zero());
        check(&c, box2, RVec3::new(BOX_EXTENT as Real, 0.0, 0.0), slop, Vec3::zero());
    };

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, box1, box2));
    assert!(contains(&log, EType::Add, box1, box2));
    check_both();

    // The contact persists as they do not move
    for i in 0..10 {
        c.simulate_single_step();
        let log = listener.take();
        if i == 0 {
            // Later steps use the contact cache, without a validate
            assert_eq!(log.len(), 2);
            assert!(contains(&log, EType::Validate, box1, box2));
        } else {
            assert_eq!(log.len(), 1);
        }
        assert!(contains(&log, EType::Persist, box1, box2));
        check_both();
    }
}

/// A linear cast box hits a sleeping box, which wakes up and moves from the next step.
fn vs_inactive(quality2: EMotionQuality) {
    let (c, listener, slop) = context();
    let activations = Arc::new(Activations::default());
    c.system.set_body_activation_listener(Some(activations.clone()));
    let bi = c.system.get_body_interface();
    let box1 = add_moving_box(&c, POS1, LINEAR_CAST, VELOCITY);
    let box2 = add_box(&c, POS2, quality2, DontActivate);
    assert!(!bi.is_active(box2));

    c.simulate_single_step();

    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, box1, box2));
    assert!(contains(&log, EType::Add, box1, box2));
    let new_velocity = VELOCITY * 0.5;
    let touching = POS2 - RVec3::new((2.0 * BOX_EXTENT) as Real, 0.0, 0.0);
    check(&c, box1, touching, slop, new_velocity);
    check(&c, box2, POS2, 1.0e-6, new_velocity);
    assert!(bi.is_active(box2));
    assert!(activations.0.lock().unwrap().contains(&box2));

    c.simulate_single_step();

    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, box1, box2));
    assert!(contains(&log, EType::Persist, box1, box2));
    let moved = RVec3::from(new_velocity / FREQUENCY);
    check(&c, box1, touching + moved, slop, new_velocity);
    check(&c, box2, POS2 + moved, 1.0e-6, new_velocity);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxVsInactiveLinearCastBox
#[test]
fn test_linear_cast_box_vs_inactive_linear_cast_box() {
    vs_inactive(LINEAR_CAST);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxVsInactiveDiscreteBox
#[test]
fn test_linear_cast_box_vs_inactive_discrete_box() {
    vs_inactive(DISCRETE);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxVsInactiveDiscreteBoxAngled
#[test]
fn test_linear_cast_box_vs_inactive_discrete_box_angled() {
    let offset = Vec3::new(1.0, 0.0, -2.0);
    let velocity = offset * (-FREQUENCY * 2.0);

    let (c, listener, slop) = context();
    let activations = Arc::new(Activations::default());
    c.system.set_body_activation_listener(Some(activations.clone()));
    let bi = c.system.get_body_interface();

    // box1 exactly hits the center of a face of box2
    let face = RVec3::new((2.0 * BOX_EXTENT) as Real, 0.0, 0.0);
    let box1 = add_moving_box(&c, face + RVec3::from(offset), LINEAR_CAST, velocity);
    let box2 = add_box(&c, RVec3::zero(), DISCRETE, DontActivate);
    for id in [box1, box2] {
        bi.set_restitution(id, 1.0);
        bi.set_friction(id, 0.0);
    }
    assert!(!bi.is_active(box2));

    c.simulate_single_step();

    // box2 takes the x velocity of box1 and does not move in this step
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, box1, box2));
    assert!(contains(&log, EType::Add, box1, box2));
    let new_velocity1 = Vec3::new(0.0, 0.0, velocity.get_z());
    let new_velocity2 = Vec3::new(velocity.get_x(), 0.0, 0.0);
    // 2x as fast in z and the slop is allowed in x: sqrt(1^2 + 2^2) ~ 2.3
    assert_approx!(bi.get_position(box1), face, 2.3 * slop);
    assert_approx!(bi.get_linear_velocity(box1), new_velocity1, 1.0e-4);
    assert_approx!(bi.get_angular_velocity(box1), Vec3::zero(), 2.0e-4);
    assert_approx!(bi.get_position(box2), RVec3::zero());
    assert_approx!(bi.get_linear_velocity(box2), new_velocity2, 1.0e-4);
    assert_approx!(bi.get_angular_velocity(box2), Vec3::zero(), 2.0e-4);
    assert!(bi.is_active(box2));
    assert!(activations.0.lock().unwrap().contains(&box2));
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxVsFastDiscreteBox
#[test]
fn test_linear_cast_box_vs_fast_discrete_box() {
    // All discrete bodies move before the linear cast bodies are tested
    tunnel_through(LINEAR_CAST);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxVsSlowDiscreteBox
#[test]
fn test_linear_cast_box_vs_slow_discrete_box() {
    let (c, listener, slop) = context();
    let box1 = add_moving_box(&c, POS1, LINEAR_CAST, VELOCITY);
    // -0.1 meter in 1 step
    let velocity2 = Vec3::new(-0.1 * FREQUENCY, 0.0, 0.0);
    let box2 = add_moving_box(&c, POS2, DISCRETE, velocity2);

    c.simulate_single_step();

    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, box1, box2));
    assert!(contains(&log, EType::Add, box1, box2));
    let new_pos2 = POS2 + RVec3::from(velocity2 / FREQUENCY);
    let new_velocity = (VELOCITY + velocity2) * 0.5;
    check(&c, box1, new_pos2 - RVec3::new((2.0 * BOX_EXTENT) as Real, 0.0, 0.0), slop, new_velocity);
    check(&c, box2, new_pos2, 1.0e-6, new_velocity);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastBoxesVsManyInactiveDiscreteBoxes
#[test]
fn test_linear_cast_boxes_vs_many_inactive_discrete_boxes() {
    let (c, listener, _) = context();
    let bi = c.system.get_body_interface();

    // More than are activated in one batch (64), each hit halfway through the step
    let inactive: Vec<BodyID> = (0..65)
        .map(|i| {
            let offset = RVec3::new(0.0, 0.0, (2.0 * i as f32) as Real);
            add_moving_box(&c, POS1 + offset, LINEAR_CAST, VELOCITY);
            let box2 = add_box(&c, POS2 + offset, DISCRETE, DontActivate);
            assert!(!bi.is_active(box2));
            box2
        })
        .collect();

    // Hits the first one from the other side later in the step, when it is already active
    let box3 = add_moving_box(&c, POS2 + RVec3::new(2.5, 0.0, 0.0), LINEAR_CAST, -VELOCITY);

    c.simulate_single_step();

    // The last one hit the first box, which has no CCD body
    for &box2 in &inactive {
        assert!(bi.is_active(box2));
    }
    assert!(contains(&listener.take(), EType::Add, box3, inactive[0]));
    let new_velocity = VELOCITY * -0.25;
    assert_approx!(bi.get_linear_velocity(box3), new_velocity);
    assert_approx!(bi.get_linear_velocity(inactive[0]), new_velocity);
}

// CPP: MotionQualityLinearCastTests::TestLinearCastHitIndependentOfBodyAddOrder
#[test]
fn test_linear_cast_hit_independent_of_body_add_order() {
    // A box that lands flat on two static bodies with level tops hits both at the same fraction. The hit must not
    // depend on the order in which they were added, as long as their IDs are the same
    let simulate = |floor_first: bool| {
        let (floor_id, strip_id, box_id) = (BodyID::new(0), BodyID::new(1), BodyID::new(2));
        let c = PhysicsTestContext::new(1.0 / FREQUENCY, 1);
        let bi = c.system.get_body_interface();
        let settings = |half_extent, position, rotation, motion, layer| {
            let shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap();
            BodyCreationSettings::new(shape, position, rotation, motion, layer)
        };
        let add = |id, settings: &BodyCreationSettings, activation| {
            bi.create_body_with_id(id, settings).unwrap();
            bi.add_body(id, activation).unwrap();
        };

        // A large floor and a narrow strip lying in it, both with their top at Y = 0
        let (identity, layer) = (Quat::identity(), layers::NON_MOVING);
        let floor_pos = RVec3::new(0.0, -1.0, 0.0);
        let floor = settings(Vec3::new(100.0, 1.0, 100.0), floor_pos, identity, Static, layer);
        let strip_pos = RVec3::new(0.0, -1.0, 0.5);
        let strip = settings(Vec3::new(8.0, 1.0, 0.5), strip_pos, identity, Static, layer);
        let order = [(floor_id, &floor), (strip_id, &strip)];
        for i in if floor_first { [0, 1] } else { [1, 0] } {
            add(order[i].0, order[i].1, DontActivate);
        }

        // A flat box across the edge of the strip, fast enough to be cast
        let rotation = Quat::rotation(Vec3::axis_y(), 0.6);
        let position = RVec3::new(0.0, 3.75, 1.0);
        let mut falling = settings(Vec3::new(1.0, 0.1, 0.3), position, rotation, Dynamic, layers::MOVING);
        falling.motion_quality = LINEAR_CAST;
        falling.linear_velocity = Vec3::new(0.0, -9.0, 0.0);
        add(box_id, &falling, Activate);

        c.simulate(2.0, || {});

        let (position, rotation) = bi.get_position_and_rotation(box_id);
        let (linear, angular) = bi.get_linear_and_angular_velocity(box_id);
        (position, rotation, linear, angular)
    };

    let floor_first = simulate(true);
    let strip_first = simulate(false);

    assert!(floor_first.0.get_y() < 0.2); // The box has landed
    assert_eq!(floor_first, strip_first);
}
