// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::contact_listener_tests::logging_contact_listener::{EType, LogEntry, LoggingContactListener, contains};
use crate::physics_step_listener_tests::physics_test_context::{MOVING2, PhysicsTestContext};
use crate::test_layers::{broad_phase_layers, layers};
use EActivation::{Activate, DontActivate};
use EMotionType::{Dynamic, Kinematic, Static};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

const GRAVITY: Vec3 = Vec3::new(0.0, -9.81, 0.0);
const DISCRETE: EMotionQuality = EMotionQuality::Discrete;
const MOVING: ObjectLayer = layers::MOVING;

/// `CHECK_APPROX_EQUAL` for a quaternion.
fn check_quat(a: Quat, b: Quat, tolerance: f32) {
    let max = tolerance * tolerance;
    assert!(a.is_close(b, max) || a.is_close(-b, max), "{a:?} is not close to {b:?}");
}

fn check_mat(a: Mat44, b: Mat44, tolerance: f32) {
    assert!(a.is_close(b, tolerance * tolerance), "{a:?} is not close to {b:?}");
}

fn context() -> PhysicsTestContext {
    PhysicsTestContext::new(1.0 / 60.0, 1)
}

/// The three time steps that many tests of C++ use.
fn for_each_step(test: impl Fn(PhysicsTestContext)) {
    for (delta_time, steps) in [(1.0 / 60.0, 1), (2.0 / 60.0, 2), (4.0 / 60.0, 4)] {
        test(PhysicsTestContext::new(delta_time, steps));
    }
}

/// An active discrete body.
fn add_box(
    c: &PhysicsTestContext,
    position: RVec3,
    motion: EMotionType,
    layer: ObjectLayer,
    half_extent: Vec3,
) -> BodyID {
    c.create_box(position, Quat::identity(), motion, DISCRETE, layer, half_extent, Activate)
}

/// An active, dynamic, discrete sphere in the moving layer.
fn add_sphere(c: &PhysicsTestContext, position: RVec3, radius: f32) -> BodyID {
    c.create_sphere(position, radius, Dynamic, DISCRETE, MOVING, Activate)
}

fn read<R>(c: &PhysicsTestContext, id: BodyID, f: impl FnOnce(BodyRef) -> R) -> R {
    f(c.system.get_body_lock_interface().read(id).unwrap().body())
}

/// For the calls on a body that the body interface does with other effects.
fn step(c: &PhysicsTestContext, id: BodyID, f: impl FnOnce(BodyStep)) {
    f(c.system.get_body_lock_interface().write(id).unwrap().body().as_step());
}

fn listen(c: &PhysicsTestContext) -> Arc<LoggingContactListener> {
    let listener = Arc::new(LoggingContactListener::default());
    c.system.set_contact_listener(Some(listener.clone()));
    listener
}

/// `Contains` with sub shape IDs.
fn contains_sub(log: &[LogEntry], kind: EType, a: (BodyID, SubShapeID), b: (BodyID, SubShapeID)) -> bool {
    log.iter().any(|e| {
        let m = e.manifold.as_ref();
        let entry = m.map(|m| [(e.body1, m.sub_shape_id1), (e.body2, m.sub_shape_id2)]);
        e.kind == kind && (entry == Some([a, b]) || entry == Some([b, a]))
    })
}

/// `LoggingBodyActivationListener.h`: `true` is an activation.
#[derive(Default)]
struct ActivationLog(Mutex<Vec<(bool, BodyID)>>);

impl ActivationLog {
    fn take(&self) -> Vec<(bool, BodyID)> {
        std::mem::take(&mut self.0.lock().unwrap())
    }
}

impl BodyActivationListener for ActivationLog {
    fn on_body_activated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push((true, id));
    }

    fn on_body_deactivated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push((false, id));
    }
}

// CPP: PhysicsTests::TestPhysicsTestContext
#[test]
fn test_physics_test_context() {
    let simulation_time = 2.0;
    let initial_pos = RVec3::new(0.0, 10.0, 0.0);
    let c = context();
    let simulated_pos = c.predict_position(initial_pos, Vec3::zero(), GRAVITY, simulation_time);
    let integrated_position = initial_pos + RVec3::from(GRAVITY * 0.5 * square(simulation_time));
    assert_approx!(integrated_position, simulated_pos, 0.2);

    let initial_rot = Quat::rotation(Vec3::axis_y(), 0.1);
    let angular_acceleration = Vec3::new(0.0, 2.0, 0.0);
    let simulated_rot = c.predict_orientation(initial_rot, Vec3::zero(), angular_acceleration, simulation_time);
    let integrated = angular_acceleration * 0.5 * square(simulation_time);
    let length = integrated.length();
    let integrated_rot = Quat::rotation(integrated / length, length) * initial_rot;
    check_quat(integrated_rot, simulated_rot, 0.02);
}

// CPP: PhysicsTests::TestPhysicsBodyLock
#[test]
fn test_physics_body_lock() {
    let c = context();
    let locks = c.system.get_body_lock_interface();
    let bi = c.system.get_body_interface();
    let new_box = || add_box(&c, RVec3::zero(), Static, ObjectLayer(0), Vec3::one());
    let in_broad_phase = |id| locks.read(id).is_some_and(|l| l.body().is_in_broad_phase());

    assert!(locks.read(BodyID::INVALID).is_none());
    assert!(!in_broad_phase(BodyID::INVALID));

    let body1 = new_box();
    assert_eq!((body1.get_index(), body1.get_sequence_number()), (0, 1));
    let body2 = new_box();
    assert_eq!((body2.get_index(), body2.get_sequence_number()), (1, 1));

    assert!(locks.read(body1).is_some());
    assert!(in_broad_phase(body1));

    // Release the lock early
    let mut lock1 = locks.read(body1);
    assert!(lock1.is_some());
    assert!(lock1.as_ref().unwrap().body().is_in_broad_phase());
    lock1.take();
    assert!(lock1.is_none());
    assert!(!lock1.is_some_and(|l| l.body().is_in_broad_phase()));

    bi.remove_body(body1);
    {
        let mut lock1 = locks.write(body1).expect("the body still exists");
        assert!(!lock1.body().as_ref().is_in_broad_phase());
    }
    bi.destroy_body(body1);
    assert!(locks.write(body1).is_none());
    assert!(!in_broad_phase(body1));

    let body3 = new_box();
    assert_eq!(body3.get_index(), 0); // Index reused
    assert_eq!(body3.get_sequence_number(), 2);
    assert!(locks.read(body3).is_some());
    assert!(in_broad_phase(body3));

    assert!(locks.read(body1).is_none());
    assert!(!in_broad_phase(body1));
}

// CPP: PhysicsTests::TestPhysicsBodyLockMulti
#[test]
fn test_physics_body_lock_multi() {
    let c = context();
    let locks = c.system.get_body_lock_interface();
    {
        let lock = locks.read_multi(&[BodyID::INVALID; 2]);
        assert!(lock.body(0).is_none());
        assert!(lock.body(1).is_none());
    }

    let bodies = [(); 2].map(|()| add_box(&c, RVec3::zero(), Static, ObjectLayer(0), Vec3::one()));
    {
        let mut lock = locks.write_multi(&bodies);
        assert_eq!(lock.body(0).map(|b| b.as_ref().get_id()), Some(bodies[0]));
        assert_eq!(lock.body(1).map(|b| b.as_ref().get_id()), Some(bodies[1]));
    }
    {
        let mut lock = Some(locks.write_multi(&bodies));
        let l = lock.as_mut().unwrap();
        assert_eq!(l.steps().count(), 2);
        assert_eq!(l.body(0).map(|b| b.as_ref().get_id()), Some(bodies[0]));
        assert_eq!(l.body(1).map(|b| b.as_ref().get_id()), Some(bodies[1]));
        lock.take();
        assert_eq!(lock.map_or(0, |l| l.steps().count()), 0);
    }

    c.system.get_body_interface().remove_body(bodies[0]);
    c.system.get_body_interface().destroy_body(bodies[0]);
    let lock = locks.read_multi(&bodies);
    assert!(lock.body(0).is_none());
    assert_eq!(lock.body(1).map(|b| b.get_id()), Some(bodies[1]));
}

// CPP: PhysicsTests::TestPhysicsBodyID
#[test]
fn test_physics_body_id() {
    let id = BodyID::new(0);
    assert_eq!((id.get_index(), id.get_sequence_number()), (0, 0));
    let id = BodyID::new(!BodyID::BROAD_PHASE_BIT);
    assert_eq!((id.get_index(), id.get_sequence_number()), (BodyID::MAX_BODY_INDEX, BodyID::MAX_SEQUENCE_NUMBER));
}

// CPP: PhysicsTests::TestPhysicsBodyIDSequenceNumber
#[test]
fn test_physics_body_id_sequence_number() {
    let c = context();
    let bi = c.system.get_body_interface();
    let new_box = || add_box(&c, RVec3::zero(), Dynamic, MOVING, Vec3::one());
    let body0 = new_box();
    assert_eq!(body0, BodyID::with_sequence_number(0, 1));

    // The sequence numbers are not used again until after 256 iterations
    for seq_no in 1..258 {
        let body1 = new_box();
        assert_eq!(body1, BodyID::with_sequence_number(1, seq_no as u8));
        bi.remove_body(body1);
        bi.destroy_body(body1);
    }

    bi.remove_body(body0);
    bi.destroy_body(body0);
}

// CPP: PhysicsTests::TestPhysicsBodyIDOverride
#[test]
fn test_physics_body_id_override() {
    let c = context();
    let bi = c.system.get_body_interface();
    let id = BodyID::with_sequence_number;
    let shape = BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let bc = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), Static, layers::NON_MOVING);
    let id_of = |i| read(&c, i, |b| b.get_id());

    let b1 = bi.create_body(&bc).unwrap();
    assert_eq!(b1, id(0, 1));
    assert!(bi.create_body_with_id(id(0, 1), &bc).is_err()); // Same ID and sequence number
    assert!(bi.create_body_with_id(id(0, 2), &bc).is_err()); // Other sequence number
    bi.destroy_body(b1);

    // A custom ID with a high sequence number
    bi.create_body_with_id(id(0, 10), &bc).unwrap();
    assert_eq!(id_of(id(0, 10)), id(0, 10));
    bi.destroy_body(id(0, 10));

    // The index is used again, but with a new sequence number
    let b1 = bi.create_body(&bc).unwrap();
    assert_eq!(b1, id(0, 11));

    // Another ID, which leaves 1 slot open. Allocation and assignment are separate
    let body = bi.create_body_without_id(&bc).unwrap();
    assert!(body.as_ref().get_id().is_invalid());
    let b2 = id(2, 1);
    assert!(bi.assign_custom_body_id(body, b2).is_ok());
    assert_eq!(id_of(b2), b2);

    let b3 = bi.create_body(&bc).unwrap();
    assert_eq!(b3, id(1, 1)); // The open slot
    let b4 = bi.create_body(&bc).unwrap();
    assert_eq!(b4, id(3, 1)); // Not the body with the specified ID

    assert!(bi.create_body_with_id(id(3, 1), &bc).is_err());
    bi.destroy_body(b4);
    assert!(bi.create_body_with_id(id(3, 1), &bc).is_ok());
    assert_eq!(id_of(b4), id(3, 1));

    // Unassigning and deallocation are separate
    let body = bi.unassign_body_id(b1).expect("the body exists");
    assert!(body.as_ref().get_id().is_invalid());
    drop(body);

    bi.destroy_body(b2);
    bi.destroy_body(b3);
    bi.destroy_body(b4);

    bi.create_body_with_id(id(0, 1), &bc).unwrap();
    assert_eq!(id_of(id(0, 1)), id(0, 1));
    bi.destroy_body(id(0, 1));
}

// CPP: PhysicsTests::TestPhysicsBodyUserData
#[test]
fn test_physics_body_user_data() {
    let c = context();
    let shape = BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let mut settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), Dynamic, MOVING);
    settings.user_data = 0x1234567887654321;
    let body = c.system.get_body_interface().create_body(&settings).unwrap();
    assert_eq!(read(&c, body, |b| b.get_user_data()), 0x1234567887654321);

    step(&c, body, |b| b.set_user_data(0x5678123443218765));
    assert_eq!(read(&c, body, |b| b.get_user_data()), 0x5678123443218765);
    assert_eq!(read(&c, body, |b| b.get_body_creation_settings()).user_data, 0x5678123443218765);
}

// CPP: PhysicsTests::TestPhysicsOverrideMassAndInertia
#[test]
fn test_physics_override_mass_and_inertia() {
    let c = context();
    let bi = c.system.get_body_interface();

    let density = 1234.0;
    let extent = Vec3::new(2.0, 4.0, 6.0);
    let expected_mass = extent.get_x() * extent.get_y() * extent.get_z() * density;
    // https://en.wikipedia.org/wiki/List_of_moments_of_inertia
    let [x, y, z] = [extent.get_x(), extent.get_y(), extent.get_z()].map(square);
    let squared_extents = Vec3::new(y + z, x + z, x + y);
    let expected_inertia = squared_extents * (expected_mass / 12.0);

    let mut shape_settings = BoxShapeSettings::new(extent * 0.5, DEFAULT_CONVEX_RADIUS, None);
    shape_settings.base.density = density;
    let (position, rotation) = (RVec3::zero(), Quat::identity());
    let mut body_settings =
        BodyCreationSettings::with_shape_settings(Arc::new(shape_settings), position, rotation, Dynamic, MOVING);

    let check = |settings: &BodyCreationSettings, mass: f32, rotation: Quat, diagonal: Vec3| {
        let id = bi.create_body(settings).unwrap();
        read(&c, id, |b| {
            assert_approx!(b.get_inverse_mass(), 1.0 / mass);
            check_quat(b.get_inertia_rotation(), rotation, 1.0e-6);
            assert_approx!(b.get_inverse_inertia_diagonal(), diagonal.reciprocal());
        });
        id
    };
    let b1 = check(&body_settings, expected_mass, Quat::identity(), expected_inertia);

    let new_mass = 2.0;
    c.system.get_body_lock_interface().write(b1).unwrap().body().scale_to_mass(new_mass);
    read(&c, b1, |b| {
        assert_approx!(b.get_inverse_mass(), 1.0 / new_mass);
        check_quat(b.get_inertia_rotation(), Quat::identity(), 1.0e-6);
        assert_approx!(b.get_inverse_inertia_diagonal(), (squared_extents * (new_mass / 12.0)).reciprocal());
    });

    // Override only the mass
    let mass = 13.0;
    body_settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    body_settings.mass_properties_override.mass = mass;
    check(&body_settings, mass, Quat::identity(), squared_extents * (mass / 12.0));

    // Override both. The diagonal goes from big to small, so that the decomposition returns the same rotation
    let inertia = Vec3::new(3.0, 2.0, 1.0);
    let inertia_rotation = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.1 * std::f32::consts::PI);
    body_settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    body_settings.mass_properties_override.inertia =
        Mat44::rotation(inertia_rotation) * Mat44::scale(inertia) * Mat44::rotation(inertia_rotation.inversed());
    check(&body_settings, mass, inertia_rotation, inertia);
}

// CPP: PhysicsTests::TestPhysicsFreeFall
#[test]
fn test_physics_free_fall() {
    for_each_step(|c| {
        let initial_pos = RVec3::new(0.0, 10.0, 0.0);
        let time = 2.0;
        let body = add_box(&c, initial_pos, Dynamic, MOVING, Vec3::one());
        let bi = c.system.get_body_interface();
        assert_approx!(initial_pos, bi.get_position(body));
        assert_approx!(Vec3::zero(), bi.get_linear_velocity(body));

        c.simulate(time, || {});

        assert_approx!(GRAVITY * time, bi.get_linear_velocity(body), 1.0e-4);
        let expected_pos = c.predict_position(initial_pos, Vec3::zero(), GRAVITY, time);
        assert_approx!(expected_pos, bi.get_position(body));
    });
}

// CPP: PhysicsTests::TestPhysicsApplyForce
#[test]
fn test_physics_apply_force() {
    for_each_step(|c| {
        let initial_pos = RVec3::new(0.0, 10.0, 0.0);
        let acceleration = Vec3::new(2.0, 0.0, 0.0);
        let time = 2.0;
        let body = add_box(&c, initial_pos, Dynamic, MOVING, Vec3::one());
        let bi = c.system.get_body_interface();
        assert_approx!(initial_pos, bi.get_position(body));
        assert_approx!(Vec3::zero(), bi.get_linear_velocity(body));

        let mass = cubed(2.0_f32) * 1000.0; // Volume * density
        assert_approx!(1.0 / mass, read(&c, body, |b| b.get_inverse_mass()));

        c.simulate(time, || step(&c, body, |b| b.add_force(acceleration * mass)));

        assert_approx!((GRAVITY + acceleration) * time, bi.get_linear_velocity(body), 1.0e-4);
        let expected_pos = c.predict_position(initial_pos, Vec3::zero(), GRAVITY + acceleration, time);
        assert_approx!(expected_pos, bi.get_position(body));
    });
}

// CPP: PhysicsTests::TestPhysicsApplyTorque
#[test]
fn test_physics_apply_torque() {
    for_each_step(|c| {
        let angular_acceleration = Vec3::new(0.0, 2.0, 0.0);
        let time = 2.0;
        let body = add_box(&c, RVec3::new(0.0, 10.0, 0.0), Dynamic, MOVING, Vec3::one());
        let bi = c.system.get_body_interface();
        check_quat(Quat::identity(), bi.get_rotation(body), 1.0e-6);
        assert_approx!(Vec3::zero(), bi.get_angular_velocity(body));

        let mass = cubed(2.0_f32) * 1000.0;
        assert_approx!(1.0 / mass, read(&c, body, |b| b.get_inverse_mass()));
        let inertia = mass * 8.0 / 12.0;
        let inverse = read(&c, body, |b| b.get_local_space_inverse_inertia());
        check_mat(Mat44::scale(Vec3::replicate(1.0 / inertia)), inverse, 1.0e-6);

        c.simulate(time, || step(&c, body, |b| b.add_torque(angular_acceleration * inertia)));

        assert_approx!(angular_acceleration * time, bi.get_angular_velocity(body), 1.0e-4);
        let expected_rot = c.predict_orientation(Quat::identity(), Vec3::zero(), angular_acceleration, time);
        check_quat(expected_rot, bi.get_rotation(body), 1.0e-4);
    });
}

/// A sphere that will hit the floor after one second, with its start and hit position.
fn falling_sphere(c: &PhysicsTestContext, restitution: f32) -> (BodyID, RVec3, RVec3) {
    let distance = c.predict_position(RVec3::zero(), Vec3::zero(), GRAVITY, 1.0);
    let floor_hit_epsilon = 1.0e-4_f32; // So that the collision is found for sure
    let floor_hit_pos = RVec3::new(0.0, (1.0 - floor_hit_epsilon) as Real, 0.0);
    let initial_pos = floor_hit_pos - distance;
    c.create_floor();
    let body = add_sphere(c, initial_pos, 1.0);
    c.system.get_body_interface().set_restitution(body, restitution);
    (body, initial_pos, floor_hit_pos)
}

// CPP: PhysicsTests::TestPhysicsCollisionElastic
#[test]
fn test_physics_collision_elastic() {
    for gravity_through_add_force in [false, true] {
        for_each_step(|c| {
            let time = 1.0;
            // Cancel the normal gravity, AddForce applies it
            if gravity_through_add_force {
                c.zero_gravity();
            }
            let (body, initial_pos, floor_hit_pos) = falling_sphere(&c, 1.0);
            let bi = c.system.get_body_interface();
            let apply_gravity = || {
                if gravity_through_add_force {
                    // Reset after the step
                    assert_eq!(read(&c, body, |b| b.get_accumulated_force()), Vec3::zero());
                    step(&c, body, |b| b.add_force(GRAVITY / b.get_inverse_mass()));
                }
            };

            c.simulate(time, apply_gravity);
            assert_approx!(floor_hit_pos, bi.get_position(body));
            // The collision is not processed yet
            assert_approx!(GRAVITY * time, bi.get_linear_velocity(body), 1.0e-4);

            apply_gravity();
            c.simulate_single_step();

            // The velocity is reversed
            let sub_step = c.get_step_delta_time();
            let remaining = c.delta_time - sub_step;
            let after_sub_step = -GRAVITY * time;
            let after_full_step = after_sub_step + GRAVITY * remaining;
            assert_approx!(after_full_step, bi.get_linear_velocity(body), 1.0e-4);

            let pos_sub_step = floor_hit_pos + RVec3::from(after_sub_step * sub_step);
            let pos_full_step = c.predict_position(pos_sub_step, after_sub_step, GRAVITY, remaining);
            assert_approx!(pos_full_step, bi.get_position(body));

            // With a fully elastic body we reach the initial position again
            let expected_pos = c.predict_position(pos_full_step, after_full_step, GRAVITY, time - c.delta_time);
            c.simulate(time - c.delta_time, apply_gravity);
            assert_approx!(expected_pos, bi.get_position(body), 1.0e-5);
            assert_approx!(expected_pos, initial_pos, 1.0e-5);

            // One more step goes down again
            let pre_step_pos = bi.get_position(body);
            assert!(bi.get_linear_velocity(body).get_y() > 0.0);
            apply_gravity();
            c.simulate_single_step();
            assert!(bi.get_linear_velocity(body).get_y() < 1.0e-6);
            assert!(bi.get_position(body).get_y() < pre_step_pos.get_y() + 1.0e-6_f32 as Real);
        });
    }
}

// CPP: PhysicsTests::TestPhysicsCollisionPartiallyElastic
#[test]
fn test_physics_collision_partially_elastic() {
    let c = context();
    c.create_floor();
    let initial_pos = RVec3::new(0.0, 10.0, 0.0);
    let (restitution, radius) = (0.9_f32, 2.0_f32);
    let body = add_sphere(&c, initial_pos, radius);
    let bi = c.system.get_body_interface();
    bi.set_restitution(body, restitution);

    // A simple simulation to compare with
    let mut pos = initial_pos;
    let mut vel = Vec3::zero();
    let dt = c.delta_time;
    let slop = c.system.get_physics_settings().penetration_slop;
    for _ in 0..1000 {
        let penetration = radius as Real - pos.get_y();
        if penetration > -slop as Real && vel.get_y() < 0.0 {
            vel *= -restitution;
        } else {
            vel += GRAVITY * dt;
        }
        pos += vel * dt;

        c.simulate_single_step();

        assert_approx!(pos, bi.get_position(body), 1.0e-5);
        assert_approx!(vel, bi.get_linear_velocity(body), 1.0e-5);
    }
}

// CPP: PhysicsTests::TestPhysicsCollisionElasticDynamic
#[test]
fn test_physics_collision_elastic_dynamic() {
    for_each_step(|c| {
        let bi = c.system.get_body_interface();
        let spheres = [(-2.0, 5.0), (2.0, -10.0)].map(|(x, velocity)| {
            let id = add_sphere(&c, RVec3::new(x, 0.0, 0.0), 1.0);
            bi.set_restitution(id, 1.0);
            step(&c, id, |b| b.set_linear_velocity(Vec3::new(velocity, 0.0, 0.0)));
            id
        });

        let time = 1.0;
        c.simulate(time, || {});

        assert_approx!(Vec3::new(-10.0, 0.0, 0.0) + GRAVITY * time, bi.get_linear_velocity(spheres[0]), 1.0e-5);
        assert_approx!(Vec3::new(5.0, 0.0, 0.0) + GRAVITY * time, bi.get_linear_velocity(spheres[1]), 1.0e-5);
    });
}

// CPP: PhysicsTests::TestPhysicsCollisionInelastic
#[test]
fn test_physics_collision_inelastic() {
    for_each_step(|c| {
        let time = 1.0;
        let (body, _, floor_hit_pos) = falling_sphere(&c, 0.0);
        let bi = c.system.get_body_interface();

        c.simulate(time, || {});
        assert_approx!(floor_hit_pos, bi.get_position(body));
        // The collision is not processed yet
        assert_approx!(GRAVITY * time, bi.get_linear_velocity(body), 1.0e-4);

        c.simulate_single_step();
        assert_approx!(Vec3::zero(), bi.get_linear_velocity(body), 1.0e-4);
        assert_approx!(floor_hit_pos, bi.get_position(body), 1.0e-4);

        // We stay on the floor
        c.simulate(time, || {});
        assert_approx!(Vec3::zero(), bi.get_linear_velocity(body), 1.0e-4);
        assert_approx!(floor_hit_pos, bi.get_position(body), 1.0e-4);
    });
}

// CPP: PhysicsTests::TestMinVelocityForRestitution
#[test]
fn test_min_velocity_for_restitution() {
    for i in 0..2 {
        let c = context();
        c.zero_gravity();
        let bi = c.system.get_body_interface();
        let [sphere1, sphere2] = [(-2.0, Vec3::new(0.0, 1.0, 0.0)), (2.0, Vec3::zero())].map(|(y, velocity)| {
            let id = add_sphere(&c, RVec3::new(0.0, y, 0.0), 1.0);
            bi.set_restitution(id, 1.0);
            step(&c, id, |b| b.set_linear_velocity(velocity));
            id
        });

        let mut s = c.system.get_physics_settings();
        let (expected1, expected2) = if i == 0 {
            // Above the speed of the sphere: both move at half speed
            s.min_velocity_for_restitution = 1.01;
            let half = bi.get_linear_velocity(sphere1) * 0.5;
            (half, half)
        } else {
            // Below the speed of the sphere: all velocity goes to sphere 2
            s.min_velocity_for_restitution = 0.99;
            (Vec3::zero(), bi.get_linear_velocity(sphere1))
        };
        c.system.set_physics_settings(s);

        c.simulate(2.5, || {});

        assert_approx!(bi.get_linear_velocity(sphere1), expected1);
        assert_approx!(bi.get_linear_velocity(sphere2), expected2);
    }
}

// CPP: PhysicsTests::TestPhysicsMoveKinematic
#[test]
fn test_physics_move_kinematic() {
    for_each_step(|c| {
        let num_steps = 60;
        let body = add_box(&c, RVec3::zero(), Kinematic, MOVING, Vec3::one());
        let bi = c.system.get_body_interface();

        let mut random = Random::default();
        for _ in 0..10 {
            let old_rotation = bi.get_rotation(body);
            let old_position = bi.get_position(body);

            let position = RVec3::from(Vec3::random(|| random.bits()) * 5.0);
            let rotation = Quat::random(|| random.bits());
            bi.move_kinematic(body, position, rotation, c.delta_time * num_steps as f32);

            for j in 0..num_steps {
                c.simulate_single_step();

                let fraction = (j + 1) as f32 / num_steps as f32;
                let expected_pos = old_position + (position - old_position) * fraction as Real;
                assert_approx!(bi.get_position(body), expected_pos, 1.0e-4);
                check_quat(bi.get_rotation(body), old_rotation.slerp(rotation, fraction), 1.0e-5);
            }

            assert_approx!(bi.get_position(body), position, 1.0e-4);
            check_quat(bi.get_rotation(body), rotation, 1.0e-5);
        }
    });
}

/// A box of 2x2x2 that is `factor` times the penetration slop in the floor, and ends at `final_factor` times the slop.
fn penetration_slop(factor: f32, final_factor: f32) {
    for_each_step(|c| {
        let slop = c.system.get_physics_settings().penetration_slop;
        let initial_pos = RVec3::new(0.0, (1.0 - factor * slop) as Real, 0.0);
        let final_pos = RVec3::new(0.0, (1.0 - final_factor * slop) as Real, 0.0);
        c.create_floor();
        let body = add_box(&c, initial_pos, Dynamic, MOVING, Vec3::one());

        c.simulate(1.0, || {});

        let bi = c.system.get_body_interface();
        assert_approx!(final_pos, bi.get_position(body), 1.0e-5);
        assert_approx!(Vec3::zero(), bi.get_linear_velocity(body));
        assert_approx!(Vec3::zero(), bi.get_angular_velocity(body));
    });
}

// CPP: PhysicsTests::TestPhysicsPenetrationSlop1
#[test]
fn test_physics_penetration_slop1() {
    penetration_slop(1.0, 1.0); // The maximum that is allowed: it does not move
}

// CPP: PhysicsTests::TestPhysicsPenetrationSlop2
#[test]
fn test_physics_penetration_slop2() {
    penetration_slop(2.0, 1.0); // Resolved until the slop
}

// CPP: PhysicsTests::TestPhysicsPenetrationSlop3
#[test]
fn test_physics_penetration_slop3() {
    penetration_slop(0.1, 0.1); // Less than the slop: the velocity is reset
}

/// A floor, no gravity, and a box and a sphere at a multiple of the speculative contact distance above it.
struct Speculative {
    c: PhysicsTestContext,
    listener: Arc<LoggingContactListener>,
    floor: BodyID,
    /// The box and the sphere.
    bodies: [BodyID; 2],
    distance: f32,
    positions: [RVec3; 2],
    velocity: Vec3,
}

impl Speculative {
    /// `speed` is in meters per step, upwards.
    fn new(factor: f32, speed: f32, restitution: f32) -> Self {
        let c = context();
        let floor = c.create_floor();
        c.zero_gravity();
        let listener = listen(&c);
        let distance = factor * c.system.get_physics_settings().speculative_contact_distance;
        let box_pos = RVec3::new(0.0, (1.0 + distance) as Real, 0.0);
        let positions = [box_pos, box_pos + RVec3::new(5.0, 0.0, 0.0)];
        let velocity = Vec3::new(0.0, speed / c.delta_time, 0.0);
        let bodies = [add_box(&c, positions[0], Dynamic, MOVING, Vec3::one()), add_sphere(&c, positions[1], 1.0)];
        for id in bodies {
            step(&c, id, |b| b.set_linear_velocity(velocity));
            if restitution != 0.0 {
                c.system.get_body_interface().set_restitution(id, restitution);
            }
        }
        Self { c, listener, floor, bodies, distance, positions, velocity }
    }

    /// Takes the log and checks that it has these kinds for both bodies.
    fn check_log(&self, kinds: &[EType]) -> usize {
        let log = self.listener.take();
        for &kind in kinds {
            for body in self.bodies {
                assert!(contains(&log, kind, body, self.floor), "{kind:?} of {body:?}: {log:?}");
            }
        }
        log.len()
    }

    /// Position, linear and angular velocity of the box (0) or the sphere (1).
    fn state(&self, i: usize) -> (RVec3, Vec3, Vec3) {
        let bi = self.c.system.get_body_interface();
        let id = self.bodies[i];
        (bi.get_position(id), bi.get_linear_velocity(id), bi.get_angular_velocity(id))
    }
}

// CPP: PhysicsTests::TestPhysicsOutsideOfSpeculativeContactDistance
#[test]
fn test_physics_outside_of_speculative_contact_distance() {
    let s = Speculative::new(1.1, -1.0, 0.0);
    s.c.simulate_single_step();

    // It penetrates the floor now: the collision is not found for a discrete body without a contact before
    assert_eq!(s.listener.take().len(), 0);
    for i in 0..2 {
        assert_approx!(s.state(i).0, s.positions[i] + RVec3::from(s.velocity * s.c.delta_time));
    }

    s.c.simulate_single_step();
    assert_eq!(s.check_log(&[EType::Validate, EType::Add]), 4);
}

// CPP: PhysicsTests::TestPhysicsInsideSpeculativeContactDistanceNoRestitution
#[test]
fn test_physics_inside_speculative_contact_distance_no_restitution() {
    let s = Speculative::new(0.9, -1.0, 0.0);
    s.c.simulate_single_step();
    assert_eq!(s.check_log(&[EType::Validate, EType::Add]), 4);

    // The velocity is reduced to hit the floor in this step
    let expected_velocity = Vec3::new(0.0, -s.distance / s.c.delta_time, 0.0);

    // The box hits with 4 corners, so it is less accurate than the sphere
    let (position, linear, angular) = s.state(0);
    assert_approx!(position, RVec3::new(0.0, 1.0, 0.0), 1.0e-3);
    assert_approx!(linear, expected_velocity, 0.05);
    assert_approx!(angular, Vec3::zero(), 1.0e-2);

    let (position, linear, angular) = s.state(1);
    assert_approx!(position, RVec3::new(5.0, 1.0, 0.0));
    assert_approx!(linear, expected_velocity, 1.0e-4);
    assert_approx!(angular, Vec3::zero(), 1.0e-4);

    s.c.simulate_single_step();
    // 2 persist and maybe 2 validates, if the cache was not used again
    assert!(s.check_log(&[EType::Persist]) >= 2);

    let (position, linear, angular) = s.state(0);
    assert_approx!(position, RVec3::new(0.0, 1.0, 0.0), 1.0e-3);
    assert_approx!(linear, Vec3::zero(), 0.05);
    assert_approx!(angular, Vec3::zero(), 1.0e-2);

    let (position, linear, angular) = s.state(1);
    assert_approx!(position, RVec3::new(5.0, 1.0, 0.0), 1.0e-4);
    assert_approx!(linear, Vec3::zero(), 1.0e-4);
    assert_approx!(angular, Vec3::zero(), 1.0e-4);
}

// CPP: PhysicsTests::TestPhysicsInsideSpeculativeContactDistanceWithRestitution
#[test]
fn test_physics_inside_speculative_contact_distance_with_restitution() {
    let s = Speculative::new(0.9, -1.0, 1.0);
    s.c.simulate_single_step();
    assert_eq!(s.check_log(&[EType::Validate, EType::Add]), 4);

    // It bounced from its initial position
    let back = RVec3::from(s.velocity * s.c.delta_time);
    let (position, linear, angular) = s.state(0);
    assert_approx!(position, s.positions[0] - back, 0.01);
    assert_approx!(linear, -s.velocity, 0.1);
    assert_approx!(angular, Vec3::zero(), 0.02);

    let (position, linear, angular) = s.state(1);
    assert_approx!(position, s.positions[1] - back, 1.0e-5);
    assert_approx!(linear, -s.velocity, 2.0e-4);
    assert_approx!(angular, Vec3::zero(), 2.0e-4);

    s.c.simulate_single_step();
    assert_eq!(s.check_log(&[EType::Remove]), 2);
}

// CPP: PhysicsTests::TestPhysicsInsideSpeculativeContactDistanceNoHit
#[test]
fn test_physics_inside_speculative_contact_distance_no_hit() {
    let c = context();
    let floor = c.create_floor();
    let bi = c.system.get_body_interface();
    bi.set_restitution(floor, 1.0);
    c.zero_gravity();

    // Our velocity is lower than the default minimum for restitution
    let mut settings = c.system.get_physics_settings();
    settings.min_velocity_for_restitution = 0.0;
    c.system.set_physics_settings(settings);
    let listener = listen(&c);

    let distance = 0.9 * c.system.get_physics_settings().speculative_contact_distance;
    // Too slow to touch the floor in 1 step
    let velocity = Vec3::new(0.0, -0.9 * distance / c.delta_time, 0.0);
    let sphere = add_sphere(&c, RVec3::new(0.0, (1.0 + distance) as Real, 0.0), 1.0);
    step(&c, sphere, |b| b.set_linear_velocity(velocity));
    bi.set_restitution(sphere, 1.0);
    step(&c, sphere, |b| b.set_linear_damping(0.0));

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, sphere, floor));
    assert!(contains(&log, EType::Add, sphere, floor));

    // The speculative contact was not an actual contact
    assert_eq!(bi.get_linear_velocity(sphere), velocity);

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, sphere, floor));
    assert!(contains(&log, EType::Persist, sphere, floor));

    assert_approx!(-bi.get_linear_velocity(sphere), velocity);
}

// CPP: PhysicsTests::TestPhysicsInsideSpeculativeContactDistanceSensor
#[test]
fn test_physics_inside_speculative_contact_distance_sensor() {
    let c = context();
    let floor = c.create_floor();
    c.zero_gravity();
    let listener = listen(&c);
    let bi = c.system.get_body_interface();

    let radius = 1.0;
    let distance = 0.9 * c.system.get_physics_settings().speculative_contact_distance;
    let initial_pos = RVec3::new(5.0, (radius + distance) as Real, 0.0);
    let velocity = Vec3::new(0.0, -1.0 / c.delta_time, 0.0);
    let sphere = add_sphere(&c, initial_pos, radius);
    bi.set_is_sensor(sphere, true);
    step(&c, sphere, |b| b.set_linear_velocity(velocity));

    c.simulate_single_step();
    // A sensor makes no speculative contacts
    assert_eq!(listener.take().len(), 0);

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, sphere, floor));
    assert!(contains(&log, EType::Add, sphere, floor));

    assert_approx!(bi.get_position(sphere), initial_pos + RVec3::from(velocity * (2.0 * c.delta_time)));
    assert_approx!(bi.get_linear_velocity(sphere), velocity);
    assert_approx!(bi.get_angular_velocity(sphere), Vec3::zero());
}

// CPP: PhysicsTests::TestPhysicsInsideSpeculativeContactDistanceMovingAway
#[test]
fn test_physics_inside_speculative_contact_distance_moving_away() {
    let s = Speculative::new(0.9, 1.0, 1.0);
    s.c.simulate_single_step();

    // Contacts that never happened: the price of speculative contacts
    assert_eq!(s.check_log(&[EType::Validate, EType::Add]), 4);
    for i in 0..2 {
        let (position, linear, angular) = s.state(i);
        assert_approx!(position, s.positions[i] + RVec3::from(s.velocity * s.c.delta_time));
        assert_approx!(linear, s.velocity);
        assert_approx!(angular, Vec3::zero());
    }

    s.c.simulate_single_step();
    assert_eq!(s.check_log(&[EType::Remove]), 2);
}

// CPP: PhysicsTests::TestPhysicsActivationDeactivation
#[test]
fn test_physics_activation_deactivation() {
    for_each_step(|c| {
        let slop = c.system.get_physics_settings().penetration_slop;
        let activation = Arc::new(ActivationLog::default());
        c.system.set_body_activation_listener(Some(activation.clone()));
        let bi = c.system.get_body_interface();

        let new_box = |position, motion, layer, half_extent, active| {
            c.create_box(position, Quat::identity(), motion, DISCRETE, layer, half_extent, active)
        };
        let floor_pos = RVec3::new(0.0, -1.0, 0.0);
        let floor = new_box(floor_pos, Static, layers::NON_MOVING, Vec3::new(100.0, 1.0, 100.0), Activate);
        assert!(!bi.is_active(floor));

        let start = RVec3::new(0.0, 5.0, 0.0);
        let body = new_box(start, Dynamic, MOVING, Vec3::replicate(0.5), DontActivate);
        assert!(!bi.is_active(body));
        assert_eq!(activation.take(), []);

        // It does not activate by itself
        c.simulate(1.0, || {});
        assert_eq!(bi.get_position(body), start);
        assert!(!bi.is_active(body));
        assert_eq!(activation.take(), []);

        bi.activate_body(body);
        assert!(bi.is_active(body));
        assert!(bi.get_linear_velocity(body).is_near_zero(1.0e-12));
        assert_eq!(activation.take(), [(true, body)]);

        c.simulate_single_step();
        assert!(bi.is_active(body));
        assert_eq!(activation.take(), []);
        assert!(!bi.get_linear_velocity(body).is_near_zero(1.0e-12));

        // It settles on the floor and goes to sleep
        c.simulate(5.0, || {});
        assert_approx!(bi.get_position(body), RVec3::new(0.0, 0.5, 0.0), 1.1 * slop);
        assert_approx!(bi.get_linear_velocity(body), Vec3::zero());
        assert_approx!(bi.get_angular_velocity(body), Vec3::zero());
        assert!(!bi.is_active(body));
        assert_eq!(activation.take(), [(false, body)]);
    });
}

// CPP: PhysicsTests::TestPhysicsActivateDuringStep
#[test]
fn test_physics_activate_during_step() {
    // A row of penetrating boxes all activate and collide in 1 step, so that nothing tunnels through them. Some
    // algorithms rely on the body index, so also create them in reverse
    for reverse in [false, true] {
        let c = context();
        let slop = c.system.get_physics_settings().penetration_slop;
        let count = 10;
        let extent = 0.5_f32;
        let bi = c.system.get_body_interface();
        let activation = Arc::new(ActivationLog::default());
        c.system.set_body_activation_listener(Some(activation.clone()));
        let listener = listen(&c);

        let x = |i: usize| (i as f32 * (2.0 * extent - slop)) as Real;
        let new_box = |i| {
            let (position, rotation) = (RVec3::new(x(i), 0.0, 0.0), Quat::identity());
            let half_extent = Vec3::replicate(extent);
            c.create_box(position, rotation, Dynamic, DISCRETE, MOVING, half_extent, DontActivate)
        };
        let ids: Vec<BodyID> = if reverse {
            let mut ids: Vec<BodyID> = (0..count).rev().map(new_box).collect();
            ids.reverse();
            ids
        } else {
            (0..count).map(new_box).collect()
        };

        assert_eq!(activation.take(), []);
        assert_eq!(listener.take().len(), 0);
        for &id in &ids {
            assert!(!bi.is_active(id));
        }

        // Fast enough to tunnel through the second box in a single step
        bi.set_linear_velocity(ids[0], Vec3::new(500.0, 0.0, 0.0));
        assert_eq!(listener.take().len(), 0);
        assert!(bi.is_active(ids[0]));
        assert_eq!(activation.take(), [(true, ids[0])]);
        for &id in &ids[1..] {
            assert!(!bi.is_active(id));
        }

        c.simulate_single_step();

        let activated = activation.take();
        let log = listener.take();
        assert_eq!(activated.len(), count - 1);
        assert_eq!(log.len(), 2 * (count - 1));
        for (i, &id) in ids.iter().enumerate() {
            assert!(bi.is_active(id));
            assert!(bi.get_position(id).get_x() > x(i));
        }
        for pair in ids.windows(2) {
            let (id1, id2) = (pair[0], pair[1]);
            assert!(activated.contains(&(true, id2)));
            let find = |kind| log.iter().position(|e| contains(std::slice::from_ref(e), kind, id1, id2));
            let validate = find(EType::Validate).expect("a validate");
            let add = find(EType::Add).expect("an add");
            assert!(add > validate);
            assert!(bi.get_position(id1).get_x() < bi.get_position(id2).get_x());
        }
    }
}

// CPP: PhysicsTests::TestPhysicsBroadPhaseLayers
#[test]
fn test_physics_broad_phase_layers() {
    use broad_phase_layers as bp;
    use layers::{HQ_DEBRIS as HQ, LQ_DEBRIS as LQ};

    let c = context();
    let bi = c.system.get_body_interface();
    let mut settings = c.system.get_physics_settings();
    settings.penetration_slop = 0.0;
    c.system.set_physics_settings(settings);
    c.create_floor();

    // moving1, moving2, hq_debris1, hq_debris2, lq_debris1, lq_debris2
    let mut y = 0.0;
    let ids = [MOVING, MOVING, HQ, HQ, LQ, LQ].map(|layer| {
        y += 1.0;
        add_box(&c, RVec3::new(0.0, y, 0.0), Dynamic, layer, Vec3::replicate(0.5))
    });

    let check_layers = |object: [ObjectLayer; 6], broad: [BroadPhaseLayer; 6]| {
        for i in 0..6 {
            assert_eq!(read(&c, ids[i], |b| (b.get_object_layer(), b.get_broad_phase_layer())), (object[i], broad[i]));
        }
    };
    // Simulates until everything sleeps, then checks the heights
    let fall = |heights: [Real; 6]| {
        c.simulate(5.0, || {});
        for id in ids {
            assert!(!bi.is_active(id));
        }
        for (id, height) in ids.into_iter().zip(heights) {
            assert_approx!(bi.get_position(id), RVec3::new(0.0, height, 0.0), 0.02);
        }
    };
    let change = |first: usize, layer| {
        for &id in &ids[first..first + 2] {
            bi.set_object_layer(id, layer).unwrap();
        }
        for &id in &ids[first..first + 2] {
            bi.activate_body(id);
        }
    };

    let (m, l) = (bp::MOVING, bp::LQ_DEBRIS);
    check_layers([MOVING, MOVING, HQ, HQ, LQ, LQ], [m, m, m, m, l, l]);
    // HQ debris stacks on the moving boxes but not on each other, LQ debris falls through all but the floor
    fall([0.5, 1.5, 2.5, 2.5, 0.5, 0.5]);

    change(2, LQ);
    check_layers([MOVING, MOVING, LQ, LQ, LQ, LQ], [m, m, l, l, l, l]);
    fall([0.5, 1.5, 0.5, 0.5, 0.5, 0.5]);

    // The broad phase layer does not change here
    change(0, HQ);
    check_layers([HQ, HQ, LQ, LQ, LQ, LQ], [m, m, l, l, l, l]);
    fall([0.5; 6]);
}

// CPP: PhysicsTests::TestMultiplePhysicsSystems
#[test]
fn test_multiple_physics_systems() {
    let systems = [(RVec3::new(1.0, 2.0, 3.0), 1.0), (RVec3::new(4.0, 5.0, 6.0), 2.0)].map(|(position, speed)| {
        let c = context();
        c.zero_gravity();
        let body = add_box(&c, position, Dynamic, MOVING, Vec3::one());
        (c, body, position, Vec3::new(speed, 0.0, 0.0))
    });
    {
        // Bodies of two systems can be locked at the same time
        let [mut lock1, mut lock2] =
            systems.each_ref().map(|(c, body, ..)| c.system.get_body_lock_interface().write(*body).unwrap());
        assert_eq!(lock1.body().as_ref().get_position(), systems[0].2);
        assert_eq!(lock2.body().as_ref().get_position(), systems[1].2);
        lock1.body().as_step().set_linear_velocity(systems[0].3);
        lock2.body().as_step().set_linear_velocity(systems[1].3);
    }

    let time = 1.0;
    for (c, ..) in &systems {
        c.simulate(time, || {});
    }

    let locks = systems.each_ref().map(|(c, body, ..)| c.system.get_body_lock_interface().read(*body).unwrap());
    for (lock, (.., position, velocity)) in locks.iter().zip(&systems) {
        assert_approx!(lock.body().get_position(), *position + RVec3::from(*velocity * time), 1.0e-5);
    }
}

// CPP: PhysicsTests::TestOutOfBodies
#[test]
fn test_out_of_bodies() {
    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, [1, 4096, 1024]);
    let bi = c.system.get_body_interface();
    let sphere = || {
        let shape = SphereShape::new(1.0, None).unwrap();
        BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), Static, layers::NON_MOVING)
    };
    let b1 = bi.create_body(&sphere()).unwrap();
    assert!(bi.create_body(&sphere()).is_err());
    bi.destroy_body(b1);
    let b2 = bi.create_body(&sphere()).unwrap();
    bi.destroy_body(b2);
}

// CPP: PhysicsTests::TestOutOfContactConstraints
#[test]
fn test_out_of_contact_constraints() {
    // Space for 8 constraints
    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, [1024, 4096, 8]);
    c.create_floor();
    let new_box = |x: Real| add_box(&c, RVec3::new(x, 0.9, 0.0), Dynamic, MOVING, Vec3::one());

    for i in 0..8 {
        new_box(3.0 * i as Real);
    }
    assert_eq!(c.simulate_single_step(), EPhysicsUpdateError::NONE);

    // One more box is an error. C++ also expects an assert here
    new_box(24.0);
    let errors = c.simulate_single_step();
    assert_ne!(errors.0 & EPhysicsUpdateError::CONTACT_CONSTRAINTS_FULL.0, 0);
}

// CPP: PhysicsTests::TestFriction
#[test]
fn test_friction() {
    let (friction_floor, friction_box) = (0.9_f32, 0.8_f32);
    let combined_friction = (friction_floor * friction_box).sqrt();

    for angle in (0..12).map(|i| i as f32 * 30.0) {
        let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, [1024, 4096, 8]);
        let bi = c.system.get_body_interface();
        let floor = c.create_floor();
        bi.set_friction(floor, friction_floor);

        // A box that slides over the floor and starts a bit inside it
        let shape = BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap();
        let start = RVec3::new(0.0, 0.999, 0.0);
        let mut settings = BodyCreationSettings::new(shape, start, Quat::identity(), Dynamic, MOVING);
        settings.friction = friction_box;
        settings.linear_damping = 0.0;
        let radians = degrees_to_radians(angle);
        settings.linear_velocity = Vec3::new(sin(radians), 0.0, cos(radians)) * 20.0;
        let body = c.create_body(&settings, Activate);

        // The friction force is the normal force times the friction coefficient
        let friction_acceleration = combined_friction * c.system.get_gravity().length();

        let mut velocity = settings.linear_velocity;
        let mut position = settings.position;
        for _ in 0..60 {
            c.simulate_single_step();
            velocity -= velocity.normalized() * friction_acceleration * c.delta_time;
            position += velocity * c.delta_time;
        }

        assert_approx!(bi.get_center_of_mass_position(body), position, 1.0e-2);
        check_quat(bi.get_rotation(body), settings.rotation, 1.0e-2);
        assert_approx!(bi.get_linear_velocity(body), velocity, 2.0e-2);
        assert_approx!(bi.get_angular_velocity(body), Vec3::zero(), 1.0e-2);
    }
}

// CPP: PhysicsTests::TestAngularFriction
#[test]
fn test_angular_friction() {
    let (friction_floor, friction_box) = (0.2_f32, 0.3_f32);
    let combined_friction = (friction_floor * friction_box).sqrt();

    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, [1024, 4096, 8]);
    let bi = c.system.get_body_interface();
    let floor = c.create_floor();
    bi.set_friction(floor, friction_floor);

    // A box that rotates on the floor and starts a bit inside it
    let shape = BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let start = RVec3::new(10.0, 0.999, 10.0);
    let mut settings = BodyCreationSettings::new(shape, start, Quat::identity(), Dynamic, MOVING);
    settings.friction = friction_box;
    settings.angular_damping = 0.0;
    settings.angular_velocity = Vec3::new(0.0, 10.0, 0.0);
    let body = c.create_body(&settings, Activate);

    // Friction at each corner of the box
    let contact_force = c.system.get_gravity().length() / read(&c, body, |b| b.get_inverse_mass());
    let torque = combined_friction * 2.0_f32.sqrt() * contact_force;
    let friction_acceleration = Vec3::new(0.0, bi.get_inverse_inertia(body)[(2, 2)] * torque, 0.0);

    let mut angular_velocity = settings.angular_velocity;
    let mut rotation = settings.rotation;
    for _ in 0..60 {
        c.simulate_single_step();
        angular_velocity -= friction_acceleration * c.delta_time;
        let length = angular_velocity.length();
        rotation = (Quat::rotation(angular_velocity / length, length * c.delta_time) * rotation).normalized();
    }

    assert!(angular_velocity.get_y() >= 0.0); // Not reversed yet
    assert!(angular_velocity.get_y() < 5.0);

    assert_approx!(bi.get_center_of_mass_position(body), start, 1.0e-4);
    check_quat(bi.get_rotation(body), rotation, 2.0e-3);
    assert_approx!(bi.get_linear_velocity(body), Vec3::zero(), 4.0e-4);
    assert_approx!(bi.get_angular_velocity(body), angular_velocity, 5.0e-3);
}

// CPP: PhysicsTests::TestFrictionVsSpeculativeContactPoint
#[test]
fn test_friction_vs_speculative_contact_point() {
    // The speculative contacts of a bouncing ball must not apply friction outside the shape
    let c = context();
    let bi = c.system.get_body_interface();
    let floor = c.create_floor();
    bi.set_restitution(floor, 0.8);
    bi.set_friction(floor, 0.5);

    let (radius, v0) = (0.1_f32, 2.0_f32);
    let shape = SphereShape::new(radius, None).unwrap();
    let position = RVec3::new(0.0, radius as Real, 1.0);
    let mut bcs = BodyCreationSettings::new(shape, position, Quat::identity(), Dynamic, MOVING);
    bcs.restitution = 0.8;
    bcs.friction = 0.5;
    bcs.linear_velocity = Vec3::new(v0, 0.0, 0.0);
    bcs.linear_damping = 0.0;
    bcs.angular_damping = 0.0;
    let id1 = c.create_body(&bcs, Activate); // Rolls
    bcs.position = RVec3::new(0.0, 1.35_f32 as Real, -1.0);
    let id2 = c.create_body(&bcs, Activate); // Bounces and then rolls

    c.simulate(5.0, || {});

    // Rolling without slipping (w1 = v1 / r) with I = 2 / 5 m r^2 gives v1 = 5 / 7 v0
    let v1 = (5.0 / 7.0) * v0;
    let w1 = v1 / radius;
    for id in [id1, id2] {
        let (v, w) = bi.get_linear_and_angular_velocity(id);
        assert_approx!(v, Vec3::new(v1, 0.0, 0.0), 2.0e-4 * v1);
        assert_approx!(w, Vec3::new(0.0, 0.0, -w1), 2.0e-4 * w1);
    }
}

// CPP: PhysicsTests::TestAllowedDOFs
#[test]
fn test_allowed_dofs() {
    for allowed_dofs in 1..=0b111111_u8 {
        let c = context();
        c.zero_gravity();
        let bi = c.system.get_body_interface();

        let initial_position = RVec3::new(1.0, 2.0, 3.0);
        let axis = Vec3::replicate((1.0_f32 / 3.0).sqrt());
        let initial_rotation = Quat::rotation(axis, degrees_to_radians(20.0));
        let shape: Shape = BoxShape::new(Vec3::new(0.3, 0.5, 0.7), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
        let mp = shape.get_mass_properties();
        let mut settings = BodyCreationSettings::new(shape, initial_position, initial_rotation, Dynamic, MOVING);
        settings.linear_damping = 0.0;
        settings.angular_damping = 0.0;
        settings.allowed_dofs = EAllowedDOFs(allowed_dofs);
        let body = c.create_body(&settings, Activate);

        let force = Vec3::new(100000.0, 110000.0, 120000.0);
        let torque = Vec3::new(13000.0, 14000.0, 15000.0);
        step(&c, body, |b| b.add_force(force));
        step(&c, body, |b| b.add_torque(torque));

        c.simulate_single_step();

        // Cancel the components that the allowed DOFs do not allow
        let (mut linear_lock, mut angular_lock) = (Vec3::one(), Vec3::one());
        for axis in 0..3 {
            if allowed_dofs & (1 << axis) == 0 {
                linear_lock.set_component(axis, 0.0);
            }
            if allowed_dofs & (0b1000 << axis) == 0 {
                angular_lock.set_component(axis, 0.0);
            }
        }

        let linear = linear_lock * (force / mp.mass * c.delta_time);
        assert!(linear_lock == Vec3::zero() || linear.length() > 1.0); // The force is high enough
        assert_approx!(bi.get_linear_velocity(body), linear);
        assert_approx!(bi.get_position(body), initial_position + RVec3::from(linear * c.delta_time));

        let rotation = Mat44::rotation(initial_rotation);
        let inverse_rotation = Mat44::rotation(initial_rotation.conjugated());
        let inv_inertia = rotation * mp.inertia.inversed_3x3() * inverse_rotation;
        // Clear row and column of the locked axes
        let inv_inertia = Mat44::scale(angular_lock) * inv_inertia * Mat44::scale(angular_lock);
        let angular = inv_inertia * torque * c.delta_time;
        assert!(angular_lock == Vec3::zero() || angular.length() > 1.0); // The torque is high enough
        assert_approx!(bi.get_angular_velocity(body), angular);
        let length = angular.length();
        let expected_rotation = if length > 0.0 {
            Quat::rotation(angular / length, length * c.delta_time) * initial_rotation
        } else {
            initial_rotation
        };
        check_quat(bi.get_rotation(body), expected_rotation, 1.0e-6);
    }
}

// CPP: PhysicsTests::TestAllowedDOFsVsCollision
#[test]
fn test_allowed_dofs_vs_collision() {
    let c = context();
    let bi = c.system.get_body_interface();
    let floor = c.create_floor();
    bi.set_friction(floor, 1.0);
    let listener = listen(&c);

    // A box in the floor that can only rotate around Y
    let initial_position = RVec3::new(0.0, 0.99_f32 as Real, 0.0);
    let shape = BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let mut settings = BodyCreationSettings::new(shape, initial_position, Quat::identity(), Dynamic, MOVING);
    settings.allowed_dofs = EAllowedDOFs::ROTATION_Y;
    settings.angular_damping = 0.0;
    settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    settings.mass_properties_override.mass = 1.0;
    settings.friction = 1.0; // A processed collision would slow the rotation down
    let body = c.create_body(&settings, Activate);

    let torque = Vec3::new(0.0, 100.0, 0.0);
    step(&c, body, |b| b.add_torque(torque));

    // The effective mass of the contact is infinite, so the contact must be ignored
    c.simulate_single_step();

    assert!(contains(&listener.take(), EType::Add, floor, body));
    let expected = torque * c.delta_time * bi.get_inverse_inertia(body)[(1, 1)];
    assert_approx!(bi.get_angular_velocity(body), expected);
    assert_eq!(bi.get_linear_velocity(body), Vec3::zero());
    assert_eq!(bi.get_position(body), initial_position);
}

// CPP: PhysicsTests::TestAllowedDOFsVsSmallRotation
#[test]
fn test_allowed_dofs_vs_small_rotation() {
    let c = context();
    let bi = c.system.get_body_interface();
    let floor = c.create_floor();
    bi.set_friction(floor, 1.0);

    let slop = c.system.get_physics_settings().penetration_slop;
    let initial_pos = RVec3::new(0.0, 0.5 - slop as Real, 0.0);

    // A tiny rotation around the frozen X axis makes a denormal effective mass, whose inverse is infinite
    let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let rotation = Quat::new(1.0e-20, 0.0, 0.0, 1.0);
    let mut bcs = BodyCreationSettings::new(shape, initial_pos, rotation, Dynamic, MOVING);
    bcs.allowed_dofs = EAllowedDOFs::PLANE_2D;
    bcs.linear_velocity = Vec3::new(0.0, -1.0, 0.0);
    bcs.friction = 1.0;
    let id = c.create_body(&bcs, Activate);

    c.simulate_single_step();

    assert_approx!(bi.get_position(id), initial_pos, 1.0e-5);
    assert_approx!(bi.get_linear_velocity(id), Vec3::zero(), 1.0e-3);
}

struct IgnoreBodies(Vec<BodyID>);

impl StateRecorderFilter for IgnoreBodies {
    fn should_save_body(&self, body: BodyRef) -> bool {
        !self.0.contains(&body.get_id())
    }

    fn should_save_contact(&self, body1: BodyID, body2: BodyID) -> bool {
        !self.0.contains(&body1) && !self.0.contains(&body2)
    }
}

// CPP: PhysicsTests::TestSelectiveStateSaveAndRestore
#[test]
fn test_selective_state_save_and_restore() {
    for mode in 0..2 {
        let c = context();
        let system = &c.system;
        let bi = system.get_body_interface();
        let gravity = system.get_gravity();
        let upside_down_gravity = -gravity;
        let ground = c.create_floor();

        // Two sets of bodies that each overlap: box1, sphere1, box2, sphere2
        let [box1, sphere1, box2, sphere2] =
            [(0.0, true), (0.0, false), (5.0, true), (5.0, false)].map(|(x, is_box)| {
                if is_box {
                    add_box(&c, RVec3::new(x, 1.0, 0.0), Dynamic, MOVING, Vec3::one())
                } else {
                    add_sphere(&c, RVec3::new(x, 1.0, 0.1_f32 as Real), 1.0)
                }
            });
        let ids = [box1, sphere1, box2, sphere2];
        let transforms = || ids.map(|id| bi.get_world_transform(id));
        let active = || ids.map(|id| bi.is_active(id));

        // For the final test
        let mut absolute_initial_state = StateRecorder::default();
        system.save_state(&mut absolute_initial_state, EStateRecorderState::ALL, None).unwrap();

        let mut state_to_save = EStateRecorderState::ALL;
        let mut filter = IgnoreBodies(Vec::new());
        if mode == 1 {
            state_to_save = EStateRecorderState(EStateRecorderState::ALL.0 ^ EStateRecorderState::GLOBAL.0);
            filter.0.extend([ground, box2, sphere2]);
        }
        let save = || {
            let mut state = StateRecorder::default();
            system.save_state(&mut state, state_to_save, Some(&filter)).unwrap();
            state
        };

        let initial = transforms();
        let mut initial_state = save();

        c.simulate(2.0, || {});

        // The bodies have moved and come to rest
        let intermediate = transforms();
        for i in 0..4 {
            assert!(intermediate[i] != initial[i]);
        }
        assert_eq!(active(), [false; 4]);
        let intermediate_state = save();

        system.set_gravity(upside_down_gravity);
        system.restore_state(&mut initial_state, None).unwrap();

        assert!(transforms()[..2] == initial[..2]);
        assert_eq!(active()[..2], [true; 2]);
        if mode == 0 {
            assert_eq!(system.get_gravity(), gravity);
            assert!(transforms()[2..] == initial[2..]);
            assert_eq!(active()[2..], [true; 2]);
        } else {
            assert_eq!(system.get_gravity(), upside_down_gravity);
            system.set_gravity(gravity);
            // The second set is not restored
            assert!(transforms()[2..] == intermediate[2..]);
            assert_eq!(active()[2..], [false; 2]);
            // Activate the second set again
            bi.set_linear_velocity(box2, Vec3::new(0.0, 0.0, 0.1));
            bi.set_linear_velocity(sphere2, Vec3::new(0.0, 0.0, 0.1));
        }

        c.simulate(2.0, || {});

        // The first set is back at the same positions
        assert!(transforms()[..2] == intermediate[..2]);
        assert_eq!(active()[..2], [false; 2]);
        if mode == 0 {
            assert!(transforms()[2..] == intermediate[2..]);
            assert_eq!(active()[2..], [false; 2]);
        } else {
            // The second set has moved on, the sphere keeps rolling
            assert!(transforms()[2] != intermediate[2]);
            assert!(transforms()[3] != intermediate[3]);
            assert_eq!(active()[2..], [false, true]);
        }

        assert!(save().is_equal(&intermediate_state));

        system.restore_state(&mut absolute_initial_state, None).unwrap();
        assert!(transforms() == initial);
        assert_eq!(active(), [true; 4]);

        let mut single_body = StateRecorder::default();
        system.save_body_state(box2, &mut single_body).unwrap();

        c.simulate(2.0, || {});
        assert!(transforms() == intermediate);
        assert_eq!(active(), [false; 4]);

        system.restore_body_state(box2, &mut single_body).unwrap();
        assert!(transforms() == [intermediate[0], intermediate[1], initial[2], intermediate[3]]);
        assert_eq!(active(), [false, false, true, false]);
    }
}

/// Saves the given bodies and their contacts, and counts them.
struct CountingFilter<'a> {
    stored: &'a [BodyID],
    bodies: AtomicUsize,
    contacts: AtomicUsize,
}

impl StateRecorderFilter for CountingFilter<'_> {
    fn should_save_body(&self, body: BodyRef) -> bool {
        let save = self.stored.contains(&body.get_id());
        self.bodies.fetch_add(save.into(), Ordering::Relaxed);
        save
    }

    fn should_save_contact(&self, body1: BodyID, body2: BodyID) -> bool {
        let save = self.stored.contains(&body1) || self.stored.contains(&body2);
        self.contacts.fetch_add(save.into(), Ordering::Relaxed);
        save
    }
}

// CPP: PhysicsTests::TestMultiPartRestoreState
#[test]
fn test_multi_part_restore_state() {
    let c = context();
    let system = &c.system;
    c.create_floor();

    let spheres = |count: u8, x: Real, layer| -> Vec<BodyID> {
        (0..count)
            .map(|i| {
                let i = f32::from(i);
                let position = RVec3::new(x, (2.0 + 2.0 * i) as Real, (0.01 * i) as Real);
                c.create_sphere(position, 1.0, Dynamic, DISCRETE, layer, Activate)
            })
            .collect()
    };
    let moving1 = spheres(10, 0.0, MOVING);
    // They overlap with the first set but do not collide with it, so that the sets are disjoint
    let moving2 = spheres(12, 1.0, MOVING2);

    c.simulate(2.0, || {});

    let save = |state, filter: Option<&dyn StateRecorderFilter>| {
        let mut recorder = StateRecorder::default();
        system.save_state(&mut recorder, state, filter).unwrap();
        recorder
    };
    let initial_state = save(EStateRecorderState::ALL, None);

    let save_set = |stored: &[BodyID], state| {
        let filter = CountingFilter { stored, bodies: AtomicUsize::new(0), contacts: AtomicUsize::new(0) };
        let recorder = save(state, Some(&filter));
        assert_eq!(filter.bodies.into_inner(), stored.len());
        // Many bodies are in contact, else the restoring of contacts is not tested
        assert!(filter.contacts.into_inner() > stored.len() / 2);
        assert!(recorder.get_data().len() < initial_state.get_data().len());
        recorder
    };
    let mut state1 = save_set(&moving1, EStateRecorderState::ALL);
    let bodies_and_contacts = EStateRecorderState(EStateRecorderState::BODIES.0 | EStateRecorderState::CONTACTS.0);
    let mut state2 = save_set(&moving2, bodies_and_contacts);

    c.simulate(2.0, || {});
    let final_state = save(EStateRecorderState::ALL, None);

    state1.is_last_part = false;
    system.restore_state(&mut state1, None).unwrap();
    system.restore_state(&mut state2, None).unwrap();

    assert!(initial_state.is_equal(&save(EStateRecorderState::ALL, None)));
    c.simulate(2.0, || {});
    assert!(final_state.is_equal(&save(EStateRecorderState::ALL, None)));
}

// CPP: PhysicsTests::TestOptimizeBroadPhase
#[test]
fn test_optimize_broad_phase() {
    let max_bodies = 128;
    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, [max_bodies, 4096, 1024]);
    let bi = c.system.get_body_interface();

    let shape = SphereShape::new(1.0, None).unwrap();
    let bcs = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), Static, MOVING);
    let mut bodies: Vec<BodyID> = (0..max_bodies).map(|_| bi.create_body(&bcs).unwrap()).collect();

    for _ in 0..10 {
        let add_state = bi.add_bodies_prepare(&mut bodies).unwrap();
        for &id in &bodies {
            assert!(!bi.is_added(id));
        }
        bi.add_bodies_finalize(&mut bodies, add_state, DontActivate).unwrap();
        for &id in &bodies {
            assert!(bi.is_added(id));
        }

        bi.remove_bodies(&mut bodies);
        for &id in &bodies {
            assert!(!bi.is_added(id));
        }

        // Recycles quad tree nodes
        c.system.optimize_broad_phase().unwrap();
    }
}

// CPP: PhysicsTests::TestContactsVsSimulationIslands
#[test]
fn test_contacts_vs_simulation_islands() {
    let inactive = Body::INACTIVE_INDEX;
    let motion_types = [Static, Kinematic, Dynamic];
    for m1 in motion_types {
        for m2 in motion_types {
            for m3 in motion_types {
                // 3 boxes that touch each other
                let c = context();
                let ids = [(0.0_f32, m1), (1.99, m2), (3.98, m3)]
                    .map(|(x, m)| add_box(&c, RVec3::new(x as Real, 0.0, 0.0), m, MOVING, Vec3::one()));
                c.simulate_single_step();

                let island = ids
                    .map(|id| read(&c, id, |b| if b.is_static() { inactive } else { b.get_island_index_internal() }));

                // The first and the third box, each against the middle one
                for (m, end, other) in [(m1, 0, 2), (m3, 2, 0)] {
                    if m == Dynamic && m2 == Dynamic {
                        assert_ne!(island[end], inactive);
                        assert_eq!(island[end], island[1]);
                    } else if m == Dynamic || m == Kinematic {
                        assert_ne!(island[end], inactive);
                        assert_ne!(island[end], island[1]);
                        assert_ne!(island[end], island[other]);
                    } else {
                        assert_eq!(island[end], inactive);
                    }
                }
            }
        }
    }
}

// CPP: PhysicsTests::TestApplyBodyCreationSettings
#[test]
fn test_apply_body_creation_settings() {
    let c = context();
    let listener = listen(&c);
    let bi = c.system.get_body_interface();
    let floor = c.create_floor();
    let body = add_box(&c, RVec3::new(0.0, 0.99, 0.0), Dynamic, MOVING, Vec3::one());
    c.simulate_single_step();

    let none = SubShapeID::default();
    let check_contact = |kind| assert!(contains_sub(&listener.take(), kind, (floor, none), (body, none)));
    check_contact(EType::Add);

    bi.deactivate_body(body);
    bi.remove_body(body);
    // Removals of contacts are processed in the next step
    assert_eq!(listener.take().len(), 0);

    // Non default values for everything
    let shape = SphereShape::new(1.0, None).unwrap();
    let position = RVec3::new(1.0, 0.99, 0.0);
    let rotation = Quat::rotation(Vec3::axis_x(), 0.1);
    let mut bcs = BodyCreationSettings::new(shape, position, rotation, Kinematic, MOVING);
    bcs.object_layer = MOVING2;
    bcs.collision_group =
        CollisionGroup { group_filter: Some(Arc::new(GroupFilterTable::new(10))), group_id: 1, sub_group_id: 2 };
    bcs.linear_velocity = Vec3::new(-0.1, -0.2, -0.3);
    bcs.angular_velocity = Vec3::new(0.1, 0.2, 0.3);
    bcs.user_data = 1234;
    bcs.allow_dynamic_or_kinematic = true;
    bcs.is_sensor = true;
    bcs.collide_kinematic_vs_non_dynamic = true;
    bcs.use_manifold_reduction = false;
    bcs.apply_gyroscopic_force = true;
    bcs.motion_quality = EMotionQuality::LinearCast;
    bcs.enhanced_internal_edge_removal = true;
    bcs.allow_sleeping = false;
    bcs.friction = 0.3;
    bcs.restitution = 0.4;
    bcs.linear_damping = 0.01;
    bcs.angular_damping = 0.02;
    bcs.max_linear_velocity = 100.0;
    bcs.max_angular_velocity = std::f32::consts::PI * 60.0;
    bcs.gravity_factor = 0.5;
    bcs.num_velocity_steps_override = 1;
    bcs.num_position_steps_override = 3;
    bcs.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    bcs.mass_properties_override.mass = 4.0;
    bcs.mass_properties_override.inertia = Mat44::scale(Vec3::replicate(8.0));
    let layer_interface = c.system.get_broad_phase_layer_interface();
    let mut lock = c.system.get_body_lock_interface().write(body).unwrap();
    lock.body().apply_body_creation_settings(&bcs, &**layer_interface).unwrap();
    drop(lock);

    assert!(read(&c, body, |b| b.get_body_creation_settings()) == bcs);

    bi.add_body(body, Activate).unwrap();
    c.simulate_single_step();
    // The system does not know that the shape changed: the contact cache is still valid
    check_contact(EType::Persist);

    bi.deactivate_body(body);
    bi.remove_body(body);
    bi.destroy_body(body);
    c.simulate_single_step();
    check_contact(EType::Remove);
}

// CPP: PhysicsTests::TestPhysicsSlowRotation
#[test]
fn test_physics_slow_rotation() {
    let c = context();
    c.zero_gravity();

    // A body turns, however small the rotation of a step is
    let angle_per_step = 5.0e-7_f32;
    let time = 10.0;
    let angular_velocity = Vec3::new(0.0, 0.0, angle_per_step / c.get_step_delta_time());

    let body = add_box(&c, RVec3::zero(), Dynamic, MOVING, Vec3::one());
    step(&c, body, |b| b.set_allow_sleeping(false));
    step(&c, body, |b| b.set_angular_damping(0.0));
    step(&c, body, |b| b.set_angular_velocity(angular_velocity));

    c.simulate(time, || {});

    let expected = c.predict_orientation(Quat::identity(), angular_velocity, Vec3::zero(), time);
    assert!(expected.get_z() > 1.0e-4);
    assert_approx!(c.system.get_body_interface().get_rotation(body).get_z(), expected.get_z(), 1.0e-7);
}
