// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Mat44, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

// CPP: ContactListenerTests::TestInfiniteMassOverride
#[test]
fn test_infinite_mass_override() {
    /// Gives a body infinite mass.
    #[derive(Default)]
    struct ContactListenerImpl(Mutex<BodyID>);

    impl ContactListener for ContactListenerImpl {
        fn on_contact_added(
            &self,
            _: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            _: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            let id = *self.0.lock().unwrap();
            if id == body1.get_id() {
                settings.inv_inertia_scale1 = 0.0;
                settings.inv_mass_scale1 = 0.0;
            } else if id == body2.get_id() {
                settings.inv_inertia_scale2 = 0.0;
                settings.inv_mass_scale2 = 0.0;
            }
        }

        fn on_contact_persisted(
            &self,
            context: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            manifold: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            self.on_contact_added(context, body1, body2, manifold, settings);
        }
    }

    for do_swap in [false, true] {
        for quality in [EMotionQuality::Discrete, EMotionQuality::LinearCast] {
            let c = PhysicsTestContext::new(1.0 / 60.0, 1);
            c.zero_gravity();

            let initial_box_pos = RVec3::new(0.0, 2.0, 0.0);
            let shape = BoxShape::new(Vec3::replicate(2.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
            let (rotation, motion) = (Quat::identity(), EMotionType::Dynamic);
            let mut box_settings = BodyCreationSettings::new(shape, initial_box_pos, rotation, motion, layers::MOVING);
            box_settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            box_settings.mass_properties_override.mass = 1.0;

            let (shape, position) = (SphereShape::new(2.0, None).unwrap(), RVec3::new(30.0, 2.0, 0.0));
            let mut sphere_settings = BodyCreationSettings::new(shape, position, rotation, motion, layers::MOVING);
            sphere_settings.linear_velocity = Vec3::new(-100.0, 0.0, 0.0);
            sphere_settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            sphere_settings.mass_properties_override.mass = 10.0;
            sphere_settings.restitution = 0.1;
            sphere_settings.linear_damping = 0.0;
            sphere_settings.motion_quality = quality;

            // Swapped, the listener gets the bodies in the opposite order
            let (box_id, sphere_id);
            if do_swap {
                sphere_id = c.create_body(&sphere_settings, EActivation::Activate);
                box_id = c.create_body(&box_settings, EActivation::Activate);
            } else {
                box_id = c.create_body(&box_settings, EActivation::Activate);
                sphere_id = c.create_body(&sphere_settings, EActivation::Activate);
            }
            c.system.set_contact_listener(Some(Arc::new(ContactListenerImpl(Mutex::new(box_id)))));

            c.simulate(0.3, || {});

            // The box did not move
            let bi = c.system.get_body_interface();
            assert_eq!(bi.get_position(box_id), initial_box_pos);
            assert_eq!(bi.get_linear_velocity(box_id), Vec3::zero());
            assert_eq!(bi.get_angular_velocity(box_id), Vec3::zero());
            // The sphere bounced off the box
            let expected = -sphere_settings.linear_velocity * sphere_settings.restitution;
            assert_approx!(bi.get_linear_velocity(sphere_id), expected);
        }
    }
}

// CPP: ContactListenerTests::TestContactSolved
#[test]
fn test_contact_solved() {
    #[derive(Default)]
    struct State {
        report_body: BodyID,
        /// The sum over all calls.
        total_linear_impulse: Vec3,
        /// Of the last call.
        solved_manifold: Option<SolvedContactManifold>,
        num_calls: u32,
        /// Of the last contact that was added or persisted.
        num_contact_manifold_points: usize,
    }

    /// Asks for the impulses of the contacts of a body and adds them.
    #[derive(Default)]
    struct ContactListenerImpl(Mutex<State>);

    impl ContactListener for ContactListenerImpl {
        fn on_contact_added(
            &self,
            _: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            manifold: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            let mut state = self.0.lock().unwrap();
            settings.report_contact_solved = [body1.get_id(), body2.get_id()].contains(&state.report_body);
            state.num_contact_manifold_points = manifold.relative_contact_points_on1.len();
        }

        fn on_contact_persisted(
            &self,
            context: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            manifold: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            self.on_contact_added(context, body1, body2, manifold, settings);
        }

        fn on_contact_solved(&self, _: StepContext, body1: BodyRef, body2: BodyRef, m: &SolvedContactManifold) {
            assert!(body1.get_id() < body2.get_id());
            assert!(!m.relative_contact_points.is_empty());
            assert!(m.world_space_normal.is_normalized(1.0e-6));
            assert_approx!(m.world_space_normal.dot(m.friction_impulse), 0.0, 1.0e-5);
            let mut state = self.0.lock().unwrap();
            assert!([body1.get_id(), body2.get_id()].contains(&state.report_body));

            state.num_calls += 1;
            state.solved_manifold = Some(m.clone());

            // The impulse that body 2 received
            let mut normal_impulse = 0.0;
            for p in m.relative_contact_points.iter() {
                assert!(p.get_w() >= 0.0);
                normal_impulse += p.get_w();
            }
            let expected = normal_impulse * m.world_space_normal + m.friction_impulse;
            assert_approx!(m.linear_impulse, expected, 1.0e-4 * m.linear_impulse.length());
            state.total_linear_impulse += m.linear_impulse;
        }
    }

    let (rotation, motion) = (Quat::identity(), EMotionType::Dynamic);

    // A box that rests on the floor: the impulses of an update are its weight times the time, for any number of steps
    for collision_steps in [1, 2] {
        let c = PhysicsTestContext::new(1.0 / 60.0, collision_steps);
        let listener = Arc::new(ContactListenerImpl::default());
        c.system.set_contact_listener(Some(listener.clone()));

        let floor = c.create_floor();
        let [box1, box2] = [0.0, 5.0].map(|x| {
            let (position, quality) = (RVec3::new(x, 1.0, 0.0), EMotionQuality::Discrete);
            c.create_box(position, rotation, motion, quality, layers::MOVING, Vec3::one(), EActivation::Activate)
        });
        for id in [box1, box2] {
            let mut lock = c.system.get_body_lock_interface().write(id).unwrap();
            lock.body().as_step().set_allow_sleeping(false);
        }
        listener.0.lock().unwrap().report_body = box1;
        assert!(floor < box1);

        // Let the boxes settle
        c.simulate(1.0, || {});

        {
            let mut state = listener.0.lock().unwrap();
            state.total_linear_impulse = Vec3::zero();
            state.num_calls = 0;
        }
        c.simulate_single_step();
        let inverse_mass = c.system.get_body_lock_interface().read(box1).unwrap().body().get_inverse_mass();
        let expected_impulse = -c.system.get_gravity().get_y() / inverse_mass * c.delta_time;
        let state = listener.0.lock().unwrap();
        assert_eq!(state.num_calls, collision_steps); // Nothing for box 2
        let m = state.solved_manifold.as_ref().unwrap();
        assert_eq!(m.relative_contact_points.len(), 4); // A face of the box
        assert_eq!(m.relative_contact_points.len(), state.num_contact_manifold_points);
        #[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))]
        let friction_point = Vec3::from(m.friction_point);
        assert_approx!(friction_point, Vec3::zero(), 1.0e-3); // The center of the face
        for &p in m.relative_contact_points.iter() {
            assert_approx!(Vec3::from(p).abs(), Vec3::new(1.0, 0.0, 1.0), 1.0e-3); // The corners
        }
        // The box rests evenly
        assert_approx!(m.angular_impulse2, Vec3::zero(), 1.0e-3 * expected_impulse / collision_steps as f32);
        assert_approx!(m.world_space_normal, Vec3::axis_y(), 1.0e-3); // Body 1 is the floor
        assert_approx!(state.total_linear_impulse, Vec3::new(0.0, expected_impulse, 0.0), 1.0e-4 * expected_impulse);
    }

    // A fast sphere that hits the floor through continuous collision detection: the impulse stops it
    for swapped in [false, true] {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        c.zero_gravity();
        let listener = Arc::new(ContactListenerImpl::default());
        c.system.set_contact_listener(Some(listener.clone()));

        let create_sphere = || {
            let (position, quality) = (RVec3::new(0.0, 1.0, 0.0), EMotionQuality::LinearCast);
            c.create_sphere(position, 0.1, motion, quality, layers::MOVING, EActivation::Activate)
        };
        let (floor, sphere);
        if swapped {
            sphere = create_sphere();
            floor = c.create_floor();
        } else {
            floor = c.create_floor();
            sphere = create_sphere();
        }
        assert_eq!(floor > sphere, swapped);
        // It passes the floor in a single step, and moves sideways for friction
        let initial_velocity = Vec3::new(5.0, -100.0, 0.0);
        c.system.get_body_interface().set_linear_velocity(sphere, initial_velocity);
        listener.0.lock().unwrap().report_body = sphere;

        c.simulate_single_step();
        let lock = c.system.get_body_lock_interface().read(sphere).unwrap();
        let body = lock.body();
        let expected_impulse = 100.0 / body.get_inverse_mass();
        let state = listener.0.lock().unwrap();
        assert_eq!(state.num_calls, 1);
        let m = state.solved_manifold.as_ref().unwrap();
        assert_eq!(m.relative_contact_points.len(), 1);
        #[cfg_attr(not(feature = "double-precision"), expect(clippy::unnecessary_cast))]
        let friction_y = m.friction_point.get_y() as f32;
        assert_approx!(friction_y, 0.0, 1.0e-3); // On the floor
        assert_eq!(Vec3::from(m.relative_contact_points[0]), Vec3::zero());
        let sign = if swapped { -1.0 } else { 1.0 };
        assert_approx!(m.world_space_normal, sign * Vec3::axis_y(), 1.0e-4);
        assert_approx!(m.linear_impulse.get_y(), sign * expected_impulse, 1.0e-4 * expected_impulse);
        assert!(m.friction_impulse.get_x().abs() > 0.0);

        // The impulses explain the change of the velocity, because the floor is static
        let linear_impulse = if swapped { -m.linear_impulse } else { m.linear_impulse };
        let angular_impulse = if swapped { m.angular_impulse1 } else { m.angular_impulse2 };
        let velocity = body.get_linear_velocity();
        assert_approx!(velocity, initial_velocity + body.get_inverse_mass() * linear_impulse, 1.0e-3);
        assert!(body.get_angular_velocity().length() > 0.0);
        let inverse_inertia = body.get_inverse_inertia_for_rotation(Mat44::identity());
        assert_approx!(body.get_angular_velocity(), inverse_inertia.multiply_3x3(angular_impulse), 1.0e-3);
        assert!(velocity.get_y() > -1.0);
    }
}
