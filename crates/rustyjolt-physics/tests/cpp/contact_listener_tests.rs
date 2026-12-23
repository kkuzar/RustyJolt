// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

pub use crate::physics_step_listener_tests::physics_test_context::logging_contact_listener;

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use EActivation::{Activate, DontActivate};
use EMotionType::{Dynamic, Static};
use logging_contact_listener::{EType, LogEntry, LoggingContactListener, contains};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Mutex};

const GRAVITY: Vec3 = Vec3::new(0.0, -9.81, 0.0);
const DISCRETE: EMotionQuality = EMotionQuality::Discrete;

fn real_approx(a: RVec3, b: RVec3, tolerance: f32) {
    assert!((a - b).length() <= tolerance as Real, "{a:?} is not close to {b:?}");
}

/// A contact of the whole floor with the whole sphere, which moves the sphere up.
fn check_ids_and_normal(entry: &LogEntry, floor: BodyID, body: BodyID) -> &ContactManifold {
    // The lowest ID is first
    assert_eq!([entry.body1, entry.body2], [floor, body]);
    let m = entry.manifold.as_ref().unwrap();
    assert_eq!([m.sub_shape_id1, m.sub_shape_id2], [SubShapeID::default(); 2]);
    assert_approx!(m.world_space_normal, Vec3::axis_y());
    assert_eq!([m.relative_contact_points_on1.len(), m.relative_contact_points_on2.len()], [1, 1]);
    m
}

/// The same with the point in the origin.
fn check_contact(entry: &LogEntry, floor: BodyID, body: BodyID, penetration_slop: f32) {
    let m = check_ids_and_normal(entry, floor, body);
    for point in [m.get_world_space_contact_point_on1(0), m.get_world_space_contact_point_on2(0)] {
        assert!(point.is_close(RVec3::zero(), square(penetration_slop) as _));
    }
}

fn check_removed(log: &[LogEntry], floor: BodyID, body: BodyID) {
    let [remove] = log else { panic!("{log:?}") };
    assert_eq!((remove.kind, remove.body1, remove.body2), (EType::Remove, floor, body));
}

/// A sphere that falls on the floor after a second.
struct FallingSphere {
    c: PhysicsTestContext,
    listener: Arc<LoggingContactListener>,
    floor: BodyID,
    body: BodyID,
    floor_hit_pos: RVec3,
    initial_pos: RVec3,
    penetration_slop: f32,
}

const SIMULATION_TIME: f32 = 1.0;

impl FallingSphere {
    fn new(restitution: f32, allow_sleeping: bool) -> Self {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        let distance = c.predict_position(RVec3::zero(), Vec3::zero(), GRAVITY, SIMULATION_TIME);
        // With an epsilon, so that the collision is found for sure. The sphere has a radius of 1.
        let floor_hit_epsilon = 1.0e-4_f32;
        let floor_hit_pos = RVec3::new(0.0, (1.0 - floor_hit_epsilon) as Real, 0.0);
        let initial_pos = floor_hit_pos - distance;
        let penetration_slop = c.system.get_physics_settings().penetration_slop;
        let listener = Arc::new(LoggingContactListener::default());
        c.system.set_contact_listener(Some(listener.clone()));
        let floor = c.create_floor();
        let body = c.create_sphere(initial_pos, 1.0, Dynamic, DISCRETE, layers::MOVING, Activate);
        c.system.get_body_interface().set_restitution(body, restitution);
        let this = Self { c, listener, floor, body, floor_hit_pos, initial_pos, penetration_slop };
        this.set_allow_sleeping(allow_sleeping);
        assert!(floor < body);
        this
    }

    fn set_allow_sleeping(&self, allow: bool) {
        let mut lock = self.c.system.get_body_lock_interface().write(self.body).unwrap();
        lock.body().as_step().set_allow_sleeping(allow);
    }

    fn simulate_steps(&self, count: u32) {
        self.c.simulate(count as f32 * self.c.delta_time, || {});
    }

    fn check_on_floor(&self) {
        real_approx(
            self.c.system.get_body_interface().get_position(self.body),
            self.floor_hit_pos,
            self.penetration_slop,
        );
    }

    /// Simulates until the floor, and one step more for the collision.
    fn hit_floor(&self) {
        self.c.simulate(SIMULATION_TIME, || {});
        assert_eq!(self.listener.take().len(), 0);
        self.simulate_steps(1);
    }

    fn check_hit(&self) {
        let log = self.listener.take();
        let [validate, add] = &log[..] else { panic!("{log:?}") };
        // The dynamic body is always first
        assert_eq!((validate.kind, validate.body1, validate.body2), (EType::Validate, self.body, self.floor));
        assert_eq!(add.kind, EType::Add);
        check_contact(add, self.floor, self.body, self.penetration_slop);
    }
}

// CPP: ContactListenerTests::TestContactListenerElastic
#[test]
fn test_contact_listener_elastic() {
    let s = FallingSphere::new(1.0, true);
    s.hit_floor();
    s.check_hit();
    // After the same time an elastic body is at the start again
    s.c.simulate(SIMULATION_TIME, || {});
    check_removed(&s.listener.take(), s.floor, s.body);
}

// CPP: ContactListenerTests::TestContactListenerInelastic
#[test]
fn test_contact_listener_inelastic() {
    let s = FallingSphere::new(0.0, false);
    let bodies = s.c.system.get_body_interface();
    s.hit_floor();
    s.check_on_floor();
    s.check_hit();

    // The body does not move, so the contacts persist
    s.simulate_steps(10);
    s.check_on_floor();
    let log = s.listener.take();
    assert_eq!(log.len(), 10);
    for entry in &log {
        assert_eq!(entry.kind, EType::Persist);
        check_contact(entry, s.floor, s.body, s.penetration_slop);
    }

    // The body goes to sleep, and that removes the contact at the end
    s.set_allow_sleeping(true);
    s.c.simulate(1.0, || {});
    s.check_on_floor();
    assert!(!bodies.is_active(s.body));
    let log = s.listener.take();
    assert!(!log.is_empty());
    for (i, entry) in log.iter().enumerate() {
        assert_eq!([entry.body1, entry.body2], [s.floor, s.body]);
        assert_eq!(entry.kind, if i == log.len() - 1 { EType::Remove } else { EType::Persist });
    }

    // When it wakes up the contact is new
    bodies.activate_body(s.body);
    assert!(bodies.is_active(s.body));
    s.c.simulate_single_step();
    let log = s.listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, s.floor, s.body));
    assert!(contains(&log, EType::Add, s.floor, s.body));

    // It moves over the floor
    s.set_allow_sleeping(false);
    bodies.set_linear_velocity(s.body, Vec3::axis_x());
    s.simulate_steps(10);
    let (mut validate, mut persisted) = (0, 0);
    for entry in &s.listener.take() {
        match entry.kind {
            EType::Validate => validate += 1,
            EType::Persist => {
                let m = check_ids_and_normal(entry, s.floor, s.body);
                for point in [m.get_world_space_contact_point_on1(0), m.get_world_space_contact_point_on2(0)] {
                    assert!(point.get_y().abs() < s.penetration_slop as Real);
                }
                persisted += 1;
            }
            EType::Add | EType::Remove => panic!("unexpected {entry:?}"),
        }
    }
    assert!(validate <= 10); // There can be more calls when the object moves
    assert_eq!(persisted, 10);

    // Away from the floor
    bodies.set_position(s.body, s.initial_pos, Activate);
    s.simulate_steps(10);
    check_removed(&s.listener.take(), s.floor, s.body);
}

// CPP: ContactListenerTests::TestSurfaceVelocity
#[test]
fn test_surface_velocity() {
    /// Sets a constant velocity of the surface, in the space of the floor.
    struct Listener {
        floor: BodyID,
        box_: BodyID,
        linear_velocity: Vec3,
        angular_velocity: Vec3,
    }

    impl ContactListener for Listener {
        fn on_contact_added(
            &self,
            _: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            _: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            assert!(body1.get_id() == self.floor || body2.get_id() == self.box_);
            settings.relative_linear_surface_velocity = -(body1.get_rotation() * self.linear_velocity);
            settings.relative_angular_surface_velocity = -(body1.get_rotation() * self.angular_velocity);
        }

        fn on_contact_persisted(
            &self,
            c: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            m: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            self.on_contact_added(c, body1, body2, m, settings);
        }
    }

    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let bodies = c.system.get_body_interface();
    let floor = c.create_box(
        RVec3::new(0.0, -1.0, 0.0),
        Quat::rotation(Vec3::axis_y(), degrees_to_radians(10.0)),
        Static,
        DISCRETE,
        layers::NON_MOVING,
        Vec3::new(100.0, 1.0, 100.0),
        Activate,
    );
    bodies.set_friction(floor, 1.0);
    for iteration in 0..2 {
        let box_ = c.create_box(
            RVec3::new(0.0, 0.999_f32 as Real, 0.0),
            Quat::rotation(Vec3::axis_y(), degrees_to_radians(30.0)),
            Dynamic,
            DISCRETE,
            layers::MOVING,
            Vec3::one(),
            Activate,
        );
        bodies.set_friction(box_, 1.0);
        let (linear_velocity, angular_velocity) = if iteration == 0 {
            (Vec3::new(0.0, 0.0, -2.0), Vec3::zero())
        } else {
            (Vec3::zero(), Vec3::new(0.0, degrees_to_radians(30.0), 0.0))
        };
        c.system.set_contact_listener(Some(Arc::new(Listener { floor, box_, linear_velocity, angular_velocity })));
        c.simulate(5.0, || {});
        let rotation = bodies.get_rotation(floor);
        assert_approx!(bodies.get_linear_velocity(box_), rotation * linear_velocity, 0.005);
        assert_approx!(bodies.get_angular_velocity(box_), rotation * angular_velocity, 2.0e-4);
    }
}

fn get_inv_mass_scale(user_data: u64) -> f32 {
    let index = if user_data & 1 != 0 { user_data >> 1 } else { user_data >> 3 };
    [1.0, 0.0, 0.5, 2.0][index as usize & 3]
}

const MOTION_TYPES: [EMotionType; 3] = [Static, EMotionType::Kinematic, Dynamic];

fn layer(motion_type: EMotionType) -> ObjectLayer {
    if motion_type == Static { layers::NON_MOVING } else { layers::MOVING }
}

// CPP: ContactListenerTests::TestMassOverride
#[test]
fn test_mass_override() {
    /// Changes the masses.
    struct Listener;

    impl ContactListener for Listener {
        fn on_contact_added(
            &self,
            _: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            _: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            settings.inv_mass_scale1 = get_inv_mass_scale(body1.get_user_data());
            settings.inv_inertia_scale1 = settings.inv_mass_scale1;
            settings.inv_mass_scale2 = get_inv_mass_scale(body2.get_user_data());
            settings.inv_inertia_scale2 = settings.inv_mass_scale2;
        }

        fn on_contact_persisted(
            &self,
            c: StepContext,
            body1: BodyRef,
            body2: BodyRef,
            m: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            self.on_contact_added(c, body1, body2, m, settings);
        }
    }

    for m1 in MOTION_TYPES {
        for m2 in MOTION_TYPES {
            if m1 == Static && m2 == Static {
                continue;
            }
            for i in 0..16 {
                let c = PhysicsTestContext::new(1.0 / 60.0, 1);
                c.zero_gravity();
                let bodies = c.system.get_body_interface();
                let initial_velocity1 = if m1 != Static { 3.0 } else { 0.0 };
                let initial_velocity2 = if m2 != Static { -4.0 } else { 0.0 };

                // Two spheres that move to each other
                let shape = SphereShape::new(1.0, None).unwrap();
                let position = RVec3::new(-2.0, 0.0, 0.0);
                let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), m1, layer(m1));
                settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
                settings.mass_properties_override.mass = 1.0;
                settings.restitution = 1.0;
                settings.linear_damping = 0.0;
                settings.linear_velocity = Vec3::new(initial_velocity1, 0.0, 0.0);
                settings.user_data = i << 1;
                let body1 = c.create_body(&settings, Activate);

                settings.motion_type = m2;
                settings.object_layer = layer(m2);
                settings.mass_properties_override.mass = 2.0;
                settings.position = RVec3::new(2.0, 0.0, 0.0);
                settings.linear_velocity = Vec3::new(initial_velocity2, 0.0, 0.0);
                settings.user_data += 1;
                let body2 = c.create_body(&settings, Activate);

                c.system.set_contact_listener(Some(Arc::new(Listener)));
                c.simulate(1.0, || {});

                let inv_mass = |id| {
                    let lock = c.system.get_body_lock_interface().read(id).unwrap();
                    let body = lock.body();
                    if body.is_dynamic() {
                        get_inv_mass_scale(body.get_user_data()) * body.get_inverse_mass()
                    } else {
                        0.0
                    }
                };
                let (inv_m1, inv_m2) = (inv_mass(body1), inv_mass(body2));
                let (v1, v2) = if inv_m1 == 0.0 && inv_m2 == 0.0 {
                    // Two kinematic bodies pass through each other
                    (initial_velocity1, initial_velocity2)
                } else {
                    // Momentum and energy stay the same: https://en.wikipedia.org/wiki/Elastic_collision
                    (
                        (2.0 * inv_m1 * initial_velocity2 + (inv_m2 - inv_m1) * initial_velocity1) / (inv_m1 + inv_m2),
                        (2.0 * inv_m2 * initial_velocity1 + (inv_m1 - inv_m2) * initial_velocity2) / (inv_m1 + inv_m2),
                    )
                };
                assert_approx!(bodies.get_linear_velocity(body1), Vec3::new(v1, 0.0, 0.0));
                assert_approx!(bodies.get_linear_velocity(body2), Vec3::new(v2, 0.0, 0.0));
            }
        }
    }
}

// CPP: ContactListenerTests::TestCollideKinematicVsNonDynamic
#[test]
fn test_collide_kinematic_vs_non_dynamic() {
    let cases = || {
        let allow_active = [(false, false), (false, true), (true, false), (true, true)];
        MOTION_TYPES.into_iter().flat_map(move |motion| allow_active.map(|(allow, active)| (motion, allow, active)))
    };
    for (m1, allow1, active1) in cases() {
        for (m2, allow2, active2) in cases() {
            if !(m1 != Static && active1 || m2 != Static && active2) {
                continue;
            }
            let c = PhysicsTestContext::new(1.0 / 60.0, 1);
            c.zero_gravity();
            let bodies = c.system.get_body_interface();
            let initial_velocity1 = Vec3::new(if m1 != Static && active1 { 1.0 } else { 0.0 }, 0.0, 0.0);
            let initial_velocity2 = Vec3::new(if m2 != Static && active2 { -1.0 } else { 0.0 }, 0.0, 0.0);
            let activation = |active| if active { Activate } else { DontActivate };

            // Two spheres that overlap at the start
            let shape = SphereShape::new(1.0, None).unwrap();
            let position = RVec3::new(-0.5, 0.0, 0.0);
            let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), m1, layer(m1));
            settings.linear_velocity = initial_velocity1;
            settings.collide_kinematic_vs_non_dynamic = allow1;
            let body1 = c.create_body(&settings, activation(active1));

            settings.motion_type = m2;
            settings.object_layer = layer(m2);
            settings.position = RVec3::new(0.5, 0.0, 0.0);
            settings.linear_velocity = initial_velocity2;
            settings.collide_kinematic_vs_non_dynamic = allow2;
            let body2 = c.create_body(&settings, activation(active2));

            let listener = Arc::new(LoggingContactListener::default());
            c.system.set_contact_listener(Some(listener.clone()));
            c.simulate_single_step();

            let log = listener.take();
            if allow1 || allow2 || m1 == Dynamic || m2 == Dynamic {
                assert_eq!(log.len(), 2);
                assert!(contains(&log, EType::Validate, body1, body2));
                assert!(contains(&log, EType::Add, body1, body2));
            } else {
                assert_eq!(log.len(), 0);
            }

            // Only the velocity of a dynamic body changes
            for (motion, body, velocity) in [(m1, body1, initial_velocity1), (m2, body2, initial_velocity2)] {
                if motion == Dynamic {
                    assert_ne!(bodies.get_linear_velocity(body), velocity);
                    assert!(bodies.is_active(body));
                } else {
                    assert_eq!(bodies.get_linear_velocity(body), velocity);
                }
            }
        }
    }
}

// CPP: ContactListenerTests::TestZeroDeltaTime
#[test]
fn test_zero_delta_time() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let listener = Arc::new(LoggingContactListener::default());
    c.system.set_contact_listener(Some(listener.clone()));

    // The sphere overlaps with the floor
    let floor = c.create_floor();
    let body1 = c.create_sphere(RVec3::zero(), 1.0, Dynamic, DISCRETE, layers::MOVING, Activate);
    let _ = c.system.update(0.0, 1, &c.jobs);
    assert_eq!(listener.take().len(), 0);

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, floor, body1));
    assert!(contains(&log, EType::Add, floor, body1));

    // Another sphere that overlaps
    let body2 = c.create_sphere(RVec3::new(4.0, 0.0, 0.0), 1.0, Dynamic, DISCRETE, layers::MOVING, Activate);
    let _ = c.system.update(0.0, 1, &c.jobs);
    assert_eq!(listener.take().len(), 0);

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 4);
    assert!(contains(&log, EType::Validate, floor, body1));
    assert!(contains(&log, EType::Persist, floor, body1));
    assert!(contains(&log, EType::Validate, floor, body2));
    assert!(contains(&log, EType::Add, floor, body2));
}

// CPP: ContactListenerTests::TestContactSolvedAngularImpulse
#[test]
fn test_contact_solved_angular_impulse() {
    /// Keeps all reports.
    #[derive(Default)]
    struct Listener(Mutex<Vec<(BodyID, SolvedContactManifold)>>);

    impl ContactListener for Listener {
        fn on_contact_added(
            &self,
            _: StepContext,
            _: BodyRef,
            _: BodyRef,
            _: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            settings.report_contact_solved = true;
        }

        fn on_contact_solved(&self, _: StepContext, body1: BodyRef, _: BodyRef, manifold: &SolvedContactManifold) {
            self.0.lock().unwrap().push((body1.get_id(), manifold.clone()));
        }
    }

    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    c.zero_gravity();
    let listener = Arc::new(Listener::default());
    c.system.set_contact_listener(Some(listener.clone()));

    // The contact is not at the center of the boxes
    let create = |position, half_extent| {
        c.create_box(position, Quat::identity(), Dynamic, DISCRETE, layers::MOVING, half_extent, Activate)
    };
    let box1 = create(RVec3::zero(), Vec3::replicate(0.5));
    let box2 = create(RVec3::new(0.3_f32 as Real, 1.0, 0.2_f32 as Real), Vec3::new(0.5, 0.5, 1.0));
    let bodies = c.system.get_body_interface();
    bodies.set_friction(box1, 1.0);
    bodies.set_friction(box2, 1.0);

    // Box 2 moves down on box 1, and to the side so that friction gives a torque
    let initial_velocity = Vec3::new(2.0, -1.0, 1.0);
    bodies.set_linear_velocity(box2, initial_velocity);
    c.simulate_single_step();
    let log = listener.0.lock().unwrap();
    let [(body1, m)] = &log[..] else { panic!("{} calls", log.len()) };
    assert_eq!(*body1, box1);
    for impulse in [m.linear_impulse, m.angular_impulse1, m.angular_impulse2] {
        assert!(impulse.length() > 0.0);
    }

    // The impulses explain the change of the velocities. The inertia is that at the time of the contact.
    let lock = c.system.get_body_lock_interface().read_multi(&[box1, box2]);
    let (b1, b2) = (lock.body(0).unwrap(), lock.body(1).unwrap());
    assert_approx!(b1.get_linear_velocity(), -b1.get_inverse_mass() * m.linear_impulse, 1.0e-4);
    let expected = initial_velocity + b2.get_inverse_mass() * m.linear_impulse;
    assert_approx!(b2.get_linear_velocity(), expected, 1.0e-4);
    for (body, impulse) in [(b1, m.angular_impulse1), (b2, m.angular_impulse2)] {
        let inv_inertia = body.get_inverse_inertia_for_rotation(Mat44::identity());
        assert_approx!(body.get_angular_velocity(), inv_inertia.multiply_3x3(impulse), 1.0e-3);
    }
}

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

// CPP: ContactListenerTests::TestWereBodiesInContact
#[test]
fn were_bodies_in_contact() {
    #[derive(Default)]
    struct State {
        added: i32,
        removed: i32,
        was_in_contact: bool,
    }

    #[derive(Default)]
    struct ContactListenerImpl(Mutex<State>);

    impl ContactListener for ContactListenerImpl {
        fn on_contact_added(
            &self,
            _: StepContext,
            _: BodyRef,
            _: BodyRef,
            _: &ContactManifold,
            _: &mut ContactSettings,
        ) {
            self.0.lock().unwrap().added += 1;
        }

        fn on_contact_removed(&self, context: StepContext, pair: &SubShapeIDPair) {
            let mut state = self.0.lock().unwrap();
            state.removed += 1;
            state.was_in_contact = context.were_bodies_in_contact(pair.body1_id, pair.body2_id);
            assert_eq!(state.was_in_contact, context.were_bodies_in_contact(pair.body2_id, pair.body1_id));
        }
    }

    for sign in [-1.0, 1.0] {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        let floor = c.create_floor();

        // Two spheres at a distance, so that one can still touch the floor when the other does not
        let mut compound = StaticCompoundShapeSettings::default();
        for x in [-2.0, 2.0] {
            let sphere = SphereShapeSettings::new(1.0, None);
            compound.base.add_shape(Vec3::new(x, 0.0, 0.0), Quat::identity(), sphere, 0);
        }
        let (shape, position) = (compound.create().unwrap(), RVec3::new(0.0, 0.999, 0.0));
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), Dynamic, layers::MOVING);
        let body = c.create_body(&settings, Activate);

        let listener = Arc::new(ContactListenerImpl::default());
        c.system.set_contact_listener(Some(listener.clone()));
        let take = || std::mem::take(&mut *listener.0.lock().unwrap());
        let count = || {
            let state = listener.0.lock().unwrap();
            state.added - state.removed
        };
        let check_contact = |expected| {
            assert_eq!(c.system.were_bodies_in_contact(floor, body), expected);
            assert_eq!(c.system.were_bodies_in_contact(body, floor), expected);
        };
        // The first step moves the body from the floor, but at its start they still touch. The second one finds the end.
        let push = |x: Real| {
            let (impulse, point) = (Vec3::new(0.0, 10000.0, 0.0), RVec3::new(x, 0.0, 0.0));
            c.system.get_body_interface().add_impulse_at(body, impulse, point);
            c.simulate_single_step();
            assert_eq!(count(), 0);
            c.simulate_single_step();
        };

        // There was no step yet
        check_contact(false);
        c.simulate_single_step();
        check_contact(true);
        assert_eq!(count(), 1);
        take();

        // One side: the other sphere still touches. The contact can end and start again with the other sphere, because
        // manifold reduction made one contact of both.
        push(-sign * 2.0);
        check_contact(true);
        assert_eq!(count(), 0);
        let state = take();
        assert!(state.removed == 0 || state.was_in_contact);

        // The other side
        push(sign * 2.0);
        check_contact(false);
        assert_eq!(count(), -1);
        let state = take();
        assert!(state.removed == 1 && !state.was_in_contact);
    }
}

/// The calls of `on_contact_solved` for a body never overlap when many threads solve the islands, also when the threads share
/// a large island.
// CPP: ContactListenerTests::TestContactSolvedMultiThreaded
#[test]
fn contact_solved_multi_threaded() {
    const MAX_BODY_INDEX: usize = 256;

    struct ContactListenerImpl {
        floor: BodyID,
        in_flight: [AtomicU32; MAX_BODY_INDEX],
        is_overlap: AtomicBool,
        num_calls: AtomicU32,
        floor_impulse: Mutex<f32>,
    }

    impl ContactListener for ContactListenerImpl {
        fn on_contact_added(
            &self,
            _: StepContext,
            _: BodyRef,
            _: BodyRef,
            _: &ContactManifold,
            settings: &mut ContactSettings,
        ) {
            settings.report_contact_solved = true;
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
            // Only dynamic bodies: a static one can be in more than one island
            let counters = || {
                let dynamic = [body1, body2].into_iter().filter(|body| body.is_dynamic());
                dynamic.map(|body| &self.in_flight[body.get_id().get_index() as usize])
            };
            for counter in counters() {
                if counter.fetch_add(1, Relaxed) != 0 {
                    self.is_overlap.store(true, Relaxed);
                }
            }
            if [body1.get_id(), body2.get_id()].contains(&self.floor) {
                let impulse: f32 = m.relative_contact_points.iter().map(|p| p.get_w()).sum();
                *self.floor_impulse.lock().unwrap() += impulse * m.world_space_normal.get_y().abs();
            }
            self.num_calls.fetch_add(1, Relaxed);
            for counter in counters() {
                counter.fetch_sub(1, Relaxed);
            }
        }
    }

    let c = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 7, [1024, 4096, 1024]);
    assert!(c.system.get_physics_settings().use_large_island_splitter);
    let listener = Arc::new(ContactListenerImpl {
        floor: c.create_floor(),
        in_flight: [const { AtomicU32::new(0) }; MAX_BODY_INDEX],
        is_overlap: AtomicBool::new(false),
        num_calls: AtomicU32::new(0),
        floor_impulse: Mutex::new(0.0),
    });
    c.system.set_contact_listener(Some(listener.clone()));

    // A brick has 2 halves, so that 2 bricks have 2 contacts
    let mut brick = StaticCompoundShapeSettings::default();
    for z in [-0.25, 0.25] {
        let half = BoxShapeSettings::new(Vec3::new(0.5, 0.25, 0.25), DEFAULT_CONVEX_RADIUS, None);
        brick.base.add_shape(Vec3::new(0.0, 0.0, z), Quat::identity(), half, 0);
    }
    let brick = brick.create().unwrap();
    let mut total_mass = 0.0;
    let mut add = |x, y, z| {
        let position = RVec3::new(x as Real, y as Real, z as Real);
        let id = c.create_body_with_shape(
            brick.clone(),
            position,
            Quat::identity(),
            Dynamic,
            DISCRETE,
            layers::MOVING,
            Activate,
        );
        let mut lock = c.system.get_body_lock_interface().write(id).unwrap();
        let body = lock.body();
        let body = body.as_step();
        body.set_allow_sleeping(false);
        total_mass += 1.0 / body.get_inverse_mass();
    };
    // A pyramid is one large island, which the threads share
    let num_rows = 16;
    for row in 0..num_rows {
        for i in 0..num_rows - row {
            add(1.02 * (i as f32 - 0.5 * (num_rows - row - 1) as f32), 0.25 + 0.5 * row as f32, 0.0);
        }
    }
    // Small stacks are islands of their own, which are solved at the same time
    let (num_stacks, stack_height) = (20, 3);
    for stack in 0..num_stacks {
        for i in 0..stack_height {
            add(3.0 * (stack as f32 - 0.5 * (num_stacks - 1) as f32), 0.25 + 0.5 * i as f32, 5.0);
        }
    }

    // Let the pyramid settle
    c.simulate(1.0, || {});
    assert!(listener.num_calls.load(Relaxed) > 0);
    assert!(!listener.is_overlap.load(Relaxed));

    // The impulse on the floor is the weight of all bricks
    *listener.floor_impulse.lock().unwrap() = 0.0;
    listener.num_calls.store(0, Relaxed);
    c.simulate_single_step();
    let expected = -c.system.get_gravity().get_y() * total_mass * c.delta_time;
    // Two calls for each brick on another one
    assert!(listener.num_calls.load(Relaxed) > num_rows * (num_rows - 1) + 2 * num_stacks * (stack_height - 1));
    assert_approx!(*listener.floor_impulse.lock().unwrap(), expected, 5.0e-3 * expected);
    assert!(!listener.is_overlap.load(Relaxed));
}
