// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

/// `LoggingContactListener` and `LoggingSoftBodyContactListener`, as far as this test reads them.
#[derive(Default)]
struct Listener {
    reject: bool,
    /// Calls of the listener of the rigid bodies.
    contacts: Mutex<u32>,
    validated: Mutex<Vec<[BodyID; 2]>>,
    added: Mutex<Vec<[BodyID; 2]>>,
}

impl ContactListener for Listener {
    fn on_contact_validate(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        *self.contacts.lock().unwrap() += 1;
        ValidateResult::AcceptAllContactsForThisBodyPair
    }

    fn on_contact_added(&self, _: StepContext, _: BodyRef, _: BodyRef, _: &ContactManifold, _: &mut ContactSettings) {
        *self.contacts.lock().unwrap() += 1;
    }
}

impl SoftBodyContactListener for Listener {
    fn on_soft_body_contact_validate(
        &self,
        _: Option<StepContext>,
        soft_body: BodyRef,
        other_body: BodyRef,
        _: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        self.validated.lock().unwrap().push([soft_body.get_id(), other_body.get_id()]);
        if self.reject { SoftBodyValidateResult::RejectContact } else { SoftBodyValidateResult::AcceptContact }
    }

    fn on_soft_body_contact_added(&self, _: Option<StepContext>, soft_body: BodyRef, manifold: &SoftBodyManifold) {
        let id = soft_body.get_id();
        let contacts = manifold.get_vertices().iter().filter(|v| manifold.has_contact(v));
        self.added.lock().unwrap().extend(contacts.map(|v| [id, manifold.get_contact_body_id(v)]));
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Test {
    NoListener,
    Accepting,
    Rejecting,
}

// CPP: SoftBodyTests::TestLinearCastSphereVsSoftBody
#[test]
fn linear_cast_sphere_vs_soft_body() {
    const DELTA_TIME: f32 = 1.0 / 60.0;
    const SPHERE_MASS: f32 = 200.0;
    const SOFT_BODY_MASS: f32 = 6.0 * 6.0 * 6.0; // * 1 kg

    // The sphere moves by -5 in one step, so it tunnels through the cube of size 1 at the origin
    let start = RVec3::new(2.0, 0.0, 0.0);
    let velocity = Vec3::new(-5.0 / DELTA_TIME, 0.0, 0.0);

    let cube = Arc::new(SoftBodySharedSettings::create_cube(6, 0.2).unwrap());

    for test in [Test::NoListener, Test::Accepting, Test::Rejecting] {
        for motion_quality in [EMotionQuality::Discrete, EMotionQuality::LinearCast] {
            let c = PhysicsTestContext::new(DELTA_TIME, 1);
            c.zero_gravity();
            let bi = c.system.get_body_interface();

            let shape = SphereShape::new(1.0, None).unwrap();
            let mut settings =
                BodyCreationSettings::new(shape, start, Quat::identity(), EMotionType::Dynamic, layers::MOVING);
            settings.motion_quality = motion_quality;
            settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            settings.mass_properties_override.mass = SPHERE_MASS;
            settings.linear_velocity = velocity;
            settings.linear_damping = 0.0;
            let sphere = c.create_body(&settings, EActivation::Activate);
            assert_approx!(c.read(sphere, |body| body.get_inverse_mass()), 1.0 / SPHERE_MASS);

            let settings = SoftBodyCreationSettings::new(cube.clone(), RVec3::zero(), Quat::identity(), layers::MOVING);
            let soft_body = bi.create_and_add_soft_body(&settings, EActivation::Activate).unwrap();
            assert_approx!(c.read(soft_body, |body| body.get_inverse_mass()), 1.0 / SOFT_BODY_MASS);

            let listener = Arc::new(Listener { reject: test == Test::Rejecting, ..Default::default() });
            c.system.set_contact_listener(Some(listener.clone()));
            if test != Test::NoListener {
                c.system.set_soft_body_contact_listener(Some(listener.clone()));
            }

            c.simulate_single_step();

            assert_eq!(*listener.contacts.lock().unwrap(), 0);
            let pair = [soft_body, sphere];
            let validated = listener.validated.lock().unwrap();
            let added = listener.added.lock().unwrap();

            if motion_quality == EMotionQuality::Discrete || test == Test::Rejecting {
                // The sphere tunneled through the soft body without any collision
                assert_approx!(bi.get_position(sphere), start + DELTA_TIME * velocity);
                assert_approx!(bi.get_linear_velocity(sphere), velocity);
                assert_eq!(bi.get_linear_velocity(soft_body), Vec3::zero());

                if motion_quality == EMotionQuality::Discrete {
                    assert!(validated.is_empty() && added.is_empty());
                } else {
                    assert!(validated.contains(&pair) && !added.contains(&pair));
                }
            } else {
                // The sphere stopped at the soft body and moved it
                let slop = c.system.get_physics_settings().penetration_slop;
                assert_approx!(bi.get_position(sphere), RVec3::new(1.5, 0.0, 0.0), 1.001 * slop);
                let soft_velocity = bi.get_linear_velocity(soft_body).get_x();
                assert!(soft_velocity < 0.0);

                // The impulse works on a face, so the cube also turns and a part of the linear momentum is lost
                let initial = SPHERE_MASS * velocity.get_x();
                let last = SPHERE_MASS * bi.get_linear_velocity(sphere).get_x() + SOFT_BODY_MASS * soft_velocity;
                assert_approx!(last, initial, 0.05 * initial.abs());

                if test == Test::NoListener {
                    assert!(validated.is_empty() && added.is_empty());
                } else {
                    assert!(validated.contains(&pair) && added.contains(&pair));
                }
            }
        }
    }
}
