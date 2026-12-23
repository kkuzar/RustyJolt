// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::contact_listener_tests::logging_contact_listener::{EType, LoggingContactListener};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

/// A [`LoggingContactListener`] that also has the sub shapes of a contact that ends.
#[derive(Default)]
pub struct SubShapeListener {
    listener: LoggingContactListener,
    log: Mutex<Vec<(EType, SubShapeIDPair)>>,
}

impl SubShapeListener {
    fn add(&self, kind: EType, body1: BodyID, body2: BodyID, ids: [SubShapeID; 2]) {
        let [sub_shape_id1, sub_shape_id2] = ids;
        let pair = SubShapeIDPair { body1_id: body1, sub_shape_id1, body2_id: body2, sub_shape_id2 };
        self.log.lock().unwrap().push((kind, pair));
    }

    /// The calls since the last `take`.
    pub fn take(&self) -> Vec<(EType, SubShapeIDPair)> {
        std::mem::take(&mut self.log.lock().unwrap())
    }
}

impl ContactListener for SubShapeListener {
    fn on_contact_validate(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        self.add(EType::Validate, body1.get_id(), body2.get_id(), [result.sub_shape_id1, result.sub_shape_id2]);
        self.listener.on_contact_validate(context, body1, body2, base_offset, result)
    }

    fn on_contact_added(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.add(EType::Add, body1.get_id(), body2.get_id(), [manifold.sub_shape_id1, manifold.sub_shape_id2]);
        self.listener.on_contact_added(context, body1, body2, manifold, settings);
    }

    fn on_contact_persisted(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.add(EType::Persist, body1.get_id(), body2.get_id(), [manifold.sub_shape_id1, manifold.sub_shape_id2]);
        self.listener.on_contact_persisted(context, body1, body2, manifold, settings);
    }

    fn on_contact_removed(&self, context: StepContext, pair: &SubShapeIDPair) {
        self.log.lock().unwrap().push((EType::Remove, *pair));
        self.listener.on_contact_removed(context, pair);
    }
}

/// The path to a child of a compound shape.
pub fn sub_shape_id(compound: &Shape, index: usize) -> SubShapeID {
    let Shape::StaticCompound(compound) = compound else { panic!("not a compound") };
    compound.get_sub_shape_id_from_index(index, SubShapeIDCreator::default()).get_id()
}

/// Two spheres in one body: one collides with a static platform, the other does not.
// CPP: ShapeFilterTests::TestSimShapeFilter
#[test]
fn sim_shape_filter() {
    struct Filter {
        platform: BodyID,
        compound: BodyID,
    }

    impl SimShapeFilter for Filter {
        /// Leaves out the platform against a shape of the compound with user data 1.
        fn should_collide(
            &self,
            body1: BodyRef,
            shape1: &Shape,
            _: SubShapeID,
            body2: BodyRef,
            shape2: &Shape,
            _: SubShapeID,
        ) -> bool {
            if [body1.get_id(), body2.get_id()] == [self.platform, self.compound] {
                shape2.get_user_data() != 1
            } else if [body1.get_id(), body2.get_id()] == [self.compound, self.platform] {
                shape1.get_user_data() != 1
            } else {
                true
            }
        }
    }

    for motion_quality in [EMotionQuality::Discrete, EMotionQuality::LinearCast] {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        let listener = Arc::new(SubShapeListener::default());
        c.system.set_contact_listener(Some(listener.clone()));

        let floor = c.create_floor();
        let platform = BoxShape::new(Vec3::new(10.0, 0.5, 10.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
        let (position, rotation) = (RVec3::new(0.0, 3.5, 0.0), Quat::identity());
        let settings = BodyCreationSettings::new(platform, position, rotation, EMotionType::Static, layers::NON_MOVING);
        let platform = c.create_body(&settings, EActivation::DontActivate);

        // It starts above the platform
        let mut settings = StaticCompoundShapeSettings::default();
        for (y, user_data) in [(-2.0, 1), (2.0, 0)] {
            let sphere = Shape::from(SphereShape::new(0.5, None).unwrap());
            sphere.set_user_data(user_data);
            settings.base.add_shape(Vec3::new(0.0, y, 0.0), rotation, sphere, 0);
        }
        let shape = settings.create().unwrap();
        let [sphere1, sphere2] = [0, 1].map(|index| sub_shape_id(&shape, index));
        let position = RVec3::new(0.0, 7.0, 0.0);
        let mut settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
        settings.motion_quality = motion_quality;
        if motion_quality == EMotionQuality::LinearCast {
            settings.linear_velocity = Vec3::new(0.0, -50.0, 0.0);
        }
        let compound = c.create_body(&settings, EActivation::Activate);
        c.system.set_sim_shape_filter(Some(Arc::new(Filter { platform, compound })));

        c.simulate(2.0, || {});

        // It rests with sphere 1 on the floor and sphere 2 on the platform
        let bodies = c.system.get_body_interface();
        let slop = c.system.get_physics_settings().penetration_slop;
        assert_approx!(bodies.get_position(compound), RVec3::new(0.0, 2.5, 0.0), 1.01 * slop);
        assert!(bodies.get_rotation(compound).is_close(Quat::identity(), 1.0e-12));

        let log = listener.take();
        let is_added = |body1_id, sub_shape_id2| {
            let pair =
                SubShapeIDPair { body1_id, sub_shape_id1: SubShapeID::default(), body2_id: compound, sub_shape_id2 };
            log.contains(&(EType::Add, pair))
        };
        assert!(is_added(platform, sphere2));
        assert!(!is_added(platform, sphere1));
        assert!(is_added(floor, sphere1));
        assert!(!is_added(floor, sphere2));
    }
}
