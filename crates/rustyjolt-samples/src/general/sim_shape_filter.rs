// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::soft_body_creator::create_cloth_with_fixated_corners;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::SoftBodyCreationSettings;
use rustyjolt_physics::*;
use std::sync::Arc;

/// Shows how to use a shape filter during the simulation to disable contacts between certain sub shapes.
#[derive(Default)]
pub struct SimShapeFilterTest;

struct Filter {
    platform_id: BodyID,
    cloth_id: BodyID,
    compound_id: [BodyID; 2],
}

impl SimShapeFilter for Filter {
    fn should_collide(
        &self,
        body1: BodyRef,
        shape1: &Shape,
        _: SubShapeID,
        body2: BodyRef,
        shape2: &Shape,
        _: SubShapeID,
    ) -> bool {
        let is_static = |id| id == self.platform_id || id == self.cloth_id;
        if is_static(body1.get_id()) {
            if self.compound_id.contains(&body2.get_id()) {
                return shape2.get_user_data() != 1;
            }
        } else if is_static(body2.get_id()) && self.compound_id.contains(&body1.get_id()) {
            return shape1.get_user_data() != 1;
        }
        true
    }
}

impl Sample for SimShapeFilterTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;

        let bodies = context.body_interface();
        let platform = BodyCreationSettings::new(
            BoxShape::new(Vec3::new(5.0, 0.5, 5.0), DEFAULT_CONVEX_RADIUS, None)?,
            RVec3::new(0.0, 7.5, 0.0),
            Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI),
            EMotionType::Static,
            layers::NON_MOVING,
        );
        let platform_id = bodies.create_and_add_body(&platform, EActivation::DontActivate)?;

        let capsule = Shape::from(CapsuleShape::new(2.0, 0.1, None)?);
        capsule.set_user_data(1); // Don't want the capsule to collide with the platform
        let sphere = Shape::from(SphereShape::new(0.5, None)?);
        sphere.set_user_data(1); // Don't want the sphere to collide with the platform
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);
        let mut compound = StaticCompoundShapeSettings::default();
        compound.base.add_shape(Vec3::zero(), Quat::identity(), capsule, 0);
        compound.base.add_shape(Vec3::new(0.0, -2.0, 0.0), Quat::identity(), sphere, 0);
        compound.base.add_shape(Vec3::new(0.0, 2.0, 0.0), Quat::identity(), box_shape, 0);

        let mut compound_body = BodyCreationSettings::new(
            compound.create()?,
            RVec3::new(0.0, 15.0, 0.0),
            Quat::identity(),
            EMotionType::Dynamic,
            layers::MOVING,
        );
        let first = bodies.create_and_add_body(&compound_body, EActivation::Activate)?;

        let cloth = Arc::new(create_cloth_with_fixated_corners(20, 20, 0.2)?);
        let position = RVec3::new(10.0, 10.0, 0.0);
        let cloth = SoftBodyCreationSettings::new(cloth, position, Quat::identity(), layers::MOVING);
        let cloth_id = bodies.create_and_add_soft_body(&cloth, EActivation::Activate)?;

        compound_body.position = RVec3::new(10.0, 15.0, 0.0);
        let second = bodies.create_and_add_body(&compound_body, EActivation::Activate)?;

        let filter = Filter { platform_id, cloth_id, compound_id: [first, second] };
        context.system.set_sim_shape_filter(Some(Arc::new(filter)));
        Ok(())
    }
}
