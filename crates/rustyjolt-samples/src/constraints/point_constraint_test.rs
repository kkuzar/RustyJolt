// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A filter that disables the collision between adjacent bodies of a chain.
pub(super) fn chain_filter(length: u32) -> Arc<GroupFilterTable> {
    let mut filter = GroupFilterTable::new(length);
    for i in 0..length - 1 {
        filter.disable_collision(i, i + 1);
    }
    Arc::new(filter)
}

pub(super) fn group(filter: &Arc<GroupFilterTable>, group_id: u32, sub_group_id: u32) -> CollisionGroup {
    CollisionGroup { group_filter: Some(filter.clone()), group_id, sub_group_id }
}

/// Creates a constraint and adds it. C++: `mPhysicsSystem->AddConstraint(settings.Create(body1, body2))`.
pub(super) fn add_constraint(
    context: &SampleContext,
    settings: &dyn TwoBodyConstraintSettings,
    body1: BodyID,
    body2: BodyID,
) -> ConstraintId {
    let constraint = context.body_interface().create_constraint(settings, body1, body2);
    context.system.add_constraint(constraint.expect("both bodies exist"))
}

/// A chain of capsules.
#[derive(Default)]
pub struct PointConstraintTest;

impl Sample for PointConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const HALF_CYLINDER_HEIGHT: f32 = 2.5;
        const CHAIN_LENGTH: u32 = 15;

        let filter = chain_filter(CHAIN_LENGTH);

        // Bodies attached through point constraints
        let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        let mut position = RVec3::new(0.0, 50.0, 0.0);
        let capsule = || CapsuleShape::new(HALF_CYLINDER_HEIGHT, 1.0, None);
        let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
        let mut top = BodyCreationSettings::new(capsule()?, position, rotation, motion, layer);
        top.collision_group = group(&filter, 0, 0);
        let mut prev = bodies.create_and_add_body(&top, EActivation::DontActivate)?;

        for i in 1..CHAIN_LENGTH {
            position += Vec3::new(2.0 * HALF_CYLINDER_HEIGHT, 0.0, 0.0);

            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let mut segment = BodyCreationSettings::new(capsule()?, position, rotation, motion, layer);
            segment.collision_group = group(&filter, 0, i);
            let segment = bodies.create_and_add_body(&segment, EActivation::Activate)?;

            let mut settings = PointConstraintSettings::default();
            settings.point1 = position + Vec3::new(-HALF_CYLINDER_HEIGHT, 0.0, 0.0);
            settings.point2 = settings.point1;
            add_constraint(context, &settings, prev, segment);

            prev = segment;
        }
        Ok(())
    }
}
