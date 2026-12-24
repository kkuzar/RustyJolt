// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A ragdoll of three capsules falls on the floor.

mod common;

use common::*;
use rustyjolt::math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt::physics::*;
use std::sync::Arc;

fn main() {
    // A chain of joints. A real ragdoll has a tree: legs, arms and a head.
    let names = ["pelvis", "spine", "head"];
    let mut skeleton = Skeleton::default();
    let mut settings = RagdollSettings::default();
    for (i, name) in names.into_iter().enumerate() {
        let parent_name = if i > 0 { names[i - 1].into() } else { String::new() };
        skeleton.joints.push(Joint { name: name.into(), parent_name, parent_joint_index: i as i32 - 1 });

        let height = 1.0 + 0.5 * i as f32;
        let position = |y: f32| RVec3::from(Vec3::new(0.0, y, 0.0));
        let shape = CapsuleShape::new(0.15, 0.1, None).unwrap();
        let body = BodyCreationSettings::new(shape, position(height), Quat::identity(), EMotionType::Dynamic, MOVING);

        // The joint to the parent is between the two bodies. The positions and axes are in the world.
        let joint = SwingTwistConstraintSettings {
            position1: position(height - 0.25),
            position2: position(height - 0.25),
            twist_axis1: Vec3::axis_y(),
            twist_axis2: Vec3::axis_y(),
            plane_axis1: Vec3::axis_x(),
            plane_axis2: Vec3::axis_x(),
            normal_half_cone_angle: 0.25 * JPH_PI,
            plane_half_cone_angle: 0.25 * JPH_PI,
            ..Default::default()
        };
        settings.parts.push(Part { body, to_parent: (i > 0).then(|| Arc::new(joint) as _) });
    }
    settings.skeleton = Some(Arc::new(skeleton));
    settings.disable_parent_child_collisions(None, 0.0);
    settings.calculate_body_index_to_constraint_index();
    settings.calculate_constraint_index_to_body_idx_pair();

    let world = World::new();
    let mut ragdoll = Arc::new(settings).create_ragdoll(0, 0, &world.system).unwrap();
    ragdoll.add_to_physics_system(&world.system, EActivation::Activate).unwrap();
    // A push, so that it falls over
    ragdoll.add_linear_velocity(&world.system, Vec3::new(1.0, 0.0, 0.0));
    for _ in 0..300 {
        world.step();
    }

    let bodies = world.system.get_body_interface();
    let positions: Vec<_> = ragdoll.get_body_ids().iter().map(|&id| bodies.get_position(id)).collect();
    println!("The parts are at {positions:?}");
    // It lies on the floor, and the joints hold it together
    assert!(positions.iter().all(|p| p[1] > 0.05 && p[1] < 0.5));
    assert!(positions.windows(2).all(|p| ((p[1] - p[0]).length() - 0.5).abs() < 0.1));
    ragdoll.remove_from_physics_system(&world.system);
    ragdoll.destroy(&world.system);
}
