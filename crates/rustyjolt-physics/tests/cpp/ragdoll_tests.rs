// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `RagdollTests.cpp`.
#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `Real` is `f32`

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, HasRTTI, StreamIn};
use std::sync::Arc;

const NUM_PARTS: usize = 4;
const HALF_EXTENT: f32 = 0.25;

/// Rest pose positions of the parts.
fn position(p: usize) -> Vec3 {
    let x = [0.0, 1.0, 2.0, -1.0][p];
    Vec3::new(x, 0.0, 0.0)
}

/// A ragdoll with this structure: `3 -- 0 -- 1 -- 2`. 0 is the root, 1 and 3 are connected to 0 with a swing twist
/// constraint, 2 is connected to 1 with a hinge constraint.
fn create_ragdoll_settings(motion_type: EMotionType, densities: Option<[f32; NUM_PARTS]>) -> RagdollSettings {
    let mut skeleton = Skeleton::default();
    skeleton.add_joint_with_parent("Root", -1);
    skeleton.add_joint_with_parent("Child1", 0);
    skeleton.add_joint_with_parent("Child2", 1);
    skeleton.add_joint_with_parent("Child3", 0);

    let mut settings = RagdollSettings::default();
    settings.skeleton = Some(Arc::new(skeleton));
    for p in 0..NUM_PARTS {
        let shape = BoxShape::new(Vec3::replicate(HALF_EXTENT), 0.05, None).unwrap();
        let mut body =
            BodyCreationSettings::new(shape, RVec3::from(position(p)), Quat::identity(), motion_type, layers::MOVING);
        if let Some(densities) = densities {
            body.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            body.mass_properties_override.mass = densities[p] * cubed(2.0 * HALF_EXTENT);
        }
        settings.parts.push(Part { body, to_parent: None });
    }

    // Swing twist constraints between 0 - 1 and 0 - 3
    for p in [1, 3] {
        let mut constraint = SwingTwistConstraintSettings::default();
        constraint.position1 = RVec3::from(0.5 * (position(0) + position(p)));
        constraint.position2 = constraint.position1;
        constraint.twist_axis1 = (position(p) - position(0)).normalized();
        constraint.twist_axis2 = constraint.twist_axis1;
        constraint.plane_axis1 = Vec3::axis_y();
        constraint.plane_axis2 = Vec3::axis_y();
        constraint.normal_half_cone_angle = degrees_to_radians(80.0);
        constraint.plane_half_cone_angle = degrees_to_radians(80.0);
        constraint.twist_min_angle = degrees_to_radians(-80.0);
        constraint.twist_max_angle = degrees_to_radians(80.0);
        settings.parts[p].to_parent = Some(Arc::new(constraint));
    }

    // Hinge constraint between 1 - 2
    let mut hinge = HingeConstraintSettings::default();
    hinge.point1 = RVec3::from(0.5 * (position(1) + position(2)));
    hinge.point2 = hinge.point1;
    hinge.hinge_axis1 = Vec3::axis_z();
    hinge.hinge_axis2 = Vec3::axis_z();
    hinge.normal_axis1 = Vec3::axis_x();
    hinge.normal_axis2 = Vec3::axis_x();
    settings.parts[2].to_parent = Some(Arc::new(hinge));

    settings.calculate_body_index_to_constraint_index();
    settings.calculate_constraint_index_to_body_idx_pair();
    settings
}

fn distance(a: i32, b: i32) -> AdditionalConstraint {
    AdditionalConstraint { body_idx: [a, b], constraint: Some(Arc::new(DistanceConstraintSettings::default())) }
}

// CPP: RagdollTests::TestRagdollStabilizeNoJoints
#[test]
fn test_ragdoll_stabilize_no_joints() {
    let mut settings = RagdollSettings::default();
    settings.skeleton = Some(Arc::default());
    assert!(settings.stabilize());
}

// CPP: RagdollTests::TestRagdollStabilize
#[test]
fn test_ragdoll_stabilize() {
    // A ragdoll with large mass differences
    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, Some([1000.0, 10.0, 1000.0, 500.0]));

    let original: Vec<MassProperties> =
        settings.parts.iter().map(|part| part.body.get_mass_properties().unwrap()).collect();
    let original_total_mass: f32 = original.iter().map(|m| m.mass).sum();

    assert!(settings.stabilize());

    let mut total_mass = 0.0;
    for part in &settings.parts {
        assert_eq!(part.body.override_mass_properties, EOverrideMassProperties::MassAndInertiaProvided);
        total_mass += part.body.mass_properties_override.mass;
    }
    assert_approx!(total_mass, original_total_mass, 1.0e-3 * original_total_mass);

    let skeleton = settings.skeleton.clone().unwrap();
    let mass = |p: usize| settings.parts[p].body.mass_properties_override.mass;
    for p in 1..NUM_PARTS {
        let ratio = mass(p) / mass(skeleton.joints[p].parent_joint_index as usize);
        assert!(ratio >= 0.8 - 1.0e-5);
        assert!(ratio <= 1.2 + 1.0e-5);
    }

    // At least the inertia scaled by the new mass, and equal to it for the leaves
    for p in 0..NUM_PARTS {
        let scaled_inertia = original[p].inertia.get_diagonal3() * (mass(p) / original[p].mass);
        let inertia = settings.parts[p].body.mass_properties_override.inertia.get_diagonal3();
        if p == 2 || p == 3 {
            assert_approx!(inertia, scaled_inertia, 1.0e-3 * scaled_inertia.length());
        } else {
            let least = scaled_inertia * (1.0 - 1.0e-5);
            assert!((0..3).all(|i| inertia[i] >= least[i]));
        }
    }

    // The root has 2 children, its inertia was increased
    let root_scaled_inertia = original[0].inertia.get_diagonal3() * (mass(0) / original[0].mass);
    let root_inertia = settings.parts[0].body.mass_properties_override.inertia.get_diagonal3();
    assert!((0..3).all(|i| root_inertia[i] > 1.1 * root_scaled_inertia[i]));
}

// CPP: RagdollTests::TestRagdollStabilizeStaticRoot
#[test]
fn test_ragdoll_stabilize_static_root() {
    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, Some([1000.0, 10.0, 1000.0, 500.0]));
    settings.parts[0].body.motion_type = EMotionType::Static;
    let part3 = settings.parts[3].body.get_mass_properties().unwrap();

    assert!(settings.stabilize());

    // The static root was not touched
    assert_eq!(settings.parts[0].body.override_mass_properties, EOverrideMassProperties::CalculateInertia);

    // Part 3 is a chain on its own and cannot redistribute mass
    let body3 = &settings.parts[3].body;
    assert_eq!(body3.override_mass_properties, EOverrideMassProperties::MassAndInertiaProvided);
    assert_approx!(body3.mass_properties_override.mass, part3.mass);
    assert_approx!(body3.mass_properties_override.inertia, part3.inertia);

    // Part 1 and 2 are a chain, the mass ratio is limited
    let ratio =
        settings.parts[2].body.mass_properties_override.mass / settings.parts[1].body.mass_properties_override.mass;
    assert_approx!(ratio, 1.2, 1.0e-5);
}

fn priority(constraint: &Option<Arc<dyn TwoBodyConstraintSettings>>) -> u32 {
    constraint.as_ref().unwrap().base().constraint_priority
}

// CPP: RagdollTests::TestRagdollCalculateConstraintPriorities
#[test]
fn test_ragdoll_calculate_constraint_priorities() {
    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, None);
    settings.additional_constraints.push(distance(1, 3));

    const BASE_PRIORITY: u32 = 10;
    settings.calculate_constraint_priorities(BASE_PRIORITY);

    // Constraints closer to the root have a higher priority
    assert_eq!(priority(&settings.parts[1].to_parent), BASE_PRIORITY + 1);
    assert_eq!(priority(&settings.parts[2].to_parent), BASE_PRIORITY);
    assert_eq!(priority(&settings.parts[3].to_parent), BASE_PRIORITY);

    // An additional constraint takes the minimum of its bodies
    assert_eq!(priority(&settings.additional_constraints[0].constraint), BASE_PRIORITY);
}

/// All parts share one filter and have their joint as sub group.
fn shared_filter(settings: &RagdollSettings) -> GroupFilterTable {
    let filter = settings.parts[0].body.collision_group.group_filter.clone().unwrap();
    for (p, part) in settings.parts.iter().enumerate() {
        let group = &part.body.collision_group;
        assert!(Arc::ptr_eq(group.group_filter.as_ref().unwrap(), &filter));
        assert_eq!(group.sub_group_id, p as u32);
    }
    let filter = rustyjolt_stream::dynamic_cast::<GroupFilterTable>(filter.as_object()).unwrap();
    (*filter).clone()
}

// CPP: RagdollTests::TestRagdollDisableParentChildCollisions
#[test]
fn test_ragdoll_disable_parent_child_collisions() {
    const PAIRS: [[u32; 2]; 6] = [[0, 1], [1, 2], [0, 3], [0, 2], [1, 3], [2, 3]];
    let enabled = |settings: &RagdollSettings| {
        let filter = shared_filter(settings);
        PAIRS.map(|[a, b]| filter.is_collision_enabled(a, b))
    };

    // Without a pose only parent and child do not collide
    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, None);
    settings.disable_parent_child_collisions(None, 0.0);
    assert_eq!(enabled(&settings), [false, false, false, true, true, true]);

    // A pose where 2 overlaps with 0 and 3 is close to 1
    let joint_matrices = [
        Mat44::translation(Vec3::new(0.0, 0.0, 0.0)),
        Mat44::translation(Vec3::new(1.0, 0.0, 0.0)),
        Mat44::translation(Vec3::new(0.0, 0.4, 0.0)),
        Mat44::translation(Vec3::new(1.0, 2.0 * HALF_EXTENT + 0.1, 0.0)),
    ];

    // Overlapping parts do not collide
    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, None);
    settings.disable_parent_child_collisions(Some(&joint_matrices), 0.0);
    assert_eq!(enabled(&settings), [false, false, false, false, true, true]);

    // Parts closer than the separation distance do not collide either. A static root tests static against dynamic
    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, None);
    settings.parts[0].body.motion_type = EMotionType::Static;
    settings.disable_parent_child_collisions(Some(&joint_matrices), 0.2);
    assert_eq!(enabled(&settings), [false, false, false, false, false, true]);

    // Two static parts are not tested
    let mut settings = create_ragdoll_settings(EMotionType::Static, None);
    settings.disable_parent_child_collisions(Some(&joint_matrices), 0.2);
    let [.., two, one_three, _] = enabled(&settings);
    assert!(two && one_three);
}

// CPP: RagdollTests::TestRagdollSaveRestore
#[test]
fn test_ragdoll_save_restore() {
    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, None);
    settings.additional_constraints.push(distance(2, 3));
    settings.disable_parent_child_collisions(None, 0.0);

    let mut data = Vec::new();
    settings.save_binary_state(&mut data, true, true).unwrap();

    let mut factory = Factory::default();
    assert!(factory.register(SwingTwistConstraintSettings::RTTI));
    assert!(factory.register(HingeConstraintSettings::RTTI));
    assert!(factory.register(DistanceConstraintSettings::RTTI));
    assert!(factory.register(GroupFilterTable::RTTI));
    let mut bytes = data.as_slice();
    let restored = RagdollSettings::restore_from_binary_state(&mut StreamIn::new(&mut bytes, &factory)).unwrap();
    assert!(bytes.is_empty());

    let (skeleton, original) = (restored.skeleton.clone().unwrap(), settings.skeleton.clone().unwrap());
    assert_eq!(skeleton.get_joint_count(), NUM_PARTS);
    for (joint, original) in skeleton.joints.iter().zip(&original.joints) {
        assert_eq!(joint.name, original.name);
        assert_eq!(joint.parent_joint_index, original.parent_joint_index);
    }

    assert_eq!(restored.parts.len(), NUM_PARTS);
    let filter = restored.parts[0].body.collision_group.group_filter.clone().unwrap();
    for (part, original) in restored.parts.iter().zip(&settings.parts) {
        assert_eq!(part.body.position, original.body.position);
        assert_eq!(part.body.motion_type, original.body.motion_type);
        assert_eq!(part.body.get_shape().unwrap().get_sub_type(), EShapeSubType::Box);
        assert_eq!(part.body.collision_group.sub_group_id, original.body.collision_group.sub_group_id);
        assert!(Arc::ptr_eq(part.body.collision_group.group_filter.as_ref().unwrap(), &filter));
        let name = |settings: &Option<Arc<dyn TwoBodyConstraintSettings>>| settings.as_ref().map(|s| s.get_rtti().name);
        assert_eq!(name(&part.to_parent), name(&original.to_parent));
    }

    let filter = shared_filter(&restored);
    assert!(!filter.is_collision_enabled(0, 1));
    assert!(!filter.is_collision_enabled(1, 2));
    assert!(!filter.is_collision_enabled(0, 3));
    assert!(filter.is_collision_enabled(0, 2));

    assert_eq!(restored.additional_constraints.len(), 1);
    assert_eq!(restored.additional_constraints[0].body_idx, [2, 3]);
    let constraint = restored.additional_constraints[0].constraint.as_ref().unwrap();
    assert_eq!(constraint.get_rtti().name, "DistanceConstraintSettings");

    assert_eq!(restored.get_body_index_to_constraint_index(), [-1, 0, 1, 2]);
    assert_eq!(restored.get_constraint_index_to_body_idx_pair(), [[0, 1], [1, 2], [0, 3], [2, 3]]);
    assert_eq!(restored.get_constraint_index_for_body_index(2), 1);
    assert_eq!(restored.get_body_indices_for_constraint_index(3), [2, 3]);
}

// CPP: RagdollTests::TestRagdollOutOfBodies
#[test]
fn test_ragdoll_out_of_bodies() {
    // A system for 2 bodies
    let context = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 0, [2, 4096, 1024]);

    let settings = Arc::new(create_ragdoll_settings(EMotionType::Dynamic, None));
    let error = settings.create_ragdoll(0, 0, &context.system).err();
    assert_eq!(error, Some(CreateRagdollError::Bodies(CreateBodyError::Full)));
    assert_eq!(context.system.get_num_bodies(), 0);
}

// CPP: RagdollTests::TestRagdollLifeCycle
#[test]
fn test_ragdoll_life_cycle() {
    let context = PhysicsTestContext::default();
    context.zero_gravity();
    let system = &context.system;
    let interface = system.get_body_interface();

    let mut settings = create_ragdoll_settings(EMotionType::Dynamic, None);
    settings.additional_constraints.push(distance(2, 3));
    settings.calculate_constraint_index_to_body_idx_pair();
    let settings = Arc::new(settings);

    const USER_DATA: u64 = 0x1234567890abcdef;
    let mut ragdoll = settings.create_ragdoll(5, USER_DATA, system).unwrap();
    assert!(Arc::ptr_eq(ragdoll.get_ragdoll_settings(), &settings));
    assert_eq!(ragdoll.get_body_count(), NUM_PARTS);
    assert_eq!(ragdoll.get_body_ids().len(), NUM_PARTS);
    assert_eq!(ragdoll.get_constraint_count(), NUM_PARTS);
    assert_eq!(system.get_num_bodies(), NUM_PARTS as u32);

    for p in 0..NUM_PARTS {
        let id = ragdoll.get_body_id(p);
        assert_eq!(interface.get_user_data(id), USER_DATA);
        assert_eq!(interface.get_position(id), RVec3::from(position(p)));
        assert!(!interface.is_added(id));
    }

    for i in 0..ragdoll.get_constraint_count() {
        let pair = settings.get_body_indices_for_constraint_index(i).map(|p| ragdoll.get_body_id(p as usize));
        let bodies = ragdoll.with_constraint(system, i, |constraint| {
            let constraint = constraint.as_two_body_constraint().unwrap();
            [constraint.get_body1(), constraint.get_body2()]
        });
        assert_eq!(bodies, Some(pair));
    }
    assert_eq!(ragdoll.with_constraint(system, 1, |c| c.get_sub_type()), Some(EConstraintSubType::Hinge));

    // Group ID
    let group_id = |id| context.read(id, |body| body.get_collision_group().group_id);
    assert_eq!(group_id(ragdoll.get_body_id(2)), 5);
    ragdoll.set_group_id(system, 6);
    for &id in ragdoll.get_body_ids() {
        assert_eq!(group_id(id), 6);
    }

    // Add without activating
    ragdoll.add_to_physics_system(system, EActivation::DontActivate).unwrap();
    for &id in ragdoll.get_body_ids() {
        assert!(interface.is_added(id));
    }
    assert_eq!(system.get_constraints().len(), NUM_PARTS);
    assert!(!ragdoll.is_active(system));

    ragdoll.activate(system);
    assert!(ragdoll.is_active(system));

    let (root_position, root_rotation) = ragdoll.get_root_transform(system);
    assert_eq!(root_position, RVec3::from(position(0)));
    assert_eq!(root_rotation, Quat::identity());

    let AABox { min, max } = ragdoll.get_world_space_bounds(system);
    assert_approx!(min, Vec3::new(-1.0 - HALF_EXTENT, -HALF_EXTENT, -HALF_EXTENT));
    assert_approx!(max, Vec3::new(2.0 + HALF_EXTENT, HALF_EXTENT, HALF_EXTENT));

    let linear_velocity = Vec3::new(1.0, 2.0, 3.0);
    let angular_velocity = Vec3::new(0.1, 0.2, 0.3);
    ragdoll.set_linear_and_angular_velocity(system, linear_velocity, angular_velocity);
    for &id in ragdoll.get_body_ids() {
        assert_eq!(interface.get_linear_velocity(id), linear_velocity);
        assert_eq!(interface.get_angular_velocity(id), angular_velocity);
    }
    ragdoll.set_linear_velocity(system, 2.0 * linear_velocity);
    for &id in ragdoll.get_body_ids() {
        assert_eq!(interface.get_linear_velocity(id), 2.0 * linear_velocity);
    }
    ragdoll.add_linear_velocity(system, linear_velocity);
    for &id in ragdoll.get_body_ids() {
        assert_approx!(interface.get_linear_velocity(id), 3.0 * linear_velocity);
    }
    ragdoll.set_linear_velocity(system, Vec3::zero());
    let impulse = Vec3::new(10.0, 0.0, 0.0);
    ragdoll.add_impulse(system, impulse);
    for &id in ragdoll.get_body_ids() {
        context.read(id, |body| {
            let inverse_mass = body.get_inverse_mass();
            assert_approx!(body.get_linear_velocity(), impulse * inverse_mass);
        });
    }

    // Nothing breaks after a reset of the warm start
    ragdoll.reset_warm_start(system);
    context.simulate_single_step();

    ragdoll.remove_from_physics_system(system);
    for &id in ragdoll.get_body_ids() {
        assert!(!interface.is_added(id));
    }
    assert!(system.get_constraints().is_empty());

    ragdoll.add_to_physics_system(system, EActivation::Activate).unwrap();
    assert!(ragdoll.is_active(system));
    ragdoll.remove_from_physics_system(system);
    assert!(system.get_constraints().is_empty());

    ragdoll.destroy(system);
    assert_eq!(system.get_num_bodies(), 0);
}

/// Added to the world, not active.
fn create_ragdoll(context: &PhysicsTestContext, settings: RagdollSettings, activation: EActivation) -> Ragdoll {
    let mut ragdoll = Arc::new(settings).create_ragdoll(0, 0, &context.system).unwrap();
    ragdoll.add_to_physics_system(&context.system, activation).unwrap();
    ragdoll
}

fn new_pose(ragdoll: &Ragdoll) -> SkeletonPose {
    let mut pose = SkeletonPose::default();
    pose.set_skeleton(ragdoll.get_ragdoll_settings().skeleton.clone().unwrap());
    pose
}

fn check_bodies(context: &PhysicsTestContext, ragdoll: &Ragdoll, pose: &SkeletonPose, tolerance: f32) {
    let interface = context.system.get_body_interface();
    for p in 0..NUM_PARTS {
        let (position, rotation) = interface.get_position_and_rotation(ragdoll.get_body_id(p));
        let matrix = pose.joint_matrices[p];
        assert_approx!(position, pose.root_offset + matrix.get_translation(), tolerance);
        assert_approx!(rotation, matrix.get_quaternion(), tolerance);
    }
}

// CPP: RagdollTests::TestRagdollSetGetPose
#[test]
fn test_ragdoll_set_get_pose() {
    let context = PhysicsTestContext::default();
    let system = &context.system;
    let settings = create_ragdoll_settings(EMotionType::Dynamic, None);
    let mut ragdoll = create_ragdoll(&context, settings, EActivation::DontActivate);

    let mut pose = new_pose(&ragdoll);
    pose.root_offset = RVec3::new(5.0, 6.0, 7.0);
    pose.joints[0].rotation = Quat::rotation(Vec3::axis_y(), 0.1 * JPH_PI);
    pose.joints[1].translation = Vec3::new(1.0, 0.0, 0.0);
    pose.joints[1].rotation = Quat::rotation(Vec3::axis_z(), 0.2 * JPH_PI);
    pose.joints[2].translation = Vec3::new(1.0, 0.0, 0.0);
    pose.joints[2].rotation = Quat::rotation(Vec3::axis_z(), 0.3 * JPH_PI);
    pose.joints[3].translation = Vec3::new(-1.0, 0.0, 0.0);
    pose.joints[3].rotation = Quat::rotation(Vec3::axis_x(), 0.4 * JPH_PI);
    pose.calculate_joint_matrices();

    ragdoll.set_pose(system, &pose);
    check_bodies(&context, &ragdoll, &pose, 1.0e-5);

    let mut result = new_pose(&ragdoll);
    ragdoll.get_pose(system, &mut result);
    assert_approx!(result.root_offset, pose.root_offset, 1.0e-5);
    for p in 0..NUM_PARTS {
        assert_approx!(result.joint_matrices[p], pose.joint_matrices[p], 1.0e-5);
    }

    ragdoll.set_pose_matrices(system, RVec3::zero(), &[Mat44::identity(); NUM_PARTS]);
    let (root_position, root_rotation) = ragdoll.get_root_transform(system);
    assert_eq!(root_position, RVec3::zero());
    assert_eq!(root_rotation, Quat::identity());

    ragdoll.remove_from_physics_system(system);
}

// CPP: RagdollTests::TestRagdollDriveToPoseUsingKinematics
#[test]
fn test_ragdoll_drive_to_pose_using_kinematics() {
    let context = PhysicsTestContext::default();
    let system = &context.system;
    let settings = create_ragdoll_settings(EMotionType::Kinematic, None);
    let mut ragdoll = create_ragdoll(&context, settings, EActivation::Activate);

    // A pose that moves and rotates the ragdoll
    let mut pose = new_pose(&ragdoll);
    pose.root_offset = RVec3::new(1.0, 2.0, 3.0);
    pose.joints[0].rotation = Quat::rotation(Vec3::axis_y(), 0.1 * JPH_PI);
    for p in 1..NUM_PARTS {
        let parent = pose.skeleton.as_ref().unwrap().joints[p].parent_joint_index as usize;
        pose.joints[p].translation = position(p) - position(parent);
    }
    pose.joints[2].rotation = Quat::rotation(Vec3::axis_z(), 0.25 * JPH_PI);
    pose.calculate_joint_matrices();

    for from_matrices in [false, true] {
        // To the pose in one step
        if from_matrices {
            ragdoll.drive_to_pose_matrices_using_kinematics(
                system,
                pose.root_offset,
                &pose.joint_matrices,
                context.delta_time,
            );
        } else {
            ragdoll.drive_to_pose_using_kinematics(system, &pose, context.delta_time);
        }
        context.simulate_single_step();

        check_bodies(&context, &ragdoll, &pose, 1.0e-4);
        pose.root_offset += RVec3::new(0.0, 1.0, 0.0);
    }

    ragdoll.remove_from_physics_system(system);
}

// CPP: RagdollTests::TestRagdollDriveToPoseUsingMotors
#[test]
fn test_ragdoll_drive_to_pose_using_motors() {
    for use_velocity in [false, true] {
        let context = PhysicsTestContext::default();
        context.zero_gravity();
        let system = &context.system;

        // A static root
        let mut settings = create_ragdoll_settings(EMotionType::Dynamic, None);
        settings.parts[0].body.motion_type = EMotionType::Static;
        settings.disable_parent_child_collisions(None, 0.0);

        // The default motors are too weak to reach the pose
        let motor = MotorSettings::new(ESpringMode::FrequencyAndDamping, 10.0, 1.0);
        for (p, part) in settings.parts.iter_mut().enumerate() {
            part.body.allow_sleeping = false;
            let Some(to_parent) = &mut part.to_parent else { continue };
            let base = to_parent.clone_settings().as_object();
            if p == 2 {
                let hinge = rustyjolt_stream::dynamic_cast::<HingeConstraintSettings>(base).unwrap();
                let mut hinge = (*hinge).clone();
                hinge.motor_settings = motor;
                *to_parent = Arc::new(hinge);
            } else {
                let swing_twist = rustyjolt_stream::dynamic_cast::<SwingTwistConstraintSettings>(base).unwrap();
                let mut swing_twist = (*swing_twist).clone();
                swing_twist.swing_motor_settings = motor;
                swing_twist.twist_motor_settings = motor;
                *to_parent = Arc::new(swing_twist);
            }
        }

        let mut ragdoll = create_ragdoll(&context, settings, EActivation::Activate);

        let mut target = new_pose(&ragdoll);
        target.joints[1].rotation = Quat::rotation(Vec3::axis_y(), degrees_to_radians(30.0));
        target.joints[2].rotation = Quat::rotation(Vec3::axis_z(), degrees_to_radians(45.0));
        target.joints[3].rotation = Quat::rotation(Vec3::axis_x(), degrees_to_radians(20.0));

        if use_velocity {
            // From the rest pose to the target in 1 second, then 1 second to settle
            let mut previous = new_pose(&ragdoll);
            let num_steps = (1.0 / context.delta_time).round() as u32;
            for step in 1..=2 * num_steps {
                let mut pose = new_pose(&ragdoll);
                let fraction = std_min(step as f32 / num_steps as f32, 1.0);
                for p in 0..NUM_PARTS {
                    pose.joints[p].rotation = Quat::identity().slerp(target.joints[p].rotation, fraction);
                }
                ragdoll.drive_to_pose_using_motors_with_velocity(system, &previous, &pose, context.delta_time);
                context.simulate_single_step();
                previous = pose;
            }
        } else {
            ragdoll.drive_to_pose_using_motors(system, &target);
            context.simulate(3.0, || {});
        }

        // The motors are on
        let expected = if use_velocity { EMotorState::PositionAndVelocity } else { EMotorState::Position };
        let settings = ragdoll.get_ragdoll_settings().clone();
        let index = |p| settings.get_constraint_index_for_body_index(p) as usize;
        let states = ragdoll.with_constraint_as(system, index(1), |c: &mut SwingTwistConstraint| {
            [c.get_swing_motor_state(), c.get_twist_motor_state()]
        });
        assert_eq!(states, Some([expected; 2]));
        let state = ragdoll.with_constraint_as(system, index(2), |c: &mut HingeConstraint| c.get_motor_state());
        assert_eq!(state, Some(expected));

        // The target is reached
        let mut result = new_pose(&ragdoll);
        ragdoll.get_pose(system, &mut result);
        result.calculate_joint_states();
        for p in 1..NUM_PARTS {
            assert_approx!(result.joints[p].rotation, target.joints[p].rotation, 1.0e-2);
        }

        ragdoll.remove_from_physics_system(system);
    }
}
