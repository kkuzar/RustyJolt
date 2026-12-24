// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What C++ Jolt cannot do with ragdolls: input that it reads out of range, errors instead of null, and constraints
//! that the application removes.
#![cfg(not(feature = "object-layer-32"))]
#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `Real` is `f32`

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_geometry::IndexedTriangle;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::io::{ErrorKind, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;

/// Settings of a constraint that is not between two bodies.
#[derive(Default)]
struct Other {
    base: ConstraintSettingsBase,
}

rtti!(Other, "Other": dyn ConstraintSettings { "mEnabled": base.enabled });

impl ConstraintSettings for Other {
    fn base(&self) -> &ConstraintSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ConstraintSettingsBase {
        &mut self.base
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> std::io::Result<()> {
        self.base.save_binary_state(Other::RTTI.get_hash(), stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> std::io::Result<()> {
        self.base.restore_binary_state(stream)
    }
}

fn hinge() -> Arc<dyn TwoBodyConstraintSettings> {
    let mut hinge = HingeConstraintSettings::default();
    (hinge.hinge_axis1, hinge.hinge_axis2) = (Vec3::axis_z(), Vec3::axis_z());
    (hinge.normal_axis1, hinge.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
    Arc::new(hinge)
}

fn distance() -> Arc<dyn TwoBodyConstraintSettings> {
    Arc::new(DistanceConstraintSettings::default())
}

/// Spheres along X with these parents, each with a hinge to its parent.
fn ragdoll_settings(parents: &[i32]) -> RagdollSettings {
    let mut skeleton = Skeleton::default();
    let mut settings = RagdollSettings::default();
    for (i, &parent_joint_index) in parents.iter().enumerate() {
        skeleton.joints.push(Joint { name: i.to_string(), parent_name: String::new(), parent_joint_index });
        let shape = SphereShape::new(0.4, None).unwrap();
        let position = RVec3::new((i as f32).into(), 0.0, 0.0);
        let layer = ObjectLayer(1);
        let body = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, layer);
        settings.parts.push(Part { body, to_parent: (parent_joint_index >= 0).then(hinge) });
    }
    settings.skeleton = Some(Arc::new(skeleton));
    settings.calculate_body_index_to_constraint_index();
    settings.calculate_constraint_index_to_body_idx_pair();
    settings
}

fn create(settings: RagdollSettings, system: &PhysicsSystem) -> Result<Ragdoll, CreateRagdollError> {
    Arc::new(settings).create_ragdoll(0, 0, system)
}

#[test]
fn create_reads_nothing_out_of_range() {
    let system = scene::system([16, 16, 16]);
    let hierarchy = |settings| {
        assert_eq!(create(settings, &system).err(), Some(CreateRagdollError::Hierarchy));
    };
    // A root with a constraint, a parent after its child, a part that is its own parent, a part without a joint
    let mut root = ragdoll_settings(&[-1, 0]);
    root.parts[0].to_parent = Some(hinge());
    hierarchy(root);
    for parents in [[-1, 2, 0], [-1, 1, 0]] {
        hierarchy(ragdoll_settings(&parents));
    }
    let mut extra = ragdoll_settings(&[-1, 0]);
    extra.parts.push(extra.parts[1].clone());
    hierarchy(extra);
    let mut no_skeleton = ragdoll_settings(&[-1, 0]);
    no_skeleton.skeleton = None;
    hierarchy(no_skeleton);

    for (body_idx, constraint) in
        [([0, 2], Some(distance())), ([-1, 0], Some(distance())), ([1, 1], Some(distance())), ([0, 1], None)]
    {
        let mut settings = ragdoll_settings(&[-1, 0]);
        settings.additional_constraints.push(AdditionalConstraint { body_idx: [0, 1], constraint: Some(distance()) });
        settings.additional_constraints.push(AdditionalConstraint { body_idx, constraint });
        assert_eq!(create(settings, &system).err(), Some(CreateRagdollError::AdditionalConstraint(1)), "{body_idx:?}");
    }
    assert_eq!(system.get_num_bodies(), 0);

    // The bodies that were made before a part fails are destroyed
    let mut settings = ragdoll_settings(&[-1, 0, 1]);
    settings.parts[2].body = BodyCreationSettings::default();
    let error = create(settings, &system).err();
    assert!(matches!(error, Some(CreateRagdollError::Bodies(CreateBodyError::Shape(_)))), "{error:?}");
    assert_eq!(system.get_num_bodies(), 0);
}

fn factory() -> Factory {
    let mut factory = Factory::default();
    for rtti in [
        RagdollSettings::RTTI,
        SphereShapeSettings::RTTI,
        HingeConstraintSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        GroupFilterTable::RTTI,
        Other::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    factory
}

fn binary(settings: &RagdollSettings, save_shapes: bool) -> Result<Vec<u8>, ErrorKind> {
    let mut bytes = Vec::new();
    settings.save_binary_state(&mut bytes, save_shapes, true).map_err(|e| e.kind())?;
    Ok(bytes)
}

fn restore(mut bytes: &[u8]) -> Result<RagdollSettings, ErrorKind> {
    let factory = factory();
    RagdollSettings::restore_from_binary_state(&mut StreamIn::new(&mut bytes, &factory)).map_err(|e| e.kind())
}

#[test]
fn streams() {
    let mut settings = ragdoll_settings(&[-1, 0, 0]);
    settings.additional_constraints.push(AdditionalConstraint { body_idx: [1, 2], constraint: Some(distance()) });
    settings.disable_parent_child_collisions(None, 0.0);

    // What is saved can be read, with and without shapes, and by the ObjectStream
    let bytes = binary(&settings, true).unwrap();
    assert_eq!(binary(&restore(&bytes).unwrap(), true).unwrap(), bytes);
    let without_shapes = restore(&binary(&settings, false).unwrap()).unwrap();
    assert!(without_shapes.parts[0].body.get_shape().is_err());
    assert_eq!(binary(&without_shapes, true).err(), Some(ErrorKind::InvalidInput));
    for stream_type in [EStreamType::Text, EStreamType::Binary] {
        let write = |settings: &RagdollSettings| {
            let mut bytes = Vec::new();
            write_object(settings, stream_type, &mut bytes).unwrap();
            bytes
        };
        let text = write(&settings);
        let mut read = Arc::unwrap_or_clone(read_object::<RagdollSettings>(&text, &factory()).unwrap());
        assert_eq!(write(&read), text);
        // The names of the joints give the parents, and the tables are not in the file
        let mut skeleton = (**read.skeleton.as_ref().unwrap()).clone();
        skeleton.calculate_parent_joint_indices();
        assert!(read.get_body_index_to_constraint_index().is_empty());
        assert_eq!(read.parts.len(), 3);
        read.calculate_body_index_to_constraint_index();
        assert_eq!(read.get_body_index_to_constraint_index(), [-1, 0, 1]);
    }

    for length in 0..bytes.len() {
        assert!(restore(&bytes[..length]).is_err(), "length {length}");
    }

    // C++ keeps null for a constraint that is not between two bodies
    let mut without_additional = ragdoll_settings(&[-1]);
    without_additional.skeleton = settings.skeleton.clone();
    let mut bytes = binary(&without_additional, true).unwrap();
    bytes.truncate(bytes.len() - 4);
    bytes.extend([1_u32, 0, 0].iter().flat_map(|v| v.to_le_bytes()));
    Other::default().save_binary_state(&mut bytes).unwrap();
    assert_eq!(restore(&bytes).err(), Some(ErrorKind::InvalidData));

    settings.additional_constraints[0].constraint = None;
    assert_eq!(binary(&settings, true).err(), Some(ErrorKind::InvalidInput));
    settings.skeleton = None;
    assert_eq!(binary(&settings, true).err(), Some(ErrorKind::InvalidInput));
}

#[test]
fn stabilize_reads_nothing_out_of_range() {
    assert!(!RagdollSettings::default().stabilize());
    let mut settings = ragdoll_settings(&[-1, 0]);
    settings.parts.pop();
    assert!(!settings.stabilize());
    for parent in [-2, 2] {
        assert!(!ragdoll_settings(&[-1, parent]).stabilize(), "{parent}");
    }
    let mut settings = ragdoll_settings(&[-1, 0]);
    settings.parts[1].body = BodyCreationSettings::default();
    assert!(!settings.stabilize());
    // Joints in a cycle have no root, so no chain
    assert!(ragdoll_settings(&[1, 0]).stabilize());
}

#[test]
fn priorities() {
    // A cycle does not hang
    let mut settings = ragdoll_settings(&[1, 0, 1]);
    let shared = hinge();
    settings.parts.iter_mut().for_each(|part| part.to_parent = Some(shared.clone()));
    for body_idx in [[0, 3], [-1, 0]] {
        settings.additional_constraints.push(AdditionalConstraint { body_idx, constraint: Some(distance()) });
    }
    settings.additional_constraints.push(AdditionalConstraint { body_idx: [0, 1], constraint: None });
    settings.calculate_constraint_priorities(5);

    // Shared settings are copied, so that each part has its priority
    let priority = |c: &Option<Arc<dyn TwoBodyConstraintSettings>>| c.as_ref().unwrap().base().constraint_priority;
    let parts: Vec<u32> = settings.parts.iter().map(|part| priority(&part.to_parent)).collect();
    assert_eq!(parts, [7, 6, 5]);
    assert_eq!(shared.base().constraint_priority, 0);
    assert!(settings.additional_constraints[..2].iter().all(|c| priority(&c.constraint) == 0));
}

#[test]
fn collisions_read_nothing_out_of_range() {
    RagdollSettings::default().disable_parent_child_collisions(None, 0.0);
    let matrices = [Mat44::identity(); 3];
    let mut settings = ragdoll_settings(&[-1, 1, 7]);
    settings.parts[0].body = BodyCreationSettings::default();
    settings.disable_parent_child_collisions(Some(&matrices), 0.0);
    assert_eq!(settings.parts[2].body.collision_group.sub_group_id, 2);

    let mut settings = ragdoll_settings(&[-1, 0, 1]);
    settings.parts.pop();
    settings.disable_parent_child_collisions(Some(&matrices[..2]), 0.0);
    assert_eq!(settings.parts[1].body.collision_group.sub_group_id, 1);
}

#[test]
fn constraints_that_are_removed_or_of_another_class() {
    let system = scene::system([16, 16, 16]);
    let mut settings = ragdoll_settings(&[-1, 0, 1]);
    settings.parts[2].to_parent = Some(distance());
    let settings = Arc::new(settings);
    let mut ragdoll = settings.create_ragdoll(0, 0, &system).unwrap();
    assert_eq!(ragdoll.with_constraint(&system, 2, |_| ()), None);
    assert_eq!(ragdoll.with_constraint_as(&system, 0, |_: &mut DistanceConstraint| ()), None);
    ragdoll.add_to_physics_system(&system, EActivation::Activate).unwrap();

    let mut pose = SkeletonPose::default();
    pose.set_skeleton(settings.skeleton.clone().unwrap());
    ragdoll.drive_to_pose_using_motors_with_velocity(&system, &pose.clone(), &pose, 0.5);
    ragdoll.drive_to_pose_using_motors(&system, &pose);
    let state =
        |ragdoll: &mut Ragdoll| ragdoll.with_constraint_as(&system, 0, |c: &mut HingeConstraint| c.get_motor_state());
    assert_eq!(state(&mut ragdoll), Some(EMotorState::Position));

    // The application removes a constraint: the ragdoll goes on without it
    let ids = system.get_constraints();
    assert!(system.remove_constraint(ids[0]).is_some());
    assert_eq!(state(&mut ragdoll), None);
    ragdoll.reset_warm_start(&system);
    ragdoll.remove_from_physics_system(&system);
    assert!(system.get_constraints().is_empty());
    ragdoll.add_to_physics_system(&system, EActivation::Activate).unwrap();
    assert_eq!(system.get_constraints().len(), 1);
    assert_eq!(state(&mut ragdoll), None);
    assert_eq!(ragdoll.with_constraint(&system, 1, |c| c.get_sub_type()), Some(EConstraintSubType::Distance));
    ragdoll.remove_from_physics_system(&system);
    ragdoll.destroy(&system);
    assert_eq!(system.get_num_bodies(), 0);
}

#[test]
fn a_ragdoll_without_parts() {
    let system = scene::system([16, 16, 16]);
    let mut ragdoll = create(RagdollSettings::default(), &system).unwrap();
    ragdoll.add_to_physics_system(&system, EActivation::Activate).unwrap();
    assert!(!ragdoll.is_active(&system));
    let mut pose = SkeletonPose { root_offset: RVec3::one(), ..Default::default() };
    ragdoll.get_pose(&system, &mut pose);
    assert_eq!(pose.root_offset, RVec3::one());
    assert_eq!(ragdoll.get_root_transform(&system), (RVec3::zero(), Quat::identity()));
    ragdoll.remove_from_physics_system(&system);
    ragdoll.destroy(&system);
}

fn collide(settings: &RagdollSettings) -> bool {
    let filter = settings.parts[0].body.collision_group.group_filter.clone().unwrap();
    dynamic_cast::<GroupFilterTable>(filter.as_object()).unwrap().is_collision_enabled(0, 1)
}

#[test]
fn collisions_of_parts_that_are_not_parent_and_child() {
    // Each shape gets the scale of its own matrix: the small sphere is scaled and does not reach the big one
    let mut settings = ragdoll_settings(&[-1, -1]);
    settings.parts[0].body.set_shape(SphereShape::new(0.1, None).unwrap());
    settings.parts[1].body.set_shape(SphereShape::new(1.0, None).unwrap());
    let matrices = [Mat44::scale(Vec3::replicate(3.0)), Mat44::translation(Vec3::new(2.0, 0.0, 0.0))];
    settings.disable_parent_child_collisions(Some(&matrices), 0.0);
    assert!(collide(&settings));
}

/// The bodies in the order of their activation.
#[derive(Default)]
struct Activations(std::sync::Mutex<Vec<BodyID>>);

impl BodyActivationListener for Activations {
    fn on_body_activated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push(id);
    }

    fn on_body_deactivated(&self, _: BodyID, _: u64) {}
}

#[test]
fn activation_and_motors() {
    let system = scene::system([16, 16, 16]);
    let activations = Arc::new(Activations::default());
    system.set_body_activation_listener(Some(activations.clone()));
    // C++ drives with the table from body to constraint only
    let full = ragdoll_settings(&[-1, 0, 1]);
    let mut settings = RagdollSettings::default();
    (settings.skeleton, settings.parts) = (full.skeleton, full.parts);
    settings.calculate_body_index_to_constraint_index();
    let settings = Arc::new(settings);
    let mut ragdoll = settings.create_ragdoll(0, 0, &system).unwrap();
    ragdoll.add_to_physics_system(&system, EActivation::Activate).unwrap();
    // The add shuffles the ids, which keeps the order of these three bodies
    assert_eq!(*activations.0.lock().unwrap(), ragdoll.get_body_ids());

    let mut previous = SkeletonPose::default();
    previous.set_skeleton(settings.skeleton.clone().unwrap());
    previous.calculate_joint_matrices();
    let mut pose = previous.clone();
    pose.joints[1].rotation = Quat::rotation(Vec3::axis_z(), 0.1);
    ragdoll.drive_to_pose_using_motors_with_velocity(&system, &previous, &pose, 0.5);
    let velocity = ragdoll.with_constraint_as(&system, 0, |c: &mut HingeConstraint| c.get_target_angular_velocity());
    assert!((velocity.unwrap() - 0.2).abs() < 1.0e-3, "{velocity:?}");

    // A pose does not wake the bodies
    system.get_body_interface().deactivate_bodies(ragdoll.get_body_ids());
    ragdoll.set_pose(&system, &pose);
    assert!(!ragdoll.is_active(&system));
    ragdoll.remove_from_physics_system(&system);
    ragdoll.destroy(&system);
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn an_add_in_a_callback_changes_nothing() {
    let system = scene::system([16, 16, 16]);
    let settings = Arc::new(ragdoll_settings(&[-1, 0]));
    let mut first = settings.create_ragdoll(0, 0, &system).unwrap();
    first.add_to_physics_system(&system, EActivation::Activate).unwrap();
    let mut second = settings.create_ragdoll(1, 0, &system).unwrap();
    let add = AssertUnwindSafe(|| {
        first.with_constraint(&system, 0, |_| second.add_to_physics_system(&system, EActivation::Activate))
    });
    assert!(catch_unwind(add).is_err());
    second.add_to_physics_system(&system, EActivation::Activate).unwrap();
    assert!(second.is_active(&system));
}

#[test]
fn a_part_cannot_be_its_own_parent() {
    let system = scene::system([16, 16, 16]);
    let result = create(ragdoll_settings(&[-1, 1]), &system);
    assert!(matches!(result, Err(CreateRagdollError::Hierarchy)));
}

#[test]
fn stabilize_leaves_a_part_without_a_chain() {
    let mut settings = ragdoll_settings(&[-1]);
    let body = &mut settings.parts[0].body;
    body.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    body.mass_properties_override = MassProperties { mass: 1.0, inertia: Mat44::zero() };
    assert!(settings.stabilize());
    assert_eq!(settings.parts[0].body.mass_properties_override.inertia, Mat44::zero());
}

#[test]
fn collisions_with_the_back_of_a_mesh() {
    // The triangle looks up and the sphere is below it
    let vertices = [[-1.0, 0.0, -1.0], [-1.0, 0.0, 1.0], [1.0, 0.0, 0.0]].map(|[x, y, z]| Float3::new(x, y, z));
    let triangles = vec![IndexedTriangle::new(0, 1, 2, 0, 0)];
    let mesh = MeshShapeSettings::from_indexed(vertices.to_vec(), triangles, Vec::new()).create().unwrap();
    let mut settings = ragdoll_settings(&[-1, -1]);
    settings.parts[0].body.set_shape(mesh);
    settings.parts[0].body.motion_type = EMotionType::Static;
    let matrices = [Mat44::identity(), Mat44::translation(Vec3::new(0.0, -0.2, 0.0))];
    settings.disable_parent_child_collisions(Some(&matrices), 0.0);
    assert!(!collide(&settings));
}

#[test]
fn the_shape_that_can_move_collides_first() {
    // With a negative separation the result depends on the order of the shapes
    let mut settings = ragdoll_settings(&[-1, -1]);
    settings.parts[0].body.set_shape(BoxShape::new(Vec3::new(0.5, 0.4, 0.3), 0.05, None).unwrap());
    settings.parts[0].body.motion_type = EMotionType::Static;
    settings.parts[1].body.set_shape(SphereShape::new(0.5, None).unwrap());
    let rotation = Mat44::rotation(Quat::rotation(Vec3::new(1.0, 2.0, 3.0).normalized(), 2.4));
    let position = Vec3::new(1.0, 0.5, 0.25).normalized() * 0.76;
    let matrices = [Mat44::identity(), Mat44::translation(position) * rotation];
    settings.disable_parent_child_collisions(Some(&matrices), -0.3);
    assert!(!collide(&settings));
}
