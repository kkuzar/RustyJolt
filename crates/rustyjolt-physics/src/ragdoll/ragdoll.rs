// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Ragdoll`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use std::any::Any;
use std::sync::Arc;

/// A constraint is in the ragdoll or, while the ragdoll is added, in the physics system.
struct Slot {
    constraint: Option<Box<dyn Constraint>>,
    id: Option<ConstraintId>,
}

/// The bodies and constraints of a [`RagdollSettings::create_ragdoll`]. All functions must get the same physics system
/// that created it. Call [`destroy`](Self::destroy) to destroy the bodies: a plain drop keeps them.
///
/// The functions lock the bodies one after the other or all together, so do not call them from a callback of a step.
pub struct Ragdoll {
    settings: Arc<RagdollSettings>,
    body_ids: Vec<BodyID>,
    /// First the constraints to the parents, in the order of the parts, then the additional ones.
    constraints: Vec<Slot>,
}

impl Ragdoll {
    pub(crate) fn new(
        settings: Arc<RagdollSettings>,
        body_ids: Vec<BodyID>,
        constraints: Vec<Box<dyn Constraint>>,
    ) -> Self {
        let constraints = constraints.into_iter().map(|c| Slot { constraint: Some(c), id: None }).collect();
        Self { settings, body_ids, constraints }
    }

    /// Destroys the bodies. [Remove](Self::remove_from_physics_system) the ragdoll first.
    pub fn destroy(self, system: &PhysicsSystem) {
        system.get_body_interface().destroy_bodies(&self.body_ids);
    }

    /// Adds the bodies and then the constraints to the world. It must not be added already. After an error nothing is
    /// added.
    pub fn add_to_physics_system(&mut self, system: &PhysicsSystem, activation: EActivation) -> Result<(), OutOfNodes> {
        // In a callback the add would panic only after it has prepared the bodies, which stay so
        drop(system.get_body_lock_interface().write_multi_for("Ragdoll::add_to_physics_system", &[]));
        // Adding sorts the IDs
        let mut ids = self.body_ids.clone();
        let interface = system.get_body_interface();
        let state = interface.add_bodies_prepare(&mut ids)?;
        interface.add_bodies_finalize(&mut ids, state, activation)?;

        let constraints = self.constraints.iter_mut().filter_map(|slot| slot.constraint.take()).collect();
        let mut new_ids = system.add_constraints(constraints).into_iter();
        self.constraints.iter_mut().filter(|slot| slot.id.is_none()).for_each(|slot| slot.id = new_ids.next());
        Ok(())
    }

    /// Takes the constraints and then the bodies out of the world.
    pub fn remove_from_physics_system(&mut self, system: &PhysicsSystem) {
        let ids: Vec<_> = self.constraints.iter().filter_map(|slot| slot.id).collect();
        let removed = system.remove_constraints(&ids);
        for (slot, constraint) in self.constraints.iter_mut().filter(|slot| slot.id.is_some()).zip(removed) {
            // One that the application removed itself is gone
            if let Some(constraint) = constraint {
                *slot = Slot { constraint: Some(constraint), id: None };
            }
        }
        system.get_body_interface().remove_bodies(&mut self.body_ids.clone());
    }

    /// Wakes all bodies.
    pub fn activate(&self, system: &PhysicsSystem) {
        system.get_body_interface().activate_bodies(&self.body_ids);
    }

    /// If one of the bodies is awake.
    pub fn is_active(&self, system: &PhysicsSystem) -> bool {
        let bodies = system.get_body_lock_interface().read_multi(&self.body_ids);
        (0..self.body_ids.len()).any(|i| bodies.body(i).is_some_and(|body| body.is_active()))
    }

    /// Sets the group of the collision group of all bodies.
    pub fn set_group_id(&self, system: &PhysicsSystem, group_id: u32) {
        let mut bodies = system.get_body_lock_interface().write_multi(&self.body_ids);
        for i in 0..self.body_ids.len() {
            if let Some(mut body) = bodies.body(i) {
                let mut group = body.as_ref().get_collision_group().clone();
                group.group_id = group_id;
                body.set_collision_group(group);
            }
        }
    }

    /// Moves the bodies to a pose at once, without activating them.
    pub fn set_pose(&self, system: &PhysicsSystem, pose: &SkeletonPose) {
        self.set_pose_matrices(system, pose.root_offset, &pose.joint_matrices);
    }

    /// As [`set_pose`](Self::set_pose) with a matrix in model space for each body.
    ///
    /// # Panics
    /// When there are fewer matrices than bodies.
    pub fn set_pose_matrices(&self, system: &PhysicsSystem, root_offset: RVec3, joint_matrices: &[Mat44]) {
        let interface = system.get_body_interface();
        for (&id, joint) in self.body_ids.iter().zip(&joint_matrices[..self.body_ids.len()]) {
            let position = root_offset + joint.get_translation();
            interface.set_position_and_rotation(id, position, joint.get_quaternion(), EActivation::DontActivate);
        }
    }

    /// Writes the pose of the bodies: the root offset is the position of the first body.
    pub fn get_pose(&self, system: &PhysicsSystem, pose: &mut SkeletonPose) {
        self.get_pose_matrices(system, &mut pose.root_offset, &mut pose.joint_matrices);
    }

    /// As [`get_pose`](Self::get_pose). The values of a body that does not exist stay, and without bodies all stay.
    ///
    /// # Panics
    /// When there are fewer matrices than bodies.
    pub fn get_pose_matrices(&self, system: &PhysicsSystem, root_offset: &mut RVec3, joint_matrices: &mut [Mat44]) {
        let joint_matrices = &mut joint_matrices[..self.body_ids.len()];
        let bodies = system.get_body_lock_interface().read_multi(&self.body_ids);
        for (i, matrix) in joint_matrices.iter_mut().enumerate() {
            let Some(body) = bodies.body(i) else { continue };
            let transform = body.get_world_transform();
            if i == 0 {
                *root_offset = transform.get_translation();
            }
            let mut joint = transform.get_rotation();
            if i != 0 {
                joint.set_translation(Vec3::from(transform.get_translation() - *root_offset));
            }
            *matrix = joint;
        }
    }

    /// Forgets the impulses of the constraints, for example after [`set_pose`](Self::set_pose).
    pub fn reset_warm_start(&mut self, system: &PhysicsSystem) {
        for i in 0..self.constraints.len() {
            self.with_constraint(system, i, |constraint| constraint.reset_warm_start());
        }
    }

    /// Gives the bodies the velocity to reach a pose after `delta_time`.
    pub fn drive_to_pose_using_kinematics(&self, system: &PhysicsSystem, pose: &SkeletonPose, delta_time: f32) {
        self.drive_to_pose_matrices_using_kinematics(system, pose.root_offset, &pose.joint_matrices, delta_time);
    }

    /// As [`drive_to_pose_using_kinematics`](Self::drive_to_pose_using_kinematics) with a matrix for each body. C++ has
    /// both as `DriveToPoseUsingKinematics`.
    ///
    /// # Panics
    /// When there are fewer matrices than bodies.
    pub fn drive_to_pose_matrices_using_kinematics(
        &self,
        system: &PhysicsSystem,
        root_offset: RVec3,
        joint_matrices: &[Mat44],
        delta_time: f32,
    ) {
        let interface = system.get_body_interface();
        for (&id, joint) in self.body_ids.iter().zip(&joint_matrices[..self.body_ids.len()]) {
            let position = root_offset + joint.get_translation();
            interface.move_kinematic(id, position, joint.get_quaternion(), delta_time);
        }
    }

    /// The constraint to the parent of a joint of a pose.
    fn parent_constraint(&self, joint: usize) -> Option<usize> {
        usize::try_from(*self.settings.get_body_index_to_constraint_index().get(joint)?).ok()
    }

    /// Turns on the position motors of the swing twist and hinge constraints to the parents and gives them the rotations
    /// of the joint states of the pose as target. Other constraints stay as they are; C++ has an assertion for them.
    ///
    /// # Panics
    /// When the pose has fewer joint states than matrices.
    pub fn drive_to_pose_using_motors(&mut self, system: &PhysicsSystem, pose: &SkeletonPose) {
        for i in 0..pose.joint_matrices.len() {
            let Some(index) = self.parent_constraint(i) else { continue };
            let target = pose.joints[i].rotation;
            self.with_constraint(system, index, |constraint| {
                let constraint = constraint as &mut dyn Any;
                if let Some(swing_twist) = constraint.downcast_mut::<SwingTwistConstraint>() {
                    swing_twist.set_swing_motor_state(EMotorState::Position);
                    swing_twist.set_twist_motor_state(EMotorState::Position);
                    swing_twist.set_target_orientation_bs(target);
                } else if let Some(hinge) = constraint.downcast_mut::<HingeConstraint>() {
                    hinge.set_motor_state(EMotorState::Position);
                    hinge.set_target_orientation_bs(target);
                }
            });
        }
    }

    /// As [`drive_to_pose_using_motors`](Self::drive_to_pose_using_motors), also with the velocity from `previous` to
    /// `pose` in `delta_time`. C++ has both as `DriveToPoseUsingMotors`.
    ///
    /// # Panics
    /// When a pose has fewer joint states than `pose` has matrices.
    pub fn drive_to_pose_using_motors_with_velocity(
        &mut self,
        system: &PhysicsSystem,
        previous: &SkeletonPose,
        pose: &SkeletonPose,
        delta_time: f32,
    ) {
        debug_assert!(delta_time > 0.0);
        for i in 0..pose.joint_matrices.len() {
            let Some(index) = self.parent_constraint(i) else { continue };
            let target = pose.joints[i].rotation;
            // In the space of body 1
            let velocity = (target * previous.joints[i].rotation.conjugated()).get_angular_velocity(delta_time);
            // The bodies of the constraint. No lock of a body is taken while the constraint is locked
            let bodies = |c: &mut dyn Constraint| c.as_two_body_constraint().map(|c| [c.get_body1(), c.get_body2()]);
            let Some(Some(bodies)) = self.with_constraint(system, index, bodies) else { continue };
            let interface = system.get_body_interface();
            let [rotation1, rotation2] = bodies.map(|id| interface.get_rotation(id));
            self.with_constraint(system, index, |constraint| {
                let constraint = constraint as &mut dyn Any;
                if let Some(swing_twist) = constraint.downcast_mut::<SwingTwistConstraint>() {
                    swing_twist.set_swing_motor_state(EMotorState::PositionAndVelocity);
                    swing_twist.set_twist_motor_state(EMotorState::PositionAndVelocity);
                    swing_twist.set_target_angular_velocity_bs((rotation2.conjugated() * rotation1) * velocity);
                    swing_twist.set_target_orientation_bs(target);
                } else if let Some(hinge) = constraint.downcast_mut::<HingeConstraint>() {
                    hinge.set_motor_state(EMotorState::PositionAndVelocity);
                    hinge.set_target_angular_velocity(hinge.get_local_space_hinge_axis1().dot(velocity));
                    hinge.set_target_orientation_bs(target);
                }
            });
        }
    }

    /// Sets the velocities of all bodies.
    pub fn set_linear_and_angular_velocity(&self, system: &PhysicsSystem, linear: Vec3, angular: Vec3) {
        let interface = system.get_body_interface();
        self.body_ids.iter().for_each(|&id| interface.set_linear_and_angular_velocity(id, linear, angular));
    }

    /// Sets the linear velocity of all bodies.
    pub fn set_linear_velocity(&self, system: &PhysicsSystem, velocity: Vec3) {
        let interface = system.get_body_interface();
        self.body_ids.iter().for_each(|&id| interface.set_linear_velocity(id, velocity));
    }

    /// Adds to the linear velocity of all bodies.
    pub fn add_linear_velocity(&self, system: &PhysicsSystem, velocity: Vec3) {
        let interface = system.get_body_interface();
        self.body_ids.iter().for_each(|&id| interface.add_linear_velocity(id, velocity));
    }

    /// Gives each body this impulse.
    pub fn add_impulse(&self, system: &PhysicsSystem, impulse: Vec3) {
        let interface = system.get_body_interface();
        self.body_ids.iter().for_each(|&id| interface.add_impulse(id, impulse));
    }

    /// The position and rotation of the first body; zero and identity when there is none.
    pub fn get_root_transform(&self, system: &PhysicsSystem) -> (RVec3, Quat) {
        let lock = self.body_ids.first().and_then(|&id| system.get_body_lock_interface().read(id));
        lock.map_or((RVec3::zero(), Quat::identity()), |lock| (lock.body().get_position(), lock.body().get_rotation()))
    }

    /// The number of bodies.
    pub fn get_body_count(&self) -> usize {
        self.body_ids.len()
    }

    /// The body of a part.
    pub fn get_body_id(&self, body_index: usize) -> BodyID {
        self.body_ids[body_index]
    }

    /// The bodies, in the order of the parts.
    pub fn get_body_ids(&self) -> &[BodyID] {
        &self.body_ids
    }

    /// The number of constraints.
    pub fn get_constraint_count(&self) -> usize {
        self.constraints.len()
    }

    /// Reads or changes a constraint, also when the ragdoll is added. C++: `GetConstraint`. `None` for a wrong index,
    /// and for a constraint that the application removed itself.
    pub fn with_constraint<R>(
        &mut self,
        system: &PhysicsSystem,
        index: usize,
        f: impl FnOnce(&mut dyn Constraint) -> R,
    ) -> Option<R> {
        match self.constraints.get_mut(index)? {
            Slot { constraint: Some(constraint), .. } => Some(f(&mut **constraint)),
            Slot { id, .. } => system.with_constraint((*id)?, f),
        }
    }

    /// As [`with_constraint`](Self::with_constraint) for a constraint of the class `C`.
    pub fn with_constraint_as<C: Constraint, R>(
        &mut self,
        system: &PhysicsSystem,
        index: usize,
        f: impl FnOnce(&mut C) -> R,
    ) -> Option<R> {
        self.with_constraint(system, index, |constraint| (constraint as &mut dyn Any).downcast_mut().map(f))?
    }

    /// The box around all bodies.
    pub fn get_world_space_bounds(&self, system: &PhysicsSystem) -> AABox {
        let bodies = system.get_body_lock_interface().read_multi(&self.body_ids);
        let mut bounds = AABox::default();
        for body in (0..self.body_ids.len()).filter_map(|i| bodies.body(i)) {
            bounds.encapsulate_box(&body.get_world_space_bounds());
        }
        bounds
    }

    /// The settings that created the ragdoll.
    pub fn get_ragdoll_settings(&self) -> &Arc<RagdollSettings> {
        &self.settings
    }
}
