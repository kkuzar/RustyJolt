// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Ragdolls: bodies with a constraint to their parent, all created in one call.

use crate::constraints::{ConstraintKind, ConstraintSettings};
use crate::shapes::check_shape;
use crate::types::*;
use crate::world::{NewBody, World};
use rustyjolt::physics as jolt;
use rustyjolt::physics::{EMotionType, EMotorState, EOverrideMassProperties};
use std::any::Any;
use std::sync::Arc;

/// The arguments of [`World::create_ragdoll`].
#[derive(Clone, uniffi::Record)]
pub struct RagdollSettings {
    /// At most 1000. A parent is before its children.
    pub parts: Vec<RagdollPart>,
    /// Another number for each ragdoll and each `CollisionGroup`, not `u32::MAX`: ragdolls with the same one do not collide.
    /// When no body has a `collision_group`, each gets one with this number, and a body does not collide with its parent.
    pub group: u32,
    /// Makes the masses of neighbors more alike, so that the joints are stiffer. The mass of all together stays.
    /// For a kinematic part it uses the mass of its shape, not a given `mass`, which Jolt would use.
    #[uniffi(default = true)]
    pub is_stabilized: bool,
}

/// A body of a ragdoll.
#[derive(Clone, uniffi::Record)]
pub struct RagdollPart {
    /// The body in its first pose.
    pub body: BodySettings,
    /// How it hangs on its parent, or none for the root. The joints near the root get a higher priority.
    #[uniffi(default)]
    pub joint: Option<RagdollJoint>,
}

/// The constraint of a part and its parent.
#[derive(Clone, Debug, uniffi::Record)]
pub struct RagdollJoint {
    /// The index of the parent, which is body 1.
    pub parent: u32,
    /// Points and axes are in the world. Usually a swing-twist constraint or a hinge, and never one with gears.
    pub kind: ConstraintKind,
}

/// The IDs of a part: use them as those of all other bodies and constraints.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Record)]
#[allow(missing_docs)]
pub struct RagdollIds {
    pub body: u64,
    pub joint: Option<u64>,
}

/// Where the motors of a joint turn a part to.
#[derive(Clone, Copy, Debug, uniffi::Record)]
pub struct JointTarget {
    /// A swing-twist constraint or a hinge.
    pub joint: u64,
    /// The rotation of body 2 relative to body 1.
    pub rotation: Quat,
}

impl World {
    /// The checked bodies as the engine changes them for a ragdoll, and the priorities of their joints.
    fn ragdoll_bodies(&self, settings: &RagdollSettings) -> Result<(Vec<NewBody>, Vec<u32>)> {
        check_group(settings.group)?;
        check((1..=1000).contains(&settings.parts.len()), "a ragdoll has no parts or more than 1000")?;
        let mut skeleton = jolt::Skeleton::default();
        for (i, part) in settings.parts.iter().enumerate() {
            let parent = part.joint.as_ref().map(|joint| joint.parent as usize);
            check(parent.is_none_or(|parent| parent < i), &format!("the parent of part {i} is not before it"))?;
            let is_gear =
                |joint: &RagdollJoint| matches!(joint.kind, ConstraintKind::Gear(_) | ConstraintKind::RackAndPinion(_));
            check(!part.joint.as_ref().is_some_and(is_gear), "a joint of a ragdoll cannot be a gear")?;
            skeleton.add_joint_with_parent("", parent.map_or(-1, |parent| parent as i32));
        }
        let has_groups = settings.parts.iter().any(|part| part.body.collision_group.is_some());
        let bodies = settings.parts.iter().map(|part| self.check_body(part.body.clone()));
        let mut bodies = bodies.collect::<Result<Vec<_>>>()?;

        let parts = bodies.iter().map(|(body, _)| {
            let mut body = body.clone();
            // `check_shape` gave a kinematic body 1 kg, but its neighbors get a part of its real mass
            if body.motion_type == EMotionType::Kinematic && body.get_shape().is_ok_and(|s| !s.must_be_static()) {
                body.override_mass_properties = EOverrideMassProperties::CalculateMassAndInertia;
            }
            jolt::Part { body, to_parent: None }
        });
        let mut ragdoll = jolt::RagdollSettings::default();
        ragdoll.parts = parts.collect();
        ragdoll.skeleton = Some(Arc::new(skeleton));
        if !has_groups {
            ragdoll.disable_parent_child_collisions(None, 0.0);
        }
        check(!settings.is_stabilized || ragdoll.stabilize(), "the inertia of a part is not valid")?;
        // The engine writes the priorities into settings of joints, and the kind is not important
        for (part, new) in ragdoll.parts.iter_mut().zip(&settings.parts) {
            part.to_parent = new.joint.as_ref().map(|_| Arc::new(jolt::PointConstraintSettings::default()) as _);
        }
        ragdoll.calculate_constraint_priorities(0);
        let priority = |part: &jolt::Part| part.to_parent.as_ref().map_or(0, |joint| joint.base().constraint_priority);
        let priorities = ragdoll.parts.iter().map(priority).collect();
        for ((body, _), part) in bodies.iter_mut().zip(ragdoll.parts) {
            *body = part.body;
            if !has_groups {
                body.collision_group.group_id = settings.group;
            }
            check_shape(body)?;
        }
        Ok((bodies, priorities))
    }
}

#[uniffi::export]
impl World {
    /// Creates the bodies of a ragdoll and their joints, and puts them into the world. After an error there is nothing new.
    /// Returns the IDs in the order of the parts. To remove a ragdoll, remove the joints and then the bodies.
    #[uniffi::method(default(activate = true))]
    pub fn create_ragdoll(&self, settings: RagdollSettings, activate: bool) -> Result<Vec<RagdollIds>> {
        let system = self.system()?;
        let (bodies, priorities) = self.ragdoll_bodies(&settings)?;
        let _changes = self.lock_changes();
        let mut ids: Vec<_> = self.add_new_bodies(&bodies, false)?;
        let mut result: Vec<_> = ids.iter().map(|&id| RagdollIds { body: self.user_id(id), joint: None }).collect();
        for (i, part) in settings.parts.into_iter().enumerate() {
            let Some(RagdollJoint { parent, kind }) = part.joint else { continue };
            let joint = self.add_constraint_locked(ConstraintSettings {
                kind,
                body1: Some(result[parent as usize].body),
                body2: Some(result[i].body),
                is_local: false,
                is_enabled: true,
                priority: priorities[i],
                num_velocity_steps: 0,
                num_position_steps: 0,
            });
            match joint {
                Ok(id) => result[i].joint = Some(id),
                Err(error) => {
                    for id in result.iter().filter_map(|part| part.joint) {
                        self.remove_constraint_locked(id)?;
                    }
                    system.get_body_interface().remove_bodies(&mut ids);
                    system.get_body_interface().destroy_bodies(&ids);
                    return Err(error);
                }
            }
        }
        // Only now, so that an error leaves no event
        if activate {
            system.get_body_interface().activate_bodies(&ids);
        }
        Ok(result)
    }

    /// Turns the position motors of joints on, to follow an animation. Their strength is that of the settings, or of
    /// `set_motor_settings`. After an error nothing changes. It does not wake the bodies up.
    pub fn drive_to_pose(&self, targets: Vec<JointTarget>) -> Result<()> {
        let targets = targets.into_iter().map(|t| Ok((t.joint, t.rotation.checked()?))).collect::<Result<Vec<_>>>()?;
        let _changes = self.lock_changes();
        for &(joint, _) in &targets {
            self.with(joint, |constraint| {
                let any = constraint as &dyn Any;
                let has_motor = any.is::<jolt::SwingTwistConstraint>() || any.is::<jolt::HingeConstraint>();
                check(has_motor, "a joint is not a swing-twist constraint or a hinge")
            })?;
        }
        for (joint, rotation) in targets {
            self.with(joint, |constraint| {
                let any = constraint as &mut dyn Any;
                if let Some(c) = any.downcast_mut::<jolt::SwingTwistConstraint>() {
                    c.set_swing_motor_state(EMotorState::Position);
                    c.set_twist_motor_state(EMotorState::Position);
                    c.set_target_orientation_bs(rotation);
                } else if let Some(c) = any.downcast_mut::<jolt::HingeConstraint>() {
                    c.set_motor_state(EMotorState::Position);
                    c.set_target_orientation_bs(rotation);
                }
                Ok(())
            })?;
        }
        Ok(())
    }
}
