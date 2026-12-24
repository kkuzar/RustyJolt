// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `RagdollSettings`.

use crate::*;
use rustyjolt_stream::{BinaryState, StreamIn, dynamic_cast, rtti};
use std::io::{Error, ErrorKind, Result, Write};
use std::sync::Arc;

/// A body of a ragdoll with the constraint to its parent. C++: `RagdollSettings::Part`.
#[derive(Clone, Default)]
pub struct Part {
    /// The body. It is the base class in C++.
    pub body: BodyCreationSettings,
    /// The constraint with the parent joint as body 1 and this body as body 2.
    pub to_parent: Option<Arc<dyn TwoBodyConstraintSettings>>,
}

/// A constraint between two bodies that are not parent and child. C++: `RagdollSettings::AdditionalConstraint`.
#[derive(Clone, Default)]
pub struct AdditionalConstraint {
    /// The parts of body 1 and 2.
    pub body_idx: [i32; 2],
    /// The constraint. It must be there to create or save the ragdoll.
    pub constraint: Option<Arc<dyn TwoBodyConstraintSettings>>,
}

/// The parts of body 1 and 2 of a constraint.
pub type BodyIdxPair = [i32; 2];

/// The description of a ragdoll: one [`Part`] for each joint of a skeleton.
///
/// Call [`calculate_body_index_to_constraint_index`](Self::calculate_body_index_to_constraint_index) and
/// [`calculate_constraint_index_to_body_idx_pair`](Self::calculate_constraint_index_to_body_idx_pair) after the parts or
/// constraints changed. An ObjectStream does not have these tables.
#[derive(Clone, Default)]
pub struct RagdollSettings {
    /// The joints. Each parent must be before its children.
    pub skeleton: Option<Arc<Skeleton>>,
    /// The bodies, in the order of the joints.
    pub parts: Vec<Part>,
    /// More constraints.
    pub additional_constraints: Vec<AdditionalConstraint>,
    body_index_to_constraint_index: Vec<i32>,
    constraint_index_to_body_idx_pair: Vec<BodyIdxPair>,
}

rtti!(Part, "RagdollSettings::Part" { ..body, "mToParent": to_parent });
rtti!(AdditionalConstraint, "RagdollSettings::AdditionalConstraint" {
    "mBodyIdx": body_idx,
    "mConstraint": constraint,
});
rtti!(RagdollSettings, "RagdollSettings" {
    "mSkeleton": skeleton,
    "mParts": parts,
    "mAdditionalConstraints": additional_constraints,
});

/// Why [`RagdollSettings::create_ragdoll`] failed. C++ returns null when a body cannot be created, and reads out of range
/// for the other errors.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CreateRagdollError {
    /// A body was not created, for example because the system is full.
    Bodies(CreateBodyError),
    /// A part with a constraint to its parent has no joint, or its parent is not before it.
    Hierarchy,
    /// The additional constraint with this index is not there, or does not name two different parts.
    AdditionalConstraint(usize),
}

impl std::fmt::Display for CreateRagdollError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Self::Bodies(error) => write!(f, "body: {error}"),
            Self::Hierarchy => f.write_str("a part has no joint to its parent, or the parent is not before it"),
            Self::AdditionalConstraint(index) => write!(f, "additional constraint {index} is not valid"),
        }
    }
}

impl std::error::Error for CreateRagdollError {}

impl RagdollSettings {
    /// The parent of a joint, -1 when it has none or there is no such joint.
    pub(crate) fn parent_of(&self, joint: usize) -> i32 {
        let joint = self.skeleton.as_ref().and_then(|skeleton| skeleton.joints.get(joint));
        joint.map_or(-1, |joint| joint.parent_joint_index)
    }

    /// Fills the table of [`get_constraint_index_for_body_index`](Self::get_constraint_index_for_body_index).
    pub fn calculate_body_index_to_constraint_index(&mut self) {
        let mut next = 0;
        self.body_index_to_constraint_index = self
            .parts
            .iter()
            .map(|part| {
                if part.to_parent.is_none() {
                    return -1;
                }
                next += 1;
                next - 1
            })
            .collect();
    }

    /// For each part its constraint to the parent, -1 when it has none.
    pub fn get_body_index_to_constraint_index(&self) -> &[i32] {
        &self.body_index_to_constraint_index
    }

    /// The constraint of this part to its parent, -1 when it has none.
    pub fn get_constraint_index_for_body_index(&self, body_index: usize) -> i32 {
        self.body_index_to_constraint_index[body_index]
    }

    /// Fills the table of [`get_body_indices_for_constraint_index`](Self::get_body_indices_for_constraint_index).
    pub fn calculate_constraint_index_to_body_idx_pair(&mut self) {
        let parts = self.parts.iter().enumerate().filter(|(_, part)| part.to_parent.is_some());
        let mut pairs: Vec<BodyIdxPair> = parts.map(|(i, _)| [self.parent_of(i), i as i32]).collect();
        pairs.extend(self.additional_constraints.iter().map(|constraint| constraint.body_idx));
        self.constraint_index_to_body_idx_pair = pairs;
    }

    /// The parts of each constraint, first those to the parents, then the additional ones.
    pub fn get_constraint_index_to_body_idx_pair(&self) -> &[BodyIdxPair] {
        &self.constraint_index_to_body_idx_pair
    }

    /// The parts of a constraint.
    pub fn get_body_indices_for_constraint_index(&self, constraint_index: usize) -> BodyIdxPair {
        self.constraint_index_to_body_idx_pair[constraint_index]
    }

    /// Creates the bodies and constraints of a ragdoll, which are not in the world yet. All bodies get the group and the
    /// user data. After an error no body stays.
    pub fn create_ragdoll(
        self: &Arc<Self>,
        group: u32,
        user_data: u64,
        system: &PhysicsSystem,
    ) -> std::result::Result<Ragdoll, CreateRagdollError> {
        let mut constraints = Vec::new();
        for (i, part) in self.parts.iter().enumerate() {
            if let Some(settings) = &part.to_parent {
                let parent = usize::try_from(self.parent_of(i)).ok().filter(|&parent| parent < i);
                constraints.push((settings, [parent.ok_or(CreateRagdollError::Hierarchy)?, i]));
            }
        }
        for (i, constraint) in self.additional_constraints.iter().enumerate() {
            let part = |idx: i32| usize::try_from(idx).ok().filter(|&idx| idx < self.parts.len());
            let [a, b] = constraint.body_idx.map(part);
            match (&constraint.constraint, a, b) {
                (Some(settings), Some(a), Some(b)) if a != b => constraints.push((settings, [a, b])),
                _ => return Err(CreateRagdollError::AdditionalConstraint(i)),
            }
        }

        let interface = system.get_body_interface();
        let mut body_ids = Vec::with_capacity(self.parts.len());
        for part in &self.parts {
            let mut settings = part.body.clone();
            settings.collision_group.group_id = group;
            settings.user_data = user_data;
            match interface.create_body(&settings) {
                Ok(id) => body_ids.push(id),
                Err(error) => {
                    interface.destroy_bodies(&body_ids);
                    return Err(CreateRagdollError::Bodies(error));
                }
            }
        }

        let locks = system.get_body_lock_interface();
        let create = |(settings, pair): (&Arc<dyn TwoBodyConstraintSettings>, [usize; 2])| {
            let bodies = locks.read_multi(&pair.map(|i| body_ids[i]));
            let body = |i| bodies.body(i).expect("the body was just created");
            let constraint: Box<dyn Constraint> = settings.create(body(0), body(1));
            constraint
        };
        let constraints = constraints.into_iter().map(create).collect();
        Ok(Ragdoll::new(self.clone(), body_ids, constraints))
    }

    /// Saves the settings with the skeleton. Without `save_shapes` the restored parts have no shape, without
    /// `save_group_filter` no group filter. `Err` when something that C++ reads is not there: the skeleton, an
    /// additional constraint, or with `save_shapes` a shape.
    pub fn save_binary_state(&self, stream: &mut dyn Write, save_shapes: bool, save_group_filter: bool) -> Result<()> {
        let missing = || Error::new(ErrorKind::InvalidInput, "RagdollSettings without a skeleton or a constraint");
        let (mut shapes, mut materials) = (ShapeToIDMap::default(), MaterialToIDMap::default());
        let mut group_filters = GroupFilterToIDMap::default();
        self.skeleton.as_ref().ok_or_else(missing)?.save_binary_state(stream)?;
        (self.parts.len() as u32).save_binary_state(stream)?;
        for part in &self.parts {
            part.body.save_with_children(
                stream,
                save_shapes.then_some(&mut shapes),
                save_shapes.then_some(&mut materials),
                save_group_filter.then_some(&mut group_filters),
            )?;
            part.to_parent.is_some().save_binary_state(stream)?;
            if let Some(constraint) = &part.to_parent {
                constraint.save_binary_state(stream)?;
            }
        }
        (self.additional_constraints.len() as u32).save_binary_state(stream)?;
        for constraint in &self.additional_constraints {
            constraint.body_idx.iter().try_for_each(|idx| idx.save_binary_state(stream))?;
            constraint.constraint.as_ref().ok_or_else(missing)?.save_binary_state(stream)?;
        }
        Ok(())
    }

    /// Restores what [`save_binary_state`](Self::save_binary_state) saved, and calculates the tables. The factory of the
    /// stream must have the classes of the constraints. Also `Err` for a constraint that is not between two bodies, for
    /// which C++ keeps null.
    pub fn restore_from_binary_state(stream: &mut StreamIn) -> Result<Self> {
        fn constraint(stream: &mut StreamIn) -> Result<Arc<dyn TwoBodyConstraintSettings>> {
            let settings = restore_constraint_settings(stream)?.as_object();
            dynamic_cast::<dyn TwoBodyConstraintSettings>(settings)
                .ok_or_else(|| Error::new(ErrorKind::InvalidData, "Not a constraint between two bodies"))
        }
        let mut skeleton = Skeleton::default();
        skeleton.restore_binary_state(stream)?;
        let mut settings = Self { skeleton: Some(Arc::new(skeleton)), ..Self::default() };
        let (mut shapes, mut materials) = (IDToShapeMap::default(), IDToMaterialMap::default());
        let mut group_filters = IDToGroupFilterMap::default();
        // The lengths can be wrong, so nothing is reserved for them
        let mut length = 0_u32;
        length.restore_binary_state(stream)?;
        for _ in 0..length {
            let body =
                BodyCreationSettings::restore_with_children(stream, &mut shapes, &mut materials, &mut group_filters)?;
            let mut has_constraint = false;
            has_constraint.restore_binary_state(stream)?;
            let to_parent = if has_constraint { Some(constraint(stream)?) } else { None };
            settings.parts.push(Part { body, to_parent });
        }
        length.restore_binary_state(stream)?;
        for _ in 0..length {
            let mut body_idx = [0_i32; 2];
            body_idx.iter_mut().try_for_each(|idx| idx.restore_binary_state(stream))?;
            let constraint = Some(constraint(stream)?);
            settings.additional_constraints.push(AdditionalConstraint { body_idx, constraint });
        }
        settings.calculate_body_index_to_constraint_index();
        settings.calculate_constraint_index_to_body_idx_pair();
        Ok(settings)
    }
}
