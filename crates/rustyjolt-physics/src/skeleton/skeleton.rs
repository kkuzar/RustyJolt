// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Skeleton.h`.

use rustyjolt_stream::{BinaryState, StreamIn, binary_state, rtti};
use std::io::{ErrorKind, Result, Write};

/// A joint of a [`Skeleton`].
#[derive(Clone, Debug)]
pub struct Joint {
    /// The name of the joint.
    pub name: String,
    /// The name of the parent joint, empty for a root.
    pub parent_name: String,
    /// The index of the parent joint, -1 for a root. Not stored by ObjectStream.
    pub parent_joint_index: i32,
}

impl Default for Joint {
    fn default() -> Self {
        Self { name: String::new(), parent_name: String::new(), parent_joint_index: -1 }
    }
}

binary_state!(Joint { name, parent_joint_index, parent_name });
rtti!(Joint, "Skeleton::Joint" { "mName": name, "mParentName": parent_name });

/// The joint hierarchy of a skeleton.
#[derive(Clone, Debug, Default)]
pub struct Skeleton {
    /// The joints. Many functions need the parents before their children.
    /// C++: `Skeleton::GetJoint` is one element.
    pub joints: Vec<Joint>,
}

rtti!(Skeleton, "Skeleton" { "mJoints": joints });

impl Skeleton {
    /// The number of joints.
    pub fn get_joint_count(&self) -> usize {
        self.joints.len()
    }

    /// Adds a joint and returns its index. The index of the parent stays -1 until
    /// [`calculate_parent_joint_indices`](Self::calculate_parent_joint_indices).
    pub fn add_joint(&mut self, name: &str, parent_name: &str) -> usize {
        self.joints.push(Joint { name: name.into(), parent_name: parent_name.into(), parent_joint_index: -1 });
        self.joints.len() - 1
    }

    /// Adds a joint with the parent at `parent_index`, which must exist, or -1. C++: `AddJoint(name, int)`.
    pub fn add_joint_with_parent(&mut self, name: &str, parent_index: i32) -> usize {
        let parent_name = usize::try_from(parent_index).map_or_else(|_| String::new(), |p| self.joints[p].name.clone());
        self.joints.push(Joint { name: name.into(), parent_name, parent_joint_index: parent_index });
        self.joints.len() - 1
    }

    /// The first joint with this name.
    pub fn get_joint_index(&self, name: &str) -> Option<usize> {
        self.joints.iter().position(|joint| joint.name == name)
    }

    /// Sets the parent indices from the parent names.
    pub fn calculate_parent_joint_indices(&mut self) {
        for i in 0..self.joints.len() {
            let parent = self.get_joint_index(&self.joints[i].parent_name);
            self.joints[i].parent_joint_index = parent.map_or(-1, |p| p as i32);
        }
    }

    /// Whether each parent is before its children.
    pub fn are_joints_correctly_ordered(&self) -> bool {
        self.joints.iter().enumerate().all(|(i, joint)| joint.parent_joint_index < i as i32)
    }
}

/// Restoring returns an error for a parent index that is not below the number of joints.
impl BinaryState for Skeleton {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.joints.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.joints.restore_binary_state(stream)?;
        let count = self.joints.len() as i64;
        if self.joints.iter().any(|joint| i64::from(joint.parent_joint_index) >= count) {
            return Err(ErrorKind::InvalidData.into());
        }
        Ok(())
    }
}
