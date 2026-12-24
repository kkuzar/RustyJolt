// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::{get_bit, invalid, set_bit};
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, binary_state, rtti};
use std::io::{Result, Write};
use std::sync::Arc;

/// Decides if two [`CollisionGroup`]s collide.
///
/// `rustyjolt_stream::save_object` and `restore_object::<dyn GroupFilter>` are `SaveBinaryState` and
/// `sRestoreFromBinaryState` of C++.
pub trait GroupFilter: SerializableObject + BinaryState {
    /// If the groups collide.
    fn can_collide(&self, group1: &CollisionGroup, group2: &CollisionGroup) -> bool;
}

/// The group of an object. The first group that has a filter asks it if two objects collide; without filters they do.
#[derive(Clone)]
pub struct CollisionGroup {
    /// The filter. It is not in the binary state.
    /// C++: `CollisionGroup::SetGroupFilter`.
    pub group_filter: Option<Arc<dyn GroupFilter>>,
    /// The main group.
    /// C++: `CollisionGroup::SetGroupID`.
    pub group_id: u32,
    /// The group in the main group.
    /// C++: `CollisionGroup::SetSubGroupID`.
    pub sub_group_id: u32,
}

// Without the filter
binary_state!(CollisionGroup { group_id, sub_group_id });
rtti!(CollisionGroup, "CollisionGroup" {
    "mGroupFilter": group_filter,
    "mGroupID": group_id,
    "mSubGroupID": sub_group_id,
});
rtti!(dyn GroupFilter, "GroupFilter");

impl CollisionGroup {
    /// The ID of no group.
    pub const INVALID_GROUP: u32 = !0;
    /// The ID of no sub group.
    pub const INVALID_SUB_GROUP: u32 = !0;
    /// No filter and no group, also the default.
    pub const INVALID: Self =
        Self { group_filter: None, group_id: Self::INVALID_GROUP, sub_group_id: Self::INVALID_SUB_GROUP };

    /// If the objects of the two groups collide.
    pub fn can_collide(&self, other: &Self) -> bool {
        match (&self.group_filter, &other.group_filter) {
            (Some(filter), _) => filter.can_collide(self, other),
            (None, Some(filter)) => filter.can_collide(other, self),
            (None, None) => true,
        }
    }

    fn has_same_filter(&self, other: &Self) -> bool {
        match (&self.group_filter, &other.group_filter) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (a, b) => a.is_none() && b.is_none(),
        }
    }
}

impl Default for CollisionGroup {
    fn default() -> Self {
        Self::INVALID
    }
}

/// The filters are equal when they are the same object.
impl PartialEq for CollisionGroup {
    fn eq(&self, other: &Self) -> bool {
        self.has_same_filter(other) && self.group_id == other.group_id && self.sub_group_id == other.sub_group_id
    }
}

/// A [`GroupFilter`] with a table that has one bit for each pair of sub groups.
///
/// - Objects of different groups, or without a group, collide.
/// - Objects of one group with different filters do not collide.
/// - Else the table decides. Objects of the same sub group never collide. A sub group that is not in the table collides
///   with all others; it is an error, which only debug builds report.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct GroupFilterTable {
    num_sub_groups: u32,
    /// The rows of the triangle below the diagonal: sub group 2 is the row, and is greater than sub group 1.
    table: Vec<u8>,
}

impl GroupFilterTable {
    /// All different sub groups collide.
    pub fn new(num_sub_groups: u32) -> Self {
        Self { num_sub_groups, table: vec![0xff; Self::table_size(num_sub_groups) as usize] }
    }

    fn table_size(num_sub_groups: u32) -> u64 {
        let n = u64::from(num_sub_groups);
        (n * n.saturating_sub(1) / 2).div_ceil(8)
    }

    /// The bit of two different sub groups, or `None` when one does not exist.
    fn get_bit(&self, sub_group1: u32, sub_group2: u32) -> Option<usize> {
        let (low, high) = if sub_group1 > sub_group2 { (sub_group2, sub_group1) } else { (sub_group1, sub_group2) };
        let (low, high) = (low as usize, high as usize);
        (high < self.num_sub_groups as usize).then(|| high * (high - 1) / 2 + low)
    }

    fn get_existing_bit(&self, sub_group1: u32, sub_group2: u32) -> usize {
        assert!(sub_group1 != sub_group2, "objects of one sub group never collide");
        self.get_bit(sub_group1, sub_group2).expect("a sub group does not exist")
    }

    /// Two different sub groups do not collide. Panics when they are equal or one does not exist.
    pub fn disable_collision(&mut self, sub_group1: u32, sub_group2: u32) {
        let bit = self.get_existing_bit(sub_group1, sub_group2);
        set_bit(&mut self.table, bit, false);
    }

    /// Two different sub groups collide. Panics when they are equal or one does not exist.
    pub fn enable_collision(&mut self, sub_group1: u32, sub_group2: u32) {
        let bit = self.get_existing_bit(sub_group1, sub_group2);
        set_bit(&mut self.table, bit, true);
    }

    /// If two different sub groups collide. Panics when they are equal or one does not exist.
    pub fn is_collision_enabled(&self, sub_group1: u32, sub_group2: u32) -> bool {
        get_bit(&self.table, self.get_existing_bit(sub_group1, sub_group2))
    }
}

impl GroupFilter for GroupFilterTable {
    fn can_collide(&self, group1: &CollisionGroup, group2: &CollisionGroup) -> bool {
        if group1.group_id == CollisionGroup::INVALID_GROUP || group1.group_id != group2.group_id {
            return true;
        }
        if !group1.has_same_filter(group2) || group1.sub_group_id == group2.sub_group_id {
            return false;
        }
        let bit = self.get_bit(group1.sub_group_id, group2.sub_group_id);
        debug_assert!(bit.is_some());
        // The table of an ObjectStream can be too short
        bit.filter(|bit| bit / 8 < self.table.len()).is_none_or(|bit| get_bit(&self.table, bit))
    }
}

impl BinaryState for GroupFilterTable {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.num_sub_groups.save_binary_state(stream)?;
        self.table.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.num_sub_groups.restore_binary_state(stream)?;
        self.table.restore_binary_state(stream)?;
        if self.table.len() as u64 != Self::table_size(self.num_sub_groups) {
            return Err(invalid("The table of a GroupFilterTable has a wrong size"));
        }
        Ok(())
    }
}

rtti!(GroupFilterTable, "GroupFilterTable": dyn GroupFilter { "mNumSubGroups": num_sub_groups, "mTable": table });
