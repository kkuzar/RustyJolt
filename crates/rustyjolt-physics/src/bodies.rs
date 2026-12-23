// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The view of all bodies while they are locked.

use crate::{Body, BodyArrays, BodyID, BodyRef, BodyStep, ColdBody};

/// A shard of the cold data: the bodies with `index & (n - 1)` equal to the number of the shard, at `index >> log2(n)`.
pub type Shard = Vec<Option<ColdBody>>;

/// The cold data of all bodies, in shards. Outside of a step each shard has a lock, see [`BodyManager`].
///
/// [`BodyManager`]: crate::BodyManager
#[derive(Default)]
pub struct ColdShards(Vec<Shard>);

impl ColdShards {
    /// The number of shards must be a power of 2.
    pub fn new(shards: Vec<Shard>) -> Self {
        assert!(shards.len().is_power_of_two());
        Self(shards)
    }

    /// Gives the shards back.
    pub fn into_shards(self) -> Vec<Shard> {
        self.0
    }

    /// The cold data of a body, `None` when the index is free.
    pub fn get(&self, index: u32) -> Option<&ColdBody> {
        let n = self.0.len();
        self.0[index as usize & (n - 1)].get(index as usize >> n.trailing_zeros())?.as_ref()
    }

    /// See [`get`](Self::get).
    pub fn get_mut(&mut self, index: u32) -> Option<&mut ColdBody> {
        let n = self.0.len();
        self.0[index as usize & (n - 1)].get_mut(index as usize >> n.trailing_zeros())?.as_mut()
    }
}

/// All bodies, without a lock: the simulation has it during a step, and a [`BodiesLock`] outside of it. This is what
/// C++
/// calls `BodyLockInterfaceNoLock`.
///
/// [`BodiesLock`]: crate::BodiesLock
#[derive(Clone, Copy)]
pub struct Bodies<'a> {
    arrays: &'a BodyArrays,
    cold: &'a ColdShards,
}

impl<'a> Bodies<'a> {
    /// `arrays` and `cold` must be of the same bodies.
    pub fn new(arrays: &'a BodyArrays, cold: &'a ColdShards) -> Self {
        Self { arrays, cold }
    }

    /// The hot and warm data.
    pub fn arrays(self) -> &'a BodyArrays {
        self.arrays
    }

    /// The body at an index that is in use. C++ calls it `BodyManager::GetBody`.
    pub fn get(self, index: u32) -> BodyRef<'a> {
        BodyRef::new(index, self.arrays, self.cold.get(index).expect("there is no body with this index"))
    }

    /// The body with this ID. `None` when it was removed. C++ calls it `TryGetBody`.
    pub fn try_get(self, id: BodyID) -> Option<BodyRef<'a>> {
        let cold = self.cold.get(id.get_index()).filter(|cold| cold.id == id)?;
        Some(BodyRef::new(id.get_index(), self.arrays, cold))
    }

    /// As [`get`](Self::get), for a job that can change the hot and warm data.
    pub fn get_step(self, index: u32) -> BodyStep<'a> {
        BodyStep::new(self.get(index))
    }

    /// For the bodies of a constraint: an invalid ID is [`Body::fixed_to_world`]. Panics when the body was destroyed.
    /// A gear or rack and pinion also uses the bodies of its hinges and slider: `set_constraints(None, None)` removes those.
    pub fn get_or_fixed_to_world(self, id: BodyID) -> BodyStep<'a> {
        if id.is_invalid() {
            return BodyStep::new(Body::fixed_to_world());
        }
        BodyStep::new(self.try_get(id).expect(
            "a body of a constraint was destroyed: remove or disable the constraint, or call `set_constraints(None, None)` of \
             the gear or rack and pinion that refers to it",
        ))
    }
}
