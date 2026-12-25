// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! Many bodies in one call. The arrays are bytes: little endian and without gaps. A position has 3 numbers of
//! [`position_size`] bytes, an ID is a `u64` and all other numbers are `f32`.

use crate::types::*;
use crate::world::{NewBody, World, activation, any_body};
use rustyjolt::math::{self, Real};
use rustyjolt::physics::*;
use std::collections::BTreeMap;

/// The bytes of one number of a position in the arrays: 4 in the library with single precision, 8 with double precision.
#[uniffi::export]
pub fn position_size() -> Result<u32> {
    Ok(size_of::<Real>() as u32)
}

/// Reads the numbers of an array.
pub(crate) struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    /// Reads all entries, which have an ID and `size` more bytes.
    fn entries<T>(bytes: &[u8], size: usize, read: impl Fn(&mut Reader) -> Result<T>) -> Result<Vec<(u64, T)>> {
        Self::rows(bytes, 8 + size, |reader| Ok((u64::from_le_bytes(reader.take()), read(reader)?)))
    }

    /// Reads all entries, which have `size` bytes.
    pub fn rows<T>(bytes: &[u8], size: usize, read: impl Fn(&mut Reader) -> Result<T>) -> Result<Vec<T>> {
        check(bytes.len().is_multiple_of(size), &format!("the length is not a multiple of {size}"))?;
        bytes.chunks_exact(size).map(|bytes| read(&mut Reader(bytes))).collect()
    }

    pub fn take<const N: usize>(&mut self) -> [u8; N] {
        let (bytes, rest) = self.0.split_first_chunk().expect("`entries` checked the length");
        self.0 = rest;
        *bytes
    }

    pub fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }

    pub fn f32(&mut self) -> f32 {
        f32::from_le_bytes(self.take())
    }

    pub fn vec3(&mut self) -> Vec3 {
        let [x, y, z] = [(); 3].map(|_| f32::from_le_bytes(self.take()));
        Vec3 { x, y, z }
    }

    pub fn position(&mut self) -> RVec3 {
        let [x, y, z] = [(); 3].map(|_| Real::from_le_bytes(self.take()));
        math::RVec3::new(x, y, z).into()
    }

    /// A position and a rotation.
    fn transform(&mut self) -> Result<(math::RVec3, math::Quat)> {
        let position = self.position();
        let [x, y, z, w] = [(); 4].map(|_| f32::from_le_bytes(self.take()));
        Ok((position.checked("position")?, Quat { x, y, z, w }.checked()?))
    }
}

const TRANSFORM_SIZE: usize = 3 * size_of::<Real>() + 16;

impl World {
    /// `None` for a body that does not exist.
    fn write_bodies(&self, ids: &[BodyID]) -> Result<Option<Vec<u8>>> {
        let lock = self.system()?.get_body_lock_interface().read_multi(ids);
        let mut bytes = Vec::with_capacity(ids.len() * (TRANSFORM_SIZE + 36));
        for (i, &id) in ids.iter().enumerate() {
            let Some(body) = lock.body(i) else { return Ok(None) };
            let flags = u32::from(body.is_active()) | u32::from(body.is_in_broad_phase()) << 1;
            bytes.extend(self.user_id(id).to_le_bytes());
            bytes.extend(flags.to_le_bytes());
            let position = body.get_position();
            bytes.extend((0..3).flat_map(|i| position[i].to_le_bytes()));
            let (q, v, w) = (body.get_rotation(), body.get_linear_velocity(), body.get_angular_velocity());
            let numbers = [q.get_x(), q.get_y(), q.get_z(), q.get_w(), v[0], v[1], v[2], w[0], w[1], w[2]];
            bytes.extend(numbers.into_iter().flat_map(f32::to_le_bytes));
        }
        Ok(Some(bytes))
    }
}

#[uniffi::export]
impl World {
    /// The rigid bodies that move, in the order of their IDs. An entry has 64 bytes, or 76 with double precision: the ID, flags
    /// (`u32`: 1 is active, 2 is in the world), the position, the rotation (x, y, z, w), the linear and the angular velocity.
    pub fn active_bodies(&self) -> Result<Vec<u8>> {
        loop {
            let mut ids = self.system()?.get_active_bodies(EBodyType::RigidBody);
            rustyjolt::core::quick_sort(&mut ids, |a, b| a < b);
            // Another thread can destroy one before the lock
            if let Some(bytes) = self.write_bodies(&ids)? {
                return Ok(bytes);
            }
        }
    }

    /// As [`Self::active_bodies`], for these IDs and in their order.
    pub fn bodies(&self, ids: &[u8]) -> Result<Vec<u8>> {
        self.system()?;
        let ids = Reader::entries(ids, 0, |_| Ok(()))?;
        let ids = ids.into_iter().map(|(id, _)| self.body_id(id)).collect::<Result<Vec<_>>>()?;
        self.write_bodies(&ids)?.ok_or(JoltError::NoSuchBody)
    }

    /// Moves bodies at once. An entry has an ID, a position and a rotation: 36 bytes, or 48 with double precision.
    #[uniffi::method(default(activate = true))]
    pub fn set_transforms(&self, transforms: &[u8], activate: bool) -> Result<()> {
        let transforms = Reader::entries(transforms, TRANSFORM_SIZE, |r| r.transform())?;
        self.change(&transforms, any_body, |bodies, id, &(position, rotation)| {
            bodies.set_position_and_rotation(id, position, rotation, activation(activate));
            Ok(())
        })
    }

    /// Gives bodies the velocities that move them to these places in `delta_time` seconds (from 1e-6 to 1), and wakes them
    /// up. The entries are those of [`Self::set_transforms`]. A body gets at most 500 m/s and about 47 rad/s, so it does not
    /// arrive when the place is too far away. A static or soft body gives an error. Call it before each step.
    pub fn move_kinematic(&self, transforms: &[u8], delta_time: f32) -> Result<()> {
        check_range(delta_time, 1.0e-6..=1.0, "delta_time")?;
        let transforms = Reader::entries(transforms, TRANSFORM_SIZE, |r| r.transform())?;
        let locks = self.system()?.get_body_lock_interface();
        let can_move = |body: BodyRef, _: &_| {
            check(!body.is_static() && !body.is_soft_body(), "a static or soft body cannot move so")
        };
        self.change(&transforms, can_move, |bodies, id, &(position, rotation)| {
            // The engine does not lower these velocities to the maximum. In one lock, so that no step sees the high ones
            let mut lock = locks.write(id).ok_or(JoltError::NoSuchBody)?;
            let body = lock.body();
            let body = body.as_step();
            body.move_kinematic(position, rotation, delta_time);
            body.set_linear_velocity_clamped(body.get_linear_velocity());
            body.set_angular_velocity_clamped(body.get_angular_velocity());
            let (linear, angular) = (body.get_linear_velocity(), body.get_angular_velocity());
            drop(lock);
            // Wakes it up
            bodies.set_linear_and_angular_velocity(id, linear, angular);
            Ok(())
        })
    }

    /// As [`Self::set_velocity`]. An entry has 32 bytes: an ID, the linear and the angular velocity.
    pub fn set_velocities(&self, velocities: &[u8]) -> Result<()> {
        let velocities = Reader::entries(velocities, 24, |r| {
            Ok([r.vec3().checked(MAX_SPEED, "linear")?, r.vec3().checked(MAX_SPEED, "angular")?])
        })?;
        self.change(&velocities, any_body, |bodies, id, &[linear, angular]| {
            bodies.set_linear_and_angular_velocity(id, linear, angular);
            Ok(())
        })
    }

    /// As [`Self::add_force`]. An entry has 20 bytes: an ID and a force. A body can have several.
    pub fn add_forces(&self, forces: &[u8]) -> Result<()> {
        let forces = Reader::entries(forces, 12, |r| r.vec3().checked(f32::MAX.into(), "the force"))?;
        // One sum for each body, so that the check sees all of it
        let mut sums = BTreeMap::new();
        for (id, force) in forces {
            *sums.entry(id).or_insert(math::Vec3::zero()) += force;
        }
        self.push_forces(&sums.into_iter().collect::<Vec<_>>())
    }

    /// Creates bodies and puts them into the world: faster than one by one, also for the steps after it. After an error there
    /// is no new body. Returns the IDs in the same order.
    #[uniffi::method(default(activate = true))]
    pub fn create_and_add_bodies(&self, settings: Vec<BodySettings>, activate: bool) -> Result<Vec<u64>> {
        let settings = settings.into_iter().map(|s| self.check_body(s)).collect::<Result<Vec<_>>>()?;
        self.system()?;
        let _changes = self.lock_changes();
        Ok(self.add_new_bodies(&settings, activate)?.into_iter().map(|id| self.user_id(id)).collect())
    }
}

impl World {
    /// The caller has the lock of the changes.
    pub(crate) fn add_new_bodies(&self, settings: &[NewBody], activate: bool) -> Result<Vec<BodyID>> {
        if settings.is_empty() {
            return Ok(Vec::new());
        }
        let bodies = self.system()?.get_body_interface();
        let mut ids = Vec::with_capacity(settings.len());
        let result = settings.iter().try_for_each(|body| {
            ids.push(self.new_body(body)?);
            Ok(())
        });
        let result = result.and_then(|()| {
            let mut ids = ids.clone();
            let state = bodies.add_bodies_prepare(&mut ids).map_err(|_| JoltError::TooManyBodies)?;
            bodies.add_bodies_finalize(&mut ids, state, activation(activate)).map_err(|_| JoltError::TooManyBodies)
        });
        if result.is_err() {
            bodies.destroy_bodies(&ids);
        }
        result.map(|()| ids)
    }
}
