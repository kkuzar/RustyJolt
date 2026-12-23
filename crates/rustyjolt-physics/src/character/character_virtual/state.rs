// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Error, ErrorKind, Result};

impl CharacterVirtual {
    /// Saves the ground, the movement and the contacts with a collision.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.position.save_binary_state(stream)?;
        self.rotation.save_binary_state(stream)?;
        self.linear_velocity.save_binary_state(stream)?;
        self.last_delta_time.save_binary_state(stream)?;
        self.max_hits_exceeded.save_binary_state(stream)?;
        let contacts = || self.active_contacts.iter().filter(|c| c.had_collision);
        (contacts().count() as u32).save_binary_state(stream)?;
        contacts().try_for_each(|c| c.save_state(stream))
    }

    /// Restores what [`save_state`](Self::save_state) saved. The inner body does not move. After an error the character
    /// can have a part of the state.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let result = self.restore_fields(stream);
        self.publish();
        result
    }

    fn restore_fields(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        // To compare only what was saved
        if stream.is_validating {
            self.active_contacts.retain(|c| c.had_collision);
        }
        let mut rotation = self.rotation;
        let mut num_contacts = self.active_contacts.len() as u32;
        {
            let stream = &mut StreamIn::without_factory(stream);
            self.position.restore_binary_state(stream)?;
            rotation.restore_binary_state(stream)?;
            // Any finite one, as C++: a rotation that drifted by many products was saved too
            if ![rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()].iter().all(|v| v.is_finite()) {
                return Err(Error::new(ErrorKind::InvalidData, "Rotation is not finite"));
            }
            self.rotation = rotation;
            self.linear_velocity.restore_binary_state(stream)?;
            self.last_delta_time.restore_binary_state(stream)?;
            self.max_hits_exceeded.restore_binary_state(stream)?;
            num_contacts.restore_binary_state(stream)?;
        }
        // One by one: a damaged count must not allocate
        self.active_contacts.truncate(num_contacts as usize);
        for i in 0..num_contacts as usize {
            if i == self.active_contacts.len() {
                self.active_contacts.push(CharacterContact::default());
            }
            self.active_contacts[i].restore_state(stream)?;
        }
        Ok(())
    }
}
