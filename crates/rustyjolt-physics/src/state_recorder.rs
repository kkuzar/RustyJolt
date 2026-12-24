// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::bit_field;
use crate::{BodyID, BodyRef, Constraint};
use std::io::{Error, ErrorKind, Read, Result, Write};

/// The parts of the simulation to save.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EStateRecorderState(pub u8);

#[allow(missing_docs)]
impl EStateRecorderState {
    pub const NONE: Self = Self(0);
    /// The state of the system, such as the gravity and the time of the last step.
    pub const GLOBAL: Self = Self(1);
    pub const BODIES: Self = Self(2);
    pub const CONTACTS: Self = Self(4);
    pub const CONSTRAINTS: Self = Self(8);
    pub const ALL: Self = Self(15);
}

bit_field!(EStateRecorderState);

/// Selects what is saved and restored. `()` selects all.
pub trait StateRecorderFilter {
    /// If the state of a body must be saved.
    fn should_save_body(&self, _body: BodyRef) -> bool {
        true
    }

    /// If the state of a constraint must be saved.
    fn should_save_constraint(&self, _constraint: &dyn Constraint) -> bool {
        true
    }

    /// If the contacts of two bodies must be saved.
    fn should_save_contact(&self, _body1: BodyID, _body2: BodyID) -> bool {
        true
    }

    /// If the contacts of two bodies must be restored.
    fn should_restore_contact(&self, _body1: BodyID, _body2: BodyID) -> bool {
        true
    }
}

impl StateRecorderFilter for () {}

/// Holds the state of a simulation in memory, to go back to it or to find out if the simulation is deterministic. In C++
/// this is `StateRecorder` and `StateRecorderImpl`. It has only what the simulation changes, so not the settings of the
/// bodies.
///
/// `Write` adds bytes at the end. `Read` starts at the first byte, and again after [`rewind`](Self::rewind).
#[derive(Clone, Debug)]
pub struct StateRecorder {
    data: Vec<u8>,
    position: usize,
    eof: bool,
    /// While validating, all code passes the current value to `read_exact`. When the recorded bytes are different, the
    /// value gets them and `read_exact` returns an error that names the first one, where C++ stops the program.
    ///
    /// This is only possible with the full state in one part: [`EStateRecorderState::ALL`] and no filter.
    /// C++: `StateRecorder::SetValidating`.
    pub is_validating: bool,
    /// A state can have several parts, with different bodies, constraints and contacts. Set this to false to restore all
    /// parts but the last.
    /// C++: `StateRecorder::SetIsLastPart`.
    pub is_last_part: bool,
}

impl Default for StateRecorder {
    fn default() -> Self {
        Self { data: Vec::new(), position: 0, eof: false, is_validating: false, is_last_part: true }
    }
}

impl StateRecorder {
    /// Reads from the first byte again.
    pub fn rewind(&mut self) {
        self.position = 0;
        self.eof = false;
    }

    /// Removes all data. The flags do not change.
    pub fn clear(&mut self) {
        self.data.clear();
        self.rewind();
    }

    /// If a read asked for more bytes than were left, since the last [`rewind`](Self::rewind). Reading exactly to the
    /// end does not set it. C++: `StateRecorderImpl::IsEOF`.
    pub fn is_eof(&self) -> bool {
        self.eof
    }

    /// If the data of the two recorders is the same.
    pub fn is_equal(&self, reference: &Self) -> bool {
        self.data == reference.data
    }

    /// The recorded bytes. `get_data().len()` is `GetDataSize` of C++.
    pub fn get_data(&self) -> &[u8] {
        &self.data
    }
}

impl Write for StateRecorder {
    fn write(&mut self, bytes: &[u8]) -> Result<usize> {
        self.data.extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> Result<()> {
        Ok(())
    }
}

impl Read for StateRecorder {
    fn read(&mut self, bytes: &mut [u8]) -> Result<usize> {
        let length = bytes.len().min(self.data.len() - self.position);
        self.eof |= length < bytes.len();
        self.read_exact(&mut bytes[..length])?;
        Ok(length)
    }

    fn read_exact(&mut self, bytes: &mut [u8]) -> Result<()> {
        let start = self.position;
        let Some(recorded) = self.data[start..].get(..bytes.len()) else {
            self.position = self.data.len();
            self.eof = true;
            return Err(ErrorKind::UnexpectedEof.into());
        };
        self.position += bytes.len();
        let mismatch = if self.is_validating { bytes.iter().zip(recorded).position(|(a, b)| a != b) } else { None };
        let current = mismatch.map(|i| bytes[i]);
        bytes.copy_from_slice(recorded);
        match mismatch.zip(current) {
            None => Ok(()),
            Some((i, current)) => Err(Error::new(
                ErrorKind::InvalidData,
                format!(
                    "Mismatch reading {} bytes at {start}, offset {i}: {current:02X} -> {:02X}",
                    bytes.len(),
                    bytes[i]
                ),
            )),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn end_of_the_data() {
        let mut recorder = StateRecorder::default();
        recorder.write_all(&[1, 2]).unwrap();
        recorder.read_exact(&mut [0; 2]).unwrap();
        assert!(!recorder.is_eof());
        assert_eq!(recorder.read(&mut [0]).unwrap(), 0);
        assert!(recorder.is_eof());
        recorder.rewind();
        assert!(!recorder.is_eof());
        assert!(recorder.read_exact(&mut [0; 3]).is_err());
        assert!(recorder.is_eof());
        recorder.clear();
        assert!(!recorder.is_eof());
    }
}
