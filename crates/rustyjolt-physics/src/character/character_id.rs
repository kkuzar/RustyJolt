// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::Hash;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};
// Not from `rustyjolt_core::sync`: the atomics of loom cannot be static
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

static NEXT: AtomicU32 = AtomicU32::new(1);

/// The number of a character, to sort contacts and to find removed characters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct CharacterID(u32);

impl CharacterID {
    /// The ID of no character, also the default. C++ calls it `cInvalidCharacterID`.
    pub const INVALID: Self = Self(u32::MAX);

    /// An ID with this value. Do not use a value twice.
    pub const fn new(id: u32) -> Self {
        Self(id)
    }

    /// The number.
    pub const fn get_value(self) -> u32 {
        self.0
    }

    /// If this is [`INVALID`](Self::INVALID).
    pub const fn is_invalid(self) -> bool {
        self.0 == u32::MAX
    }

    /// The next free ID, which [`CharacterVirtualSettings::default`](crate::CharacterVirtualSettings) takes.
    pub fn next_character_id() -> Self {
        loop {
            let next = Self(NEXT.fetch_add(1, Relaxed));
            if !next.is_invalid() {
                return next;
            }
        }
    }

    /// Sets the next free ID, to repeat a simulation after all characters are gone.
    pub fn set_next_character_id(next: u32) {
        NEXT.store(next, Relaxed);
    }
}

impl Default for CharacterID {
    fn default() -> Self {
        Self::INVALID
    }
}

impl Hash for CharacterID {
    fn get_hash(&self) -> u64 {
        self.0.get_hash()
    }
}

impl BinaryState for CharacterID {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.0.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.0.restore_binary_state(stream)
    }
}
