// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::HairSettings;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// With all members that `init` has calculated. Restoring calls [`HairSettings::validate`].
impl BinaryState for HairSettings {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        todo!()
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        todo!()
    }
}
