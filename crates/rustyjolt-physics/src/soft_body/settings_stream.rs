// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::soft_body::SoftBodySharedSettings;
use crate::{IDToMaterialMap, MaterialToIDMap};
use rustyjolt_stream::{BinaryState, IDToObjectMap, ObjectToIDMap, StreamIn};
use std::io::{Result, Write};
use std::sync::Arc;

/// The numbers of the shared settings that were saved.
pub type SharedSettingsToIDMap = ObjectToIDMap<SoftBodySharedSettings>;
/// The shared settings that were restored.
pub type IDToSharedSettingsMap = IDToObjectMap<SoftBodySharedSettings>;

/// Without the materials.
impl BinaryState for SoftBodySharedSettings {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        todo!()
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        todo!()
    }
}

impl SoftBodySharedSettings {
    /// Saves the settings and their materials. With the same maps, more settings can go into the same stream without
    /// duplicates.
    pub fn save_with_materials(
        self: &Arc<Self>,
        stream: &mut dyn Write,
        settings: &mut SharedSettingsToIDMap,
        materials: &mut MaterialToIDMap,
    ) -> Result<()> {
        todo!()
    }

    /// Restores settings of [`Self::save_with_materials`]. `None` is a null reference. C++ calls it
    /// `sRestoreWithMaterials`.
    pub fn restore_with_materials(
        stream: &mut StreamIn,
        settings: &mut IDToSharedSettingsMap,
        materials: &mut IDToMaterialMap,
    ) -> Result<Option<Arc<Self>>> {
        todo!()
    }
}
