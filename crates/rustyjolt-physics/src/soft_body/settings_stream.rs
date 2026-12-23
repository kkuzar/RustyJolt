// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::shared_settings::UpdateGroup;
use crate::soft_body::{
    DihedralBend, Edge, Face, InvBind, LRA, RodBendTwist, RodStretchShear, SkinWeight, Skinned, SoftBodySharedSettings,
    SoftBodySharedSettingsVertex, Volume,
};
use crate::{IDToMaterialMap, MaterialToIDMap};
use rustyjolt_stream::{
    BinaryState, IDToObjectMap, ObjectToIDMap, StreamIn, binary_state, restore_object_array, save_object_array,
};
use std::io::{Error, ErrorKind, Result, Write};
use std::sync::Arc;

/// The numbers of the shared settings that were saved.
pub type SharedSettingsToIDMap = ObjectToIDMap<SoftBodySharedSettings>;
/// The shared settings that were restored.
pub type IDToSharedSettingsMap = IDToObjectMap<SoftBodySharedSettings>;

/// The number of a null reference.
const NULL: u32 = !0;

// C++ writes the first lists as they are in memory and the last three field by field, because these have padding. Both
// give the fields in this order.
binary_state!(SoftBodySharedSettingsVertex { position, velocity, inv_mass });
binary_state!(Face { vertex, material_index });
binary_state!(Edge { vertex, rest_length, compliance });
binary_state!(DihedralBend { vertex, compliance, initial_angle });
binary_state!(Volume { vertex, six_rest_volume, compliance });
binary_state!(SkinWeight { inv_bind_index, weight });
binary_state!(Skinned { vertex, weights, max_distance, back_stop_distance, back_stop_radius, normal_info });
binary_state!(LRA { vertex, max_distance });
binary_state!(UpdateGroup {
    edge_end_index,
    lra_end_index,
    rod_stretch_shear_end_index,
    rod_bend_twist_end_index,
    dihedral_bend_end_index,
    volume_end_index,
    skinned_end_index,
});
binary_state!(RodStretchShear { vertex, length, inv_mass, compliance, bishop });
binary_state!(RodBendTwist { rod, compliance, omega0 });
binary_state!(InvBind { joint_index, inv_bind });

/// Without the materials. Restoring does not check anything: [`SoftBodySharedSettings::validate`] does, and it must pass
/// before a body uses the settings.
impl BinaryState for SoftBodySharedSettings {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.vertices.save_binary_state(stream)?;
        self.faces.save_binary_state(stream)?;
        self.edge_constraints.save_binary_state(stream)?;
        self.dihedral_bend_constraints.save_binary_state(stream)?;
        self.volume_constraints.save_binary_state(stream)?;
        self.skinned_constraints.save_binary_state(stream)?;
        self.skinned_constraint_normals.save_binary_state(stream)?;
        self.lra_constraints.save_binary_state(stream)?;
        self.update_groups.save_binary_state(stream)?;
        self.rod_stretch_shear_constraints.save_binary_state(stream)?;
        self.rod_bend_twist_constraints.save_binary_state(stream)?;
        self.inv_bind_matrices.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        // C++ keeps this cache, which then can belong to other vertices
        self.closest_kinematic = Vec::new();
        self.vertices.restore_binary_state(stream)?;
        self.faces.restore_binary_state(stream)?;
        self.edge_constraints.restore_binary_state(stream)?;
        self.dihedral_bend_constraints.restore_binary_state(stream)?;
        self.volume_constraints.restore_binary_state(stream)?;
        self.skinned_constraints.restore_binary_state(stream)?;
        self.skinned_constraint_normals.restore_binary_state(stream)?;
        self.lra_constraints.restore_binary_state(stream)?;
        self.update_groups.restore_binary_state(stream)?;
        self.rod_stretch_shear_constraints.restore_binary_state(stream)?;
        self.rod_bend_twist_constraints.restore_binary_state(stream)?;
        self.inv_bind_matrices.restore_binary_state(stream)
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
        let new_id = settings.len() as u32;
        let id = settings.entry(Arc::as_ptr(self).cast()).or_insert_with(|| (new_id, self.clone())).0;
        id.save_binary_state(stream)?;
        if id != new_id {
            return Ok(());
        }
        self.save_binary_state(stream)?;
        save_object_array(&self.materials, Some(materials), stream)
    }

    /// Restores settings of [`Self::save_with_materials`]. `None` is a null reference. C++ calls it
    /// `sRestoreWithMaterials`. Unlike C++ it is an error when an index is out of range. The settings can still be ones
    /// that [`Self::validate`] refuses, for example before `optimize`.
    pub fn restore_with_materials(
        stream: &mut StreamIn,
        settings: &mut IDToSharedSettingsMap,
        materials: &mut IDToMaterialMap,
    ) -> Result<Option<Arc<Self>>> {
        let mut id = NULL;
        id.restore_binary_state(stream)?;
        if id == NULL {
            return Ok(None);
        }
        if let Some(known) = settings.get(id as usize) {
            return Ok(Some(known.clone()));
        }
        if id as usize != settings.len() {
            return Err(Error::new(ErrorKind::InvalidData, "Shared settings number out of order"));
        }
        let mut new = Self::default();
        new.restore_binary_state(stream)?;
        new.materials = restore_object_array(materials, stream)?;
        new.validate_indices().map_err(|error| Error::new(ErrorKind::InvalidData, error))?;
        let new = Arc::new(new);
        settings.push(new.clone());
        Ok(Some(new))
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;

    /// The fields of a group that the public fields cannot show, in the order of C++.
    #[test]
    fn group_and_normals_order() {
        let settings = SoftBodySharedSettings {
            skinned_constraint_normals: vec![8, 9],
            update_groups: vec![UpdateGroup {
                edge_end_index: 1,
                lra_end_index: 2,
                rod_stretch_shear_end_index: 3,
                rod_bend_twist_end_index: 4,
                dihedral_bend_end_index: 5,
                volume_end_index: 6,
                skinned_end_index: 7,
            }],
            ..Default::default()
        };
        let mut bytes = Vec::new();
        settings.save_binary_state(&mut bytes).unwrap();
        let words = [0, 0, 0, 0, 0, 0, 2, 8, 9, 0, 1, 1, 2, 3, 4, 5, 6, 7, 0, 0, 0];
        assert_eq!(bytes, words.map(u32::to_le_bytes).concat());

        let mut restored = SoftBodySharedSettings::default();
        restored.closest_kinematic.push(Default::default());
        restored.restore_binary_state(&mut StreamIn::without_factory(&mut bytes.as_slice())).unwrap();
        assert!(restored.closest_kinematic.is_empty());
        assert_eq!(restored.update_groups, settings.update_groups);
        assert_eq!(restored.skinned_constraint_normals, [8, 9]);
    }
}
