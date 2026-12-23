// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{SoftBodyError, SoftBodySharedSettings};
use std::collections::BTreeMap;

impl SoftBodySharedSettings {
    /// Finds the faces that give the normal of each skinned vertex. It gives no error.
    pub fn calculate_skinned_constraint_normals(&mut self) -> Result<(), SoftBodyError> {
        self.skinned_constraint_normals.clear();

        // The faces that have only skinned corners, for each of these corners, in the order of their indices
        let mut connected: BTreeMap<u32, Vec<u32>> =
            self.skinned_constraints.iter().map(|s| (s.vertex, Vec::new())).collect();
        for (i, f) in self.faces.iter().enumerate() {
            if f.vertex.iter().all(|v| connected.contains_key(v)) {
                for v in &f.vertex {
                    if let Some(faces) = connected.get_mut(v)
                        && faces.last() != Some(&(i as u32))
                    {
                        faces.push(i as u32);
                    }
                }
            }
        }

        for s in &mut self.skinned_constraints {
            let faces = connected.get(&s.vertex).map_or(&[][..], Vec::as_slice);
            let (start, num) = (self.skinned_constraint_normals.len(), faces.len());
            self.skinned_constraint_normals.extend_from_slice(faces);
            // C++ packs the start in 24 bits and the number in 8, and only asserts that both fit. The bits that do not fit
            // are lost or go into the number: from 256 faces some do not count. No index goes out of range.
            s.normal_info = if num == 0 { 0 } else { (start as u32).wrapping_add((num as u32) << 24) };
        }
        Ok(())
    }
}

#[cfg(all(test, not(loom), not(feature = "object-layer-32")))]
mod tests {
    use crate::soft_body::{Face, Skinned, SoftBodySharedSettings};
    use rustyjolt_testkit::Golden;

    /// See `oracle/src/PhysSoftBodyConstraints.cpp`. The list of faces is private, so this test is here.
    #[test]
    fn golden_skinned_normals() {
        Golden::load("phys.soft_body_skinned_normals").check("normals", |i, o| {
            i.u32(); // The seed of the oracle
            let faces = (0..i.u32()).map(|_| Face::new(i.u32(), i.u32(), i.u32(), 0)).collect();
            let skinned_constraints = (0..i.u32()).map(|_| Skinned::new(i.u32(), 1.0, 1.0, 1.0)).collect();
            let mut settings = SoftBodySharedSettings { faces, skinned_constraints, ..Default::default() };
            for _ in 0..2 {
                settings.calculate_skinned_constraint_normals().unwrap();
                o.u32(settings.skinned_constraint_normals.len() as u32);
                o.u32s(&settings.skinned_constraint_normals);
                settings.skinned_constraints.iter().for_each(|s| o.u32(s.normal_info));
                settings.faces.truncate(settings.faces.len() / 2);
            }
        });
    }
}
