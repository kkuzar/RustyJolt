// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::shared_settings::UpdateGroup;
use crate::soft_body::{Skinned, SoftBodyError, SoftBodySharedSettings};

/// The most vertices of a group that runs in parallel. C++: `SoftBodyUpdateContext::cVertexConstraintBatch`.
const MAX_GROUP_VERTICES: usize = 256;

/// A soft body has a chunk of memory for each parallel group. C++ has no limit.
const MAX_SMALL_GROUPS: usize = 1024;

impl SoftBodySharedSettings {
    /// Checks that a soft body can use the settings: the indices, the groups of `optimize` and the numbers. C++ does not
    /// check this. What C++ calculates with a defined result is accepted, also when it has no physical meaning.
    ///
    /// The number of parallel groups has a limit that C++ does not have, because each needs memory: the number of vertices
    /// up to 1024, or a 129th of it if that is more. `optimize` never makes more.
    pub fn validate(&self) -> Result<(), SoftBodyError> {
        if self.vertices.is_empty() {
            return Err(SoftBodyError("No vertices".into()));
        }
        self.validate_indices()?;
        self.validate_numbers()?;
        self.validate_groups()
    }

    /// Each index is in range, which is what makes restored settings safe to hold.
    pub(super) fn validate_indices(&self) -> Result<(), SoftBodyError> {
        let vertex = |v: &u32| (*v as usize) < self.vertices.len();
        let rod = |r: &u32| (*r as usize) < self.rod_stretch_shear_constraints.len();
        each(&self.faces, "Face", |f| {
            f.vertex.iter().all(vertex) && (f.material_index as usize) < self.materials.len()
        })?;
        each(&self.edge_constraints, "Edge", |e| e.vertex.iter().all(vertex))?;
        each(&self.dihedral_bend_constraints, "Dihedral bend constraint", |b| b.vertex.iter().all(vertex))?;
        each(&self.volume_constraints, "Volume constraint", |v| v.vertex.iter().all(vertex))?;
        each(&self.skinned_constraints, "Skinned constraint", |s| self.has_valid_indices(s))?;
        each(&self.skinned_constraint_normals, "Skinned constraint normal", |&f| (f as usize) < self.faces.len())?;
        each(&self.lra_constraints, "LRA constraint", |l| l.vertex.iter().all(vertex))?;
        each(&self.rod_stretch_shear_constraints, "Rod stretch shear constraint", |r| r.vertex.iter().all(vertex))?;
        each(&self.rod_bend_twist_constraints, "Rod bend twist constraint", |r| r.rod.iter().all(rod))
    }

    /// No number is one that gives a value that is not a number at the start of the simulation.
    fn validate_numbers(&self) -> Result<(), SoftBodyError> {
        each(&self.vertices, "Vertex", |v| {
            let (p, u, w) = (v.position, v.velocity, v.inv_mass);
            [p.x, p.y, p.z, u.x, u.y, u.z, w].iter().all(|x| x.is_finite())
                // The mass of a dynamic vertex must be finite
                && (w <= 0.0 || w.recip().is_finite())
        })?;
        // An infinite compliance on an edge without a length gives a value that is not a number, as in C++
        each(&self.edge_constraints, "Edge", |e| e.rest_length.is_finite() && !e.compliance.is_nan())?;
        each(&self.dihedral_bend_constraints, "Dihedral bend constraint", |b| {
            b.initial_angle.is_finite() && !b.compliance.is_nan()
        })?;
        each(&self.volume_constraints, "Volume constraint", |v| {
            v.six_rest_volume.is_finite() && !v.compliance.is_nan()
        })?;
        each(&self.skinned_constraints, "Skinned constraint", |s| {
            s.weights.iter().take_while(|w| w.weight != 0.0).all(|w| w.weight.is_finite())
                && !s.max_distance.is_nan()
                && s.back_stop_distance > f32::NEG_INFINITY
                && s.back_stop_radius.is_finite()
        })?;
        each(&self.inv_bind_matrices, "Inverse bind matrix", |b| {
            (0..4).all(|r| (0..4).all(|c| b.inv_bind[(r, c)].is_finite()))
        })?;
        each(&self.lra_constraints, "LRA constraint", |l| !l.max_distance.is_nan())?;
        each(&self.rod_stretch_shear_constraints, "Rod stretch shear constraint", |r| {
            r.length.is_finite()
                && r.inv_mass.is_finite()
                && !r.compliance.is_nan()
                // C++ normalizes the rotation of the rod, which fails for the zero of a new rod
                && r.bishop.length_sq().is_normal()
        })?;
        each(&self.rod_bend_twist_constraints, "Rod bend twist constraint", |r| {
            let q = r.omega0.get_xyzw();
            !r.compliance.is_nan() && (0..4).all(|i| q[i].is_finite())
        })
    }

    fn has_valid_indices(&self, s: &Skinned) -> bool {
        // The first weight of 0 ends the list, so the indices after it are not used
        let mut weights = s.weights.iter().take_while(|w| w.weight != 0.0);
        let (start, num) = ((s.normal_info & 0xff_ffff) as usize, (s.normal_info >> 24) as usize);
        (s.vertex as usize) < self.vertices.len()
            && weights.all(|w| (w.inv_bind_index as usize) < self.inv_bind_matrices.len())
            && start + num <= self.skinned_constraint_normals.len()
    }

    /// The groups that run in parallel share no vertex and no rod. All indices must be in range.
    fn validate_groups(&self) -> Result<(), SoftBodyError> {
        let error = |text: &'static str| Err(SoftBodyError(text.into()));
        let Some((_, parallel)) = self.update_groups.split_last() else {
            return error("`optimize` has not run");
        };
        // `optimize` gives each of these groups more than half of the maximum. Other groups can be smaller, but a group
        // that does something has a vertex of its own.
        let vertices = self.vertices.len();
        if parallel.len() > vertices.min(MAX_SMALL_GROUPS).max(vertices / (MAX_GROUP_VERTICES / 2 + 1)) {
            return error("Too many groups");
        }
        let ends = |g: &UpdateGroup| {
            [
                g.edge_end_index,
                g.lra_end_index,
                g.rod_stretch_shear_end_index,
                g.rod_bend_twist_end_index,
                g.dihedral_bend_end_index,
                g.volume_end_index,
                g.skinned_end_index,
            ]
            .map(|end| end as usize)
        };
        let lengths = [
            self.edge_constraints.len(),
            self.lra_constraints.len(),
            self.rod_stretch_shear_constraints.len(),
            self.rod_bend_twist_constraints.len(),
            self.dihedral_bend_constraints.len(),
            self.volume_constraints.len(),
            self.skinned_constraints.len(),
        ];
        let mut previous = [0; 7];
        for group in &self.update_groups {
            let end = ends(group);
            if (0..7).any(|i| end[i] < previous[i] || end[i] > lengths[i]) {
                return error("The end indices of the groups go down or past the end of a list");
            }
            previous = end;
        }
        if previous != lengths {
            return error("The groups end before the end of a list");
        }

        // The group of each vertex, plus 1
        let mut owner = vec![0; self.vertices.len()];
        let mut start = [0; 7];
        for (group, number) in parallel.iter().zip(1_usize..) {
            let end = ends(group);
            let [edges, lra, rods, bend_twist, dihedral, volume, skinned] = std::array::from_fn(|i| start[i]..end[i]);
            let vertices = (self.edge_constraints[edges].iter().flat_map(|c| c.vertex))
                .chain(self.lra_constraints[lra].iter().flat_map(|c| c.vertex))
                .chain(self.rod_stretch_shear_constraints[rods.clone()].iter().flat_map(|c| c.vertex))
                .chain(self.dihedral_bend_constraints[dihedral].iter().flat_map(|c| c.vertex))
                .chain(self.volume_constraints[volume].iter().flat_map(|c| c.vertex))
                .chain(self.skinned_constraints[skinned].iter().map(|c| c.vertex));
            let mut count = 0;
            for v in vertices {
                let owner = &mut owner[v as usize];
                if *owner != number {
                    if *owner != 0 {
                        return error("Two parallel groups share a vertex");
                    }
                    *owner = number;
                    count += 1;
                }
            }
            if count > MAX_GROUP_VERTICES {
                return error("A parallel group has more than 256 vertices");
            }
            // A group has the states of its own rods only
            let outside = |r: &u32| !rods.contains(&(*r as usize));
            if self.rod_bend_twist_constraints[bend_twist].iter().any(|c| c.rod.iter().any(outside)) {
                return error("A parallel group bends a rod of another group");
            }
            start = end;
        }
        Ok(())
    }
}

/// An error with the index of the first element that is not valid.
fn each<T>(list: &[T], name: &str, is_valid: impl Fn(&T) -> bool) -> Result<(), SoftBodyError> {
    match list.iter().position(|element| !is_valid(element)) {
        Some(i) => Err(SoftBodyError(format!("{name} {i} is not valid").into())),
        None => Ok(()),
    }
}
