// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::shared_settings::UpdateGroup;
use crate::soft_body::{Skinned, SoftBodyError, SoftBodySharedSettings};
use rustyjolt_math::LARGE_FLOAT;

/// The most vertices of a group that runs in parallel. C++: `SoftBodyUpdateContext::cVertexConstraintBatch`.
const MAX_GROUP_VERTICES: usize = 256;

impl SoftBodySharedSettings {
    /// Checks that a soft body can use the settings: the indices, the groups of `optimize` and the numbers. C++ does not
    /// check this.
    pub fn validate(&self) -> Result<(), SoftBodyError> {
        self.validate_values()?;
        self.validate_groups()
    }

    /// Each index is in range, and no number can give a value that is not finite without a cause in the simulation.
    fn validate_values(&self) -> Result<(), SoftBodyError> {
        let vertex = |v: &u32| (*v as usize) < self.vertices.len();
        let rod = |r: &u32| (*r as usize) < self.rod_stretch_shear_constraints.len();
        if self.vertices.is_empty() {
            return Err(SoftBodyError("No vertices".into()));
        }
        each(&self.vertices, "Vertex", |v| {
            let (p, u, w) = (v.position, v.velocity, v.inv_mass);
            // The broad phase has no place for a larger position, and a larger velocity makes one
            [p.x, p.y, p.z].iter().all(|x| x.abs() <= LARGE_FLOAT)
                && [u.x, u.y, u.z].iter().all(|x| x.abs() <= LARGE_FLOAT)
                // The mass of a dynamic vertex must be finite
                && (w == 0.0 || w > 0.0 && w.is_finite() && w.recip().is_finite())
        })?;
        each(&self.faces, "Face", |f| {
            f.vertex.iter().all(vertex) && (f.material_index as usize) < self.materials.len()
        })?;
        each(&self.edge_constraints, "Edge", |e| {
            e.vertex.iter().all(vertex) && e.rest_length.is_finite() && e.compliance >= 0.0
        })?;
        each(&self.dihedral_bend_constraints, "Dihedral bend constraint", |b| {
            b.vertex.iter().all(vertex) && b.initial_angle.is_finite() && b.compliance >= 0.0
        })?;
        each(&self.volume_constraints, "Volume constraint", |v| {
            v.vertex.iter().all(vertex) && v.six_rest_volume.is_finite() && v.compliance >= 0.0
        })?;
        each(&self.skinned_constraints, "Skinned constraint", |s| self.is_valid_skinned(s))?;
        each(&self.skinned_constraint_normals, "Skinned constraint normal", |&f| (f as usize) < self.faces.len())?;
        each(&self.inv_bind_matrices, "Inverse bind matrix", |b| {
            (0..4).all(|r| (0..4).all(|c| b.inv_bind[(r, c)].is_finite()))
        })?;
        each(&self.lra_constraints, "LRA constraint", |l| l.vertex.iter().all(vertex) && !l.max_distance.is_nan())?;
        each(&self.rod_stretch_shear_constraints, "Rod stretch shear constraint", |r| {
            r.vertex.iter().all(vertex)
                && r.length.is_finite()
                && r.inv_mass >= 0.0
                && r.inv_mass.is_finite()
                && r.compliance >= 0.0
                // Zero until `calculate_rod_properties`, and not a number for a rod without a length
                && r.bishop.is_normalized(1.0e-5)
        })?;
        each(&self.rod_bend_twist_constraints, "Rod bend twist constraint", |r| {
            let q = r.omega0.get_xyzw();
            // Zero or a unit quaternion in C++. A large value overflows.
            r.rod.iter().all(rod) && r.compliance >= 0.0 && (0..4).all(|i| q[i].abs() <= 1.00001)
        })
    }

    fn is_valid_skinned(&self, s: &Skinned) -> bool {
        // The first weight of 0 ends the list, so the indices after it are not used
        let mut weights = s.weights.iter().take_while(|w| w.weight != 0.0);
        let (start, num) = ((s.normal_info & 0xff_ffff) as usize, (s.normal_info >> 24) as usize);
        (s.vertex as usize) < self.vertices.len()
            && weights.all(|w| (w.inv_bind_index as usize) < self.inv_bind_matrices.len() && w.weight.is_finite())
            && start + num <= self.skinned_constraint_normals.len()
            && !s.max_distance.is_nan()
            && s.back_stop_distance > f32::NEG_INFINITY
            && s.back_stop_radius.is_finite()
    }

    /// The groups that run in parallel share no vertex and no rod. All indices must be in range.
    fn validate_groups(&self) -> Result<(), SoftBodyError> {
        let error = |text: &'static str| Err(SoftBodyError(text.into()));
        let Some((_, parallel)) = self.update_groups.split_last() else {
            return error("`optimize` has not run");
        };
        // `optimize` gives each of these groups more than half of the maximum. This limits the memory of a soft body.
        if parallel.len() > self.vertices.len() / (MAX_GROUP_VERTICES / 2 + 1) {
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
