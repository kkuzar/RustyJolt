// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::shared_settings::{ClosestKinematic, UpdateGroup};
use crate::soft_body::{OptimizationResults, SoftBodyError, SoftBodySharedSettings};
use rustyjolt_core::{binary_heap_pop, binary_heap_push, quick_sort};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Vec3, std_min};

/// The number of vertices of a group. C++: `SoftBodyUpdateContext::cVertexConstraintBatch`.
const BATCH: usize = 256;

/// The group of a vertex that has none yet.
const NONE: usize = usize::MAX;

/// The constraint lists of a group, in the order of the fields of `UpdateGroup`.
type Group = [Vec<u32>; 7];

fn error(message: &'static str) -> SoftBodyError {
    SoftBodyError(message.into())
}

/// For each vertex the vertices that constraints connect to it, with the number of connections.
fn connectivity(settings: &SoftBodySharedSettings) -> Result<Vec<Vec<(u32, u32)>>, SoftBodyError> {
    let mut connectivity = vec![Vec::<(u32, u32)>::new(); settings.vertices.len()];
    let mut add = |mut v1: u32, mut v2: u32| {
        if v1.max(v2) as usize >= connectivity.len() {
            return Err(error("A constraint has a vertex that does not exist"));
        }
        for _ in 0..2 {
            let list = &mut connectivity[v1 as usize];
            match list.iter_mut().find(|c| c.0 == v2) {
                Some(c) => c.1 += 1,
                None => list.push((v2, 1)),
            }
            std::mem::swap(&mut v1, &mut v2);
        }
        Ok(())
    };
    for c in &settings.edge_constraints {
        add(c.vertex[0], c.vertex[1])?;
    }
    for c in &settings.lra_constraints {
        add(c.vertex[0], c.vertex[1])?;
    }
    let rods = &settings.rod_stretch_shear_constraints;
    for c in rods {
        add(c.vertex[0], c.vertex[1])?;
    }
    for c in &settings.rod_bend_twist_constraints {
        let rod = |i: usize| rods.get(c.rod[i] as usize).ok_or_else(|| error("A rod that does not exist"));
        let (a, b) = (rod(0)?.vertex, rod(1)?.vertex);
        add(a[0], b[0])?;
        add(a[1], b[0])?;
        add(a[0], b[1])?;
        add(a[1], b[1])?;
    }
    let tetrahedra = settings.dihedral_bend_constraints.iter().map(|c| c.vertex);
    for v in tetrahedra.chain(settings.volume_constraints.iter().map(|c| c.vertex)) {
        for (a, b) in [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)] {
            add(v[a], v[b])?;
        }
    }
    // Skinned constraints only update 1 vertex
    if settings.skinned_constraints.iter().any(|c| c.vertex as usize >= connectivity.len()) {
        return Err(error("A skinned constraint has a vertex that does not exist"));
    }
    Ok(connectivity)
}

/// Fills groups of vertices greedily. Returns the group of each vertex and the number of parallel groups.
fn group_vertices(positions: &[Vec3], connectivity: &[Vec<(u32, u32)>]) -> (Vec<usize>, usize) {
    let mut group_of = vec![NONE; positions.len()];
    let mut current_group_index = 0;
    let mut current_group = Vec::<usize>::new();
    loop {
        let mut bounds = AABox::default();
        for (i, &p) in positions.iter().enumerate() {
            if group_of[i] == NONE {
                bounds.encapsulate(p);
            }
        }
        // Invalid bounds: there are no ungrouped vertices
        if !bounds.is_valid() {
            break;
        }

        let size = bounds.get_size();
        let max_axis = size.get_highest_component_index();
        let mut min_axis = size.get_lowest_component_index();
        if min_axis == max_axis {
            min_axis = (min_axis + 1) % 3;
        }
        let mid_axis = 3 - min_axis - max_axis;

        // Start with the vertex that has the lowest value on the longest axis
        let key = |p: Vec3| (p[max_axis], p[mid_axis], p[min_axis]);
        let mut current = (NONE, Vec3::replicate(f32::MAX));
        for (i, &p) in positions.iter().enumerate() {
            if group_of[i] == NONE && key(p) < key(current.1) {
                current = (i, p);
            }
        }
        if current.0 == NONE {
            break;
        }
        current_group.push(current.0);
        group_of[current.0] = current_group_index;

        loop {
            // Find the vertex that has the most connections to the group, then the closest one to its first vertex
            let mut best = (NONE, 0, f32::MAX);
            for &member in &current_group {
                for &(v, _) in &connectivity[member] {
                    let v = v as usize;
                    if group_of[v] != NONE {
                        continue;
                    }
                    let mut connections = 0_u32;
                    for &(other, count) in &connectivity[v] {
                        if group_of[other as usize] == current_group_index {
                            connections = connections.wrapping_add(count);
                        }
                    }
                    let distance_sq = (positions[v] - positions[current_group[0]]).length_sq();
                    if best.0 == NONE || connections > best.1 || (connections == best.1 && distance_sq < best.2) {
                        best = (v, connections, distance_sq);
                    }
                }
            }
            let best = best.0;
            if best != NONE {
                current_group.push(best);
                group_of[best] = current_group_index;
            }

            // The group is full, or half full without a connected vertex
            if current_group.len() >= BATCH || (current_group.len() > BATCH / 2 && best == NONE) {
                current_group.clear();
                current_group_index += 1;
                break;
            }
            // Without a connected vertex a new start vertex is needed
            if best == NONE {
                break;
            }
        }
    }

    // A last group of more than half a batch stays separate, else it joins the non parallel group
    if current_group.len() > BATCH / 2 {
        current_group_index += 1;
    }
    (group_of, current_group_index)
}

/// Puts constraint `i` into the group of its vertices, or into the last group when they are in different ones.
fn assign<const N: usize>(
    groups: &mut [Group],
    group_of: &[usize],
    kind: usize,
    constraints: impl Iterator<Item = [u32; N]>,
) -> Result<(), SoftBodyError> {
    for (i, vertices) in constraints.enumerate() {
        let of = vertices.map(|v| group_of[v as usize]);
        if of.contains(&NONE) {
            return Err(error("A vertex with a position of f32::MAX cannot be grouped"));
        }
        let group = if of.iter().all(|&g| g == of[0]) { of[0] } else { groups.len() - 1 };
        groups[group][kind].push(i as u32);
    }
    Ok(())
}

/// Sorts indices by a key, then by the index.
fn sort_by<K: PartialOrd>(list: &mut [u32], key: impl Fn(u32) -> K) {
    quick_sort(list, |&a, &b| (key(a), a) < (key(b), b));
}

/// Moves the constraints into the order of the groups. Returns for each old index the new one.
fn reorder<T: Copy>(constraints: &mut Vec<T>, groups: &[Group], kind: usize) -> Vec<u32> {
    let old = std::mem::take(constraints);
    let mut remap = vec![u32::MAX; old.len()];
    constraints.reserve(old.len());
    for &i in groups.iter().flat_map(|g| &g[kind]) {
        remap[i as usize] = constraints.len() as u32;
        constraints.push(old[i as usize]);
    }
    remap
}

// TEMPORARY until S1 is merged: `calculate_closest_kinematic` belongs to `create_constraints.rs`.
impl SoftBodySharedSettings {
    pub(super) fn calculate_closest_kinematic(&mut self) {
        if !self.closest_kinematic.is_empty() {
            return;
        }
        self.closest_kinematic.resize(self.vertices.len(), ClosestKinematic::default());
        let mut connectivity = vec![Vec::new(); self.vertices.len()];
        let edges = self.edge_constraints.iter().map(|c| c.vertex);
        for [a, b] in edges.chain(self.rod_stretch_shear_constraints.iter().map(|c| c.vertex)) {
            connectivity[a as usize].push(b);
            connectivity[b as usize].push(a);
        }
        // Dijkstra, starting at all kinematic vertices
        let farther = |a: &(u32, f32), b: &(u32, f32)| a.1 > b.1;
        let mut to_visit = Vec::new();
        for (v, vertex) in self.vertices.iter().enumerate() {
            if vertex.inv_mass == 0.0 {
                self.closest_kinematic[v] = ClosestKinematic { vertex: v as u32, hops: 0, distance: 0.0 };
                to_visit.push((v as u32, 0.0));
                binary_heap_push(&mut to_visit, farther);
            }
        }
        while !to_visit.is_empty() {
            binary_heap_pop(&mut to_visit, farther);
            let Some((current, distance)) = to_visit.pop() else { break };
            let from = self.closest_kinematic[current as usize];
            let position = Vec3::from(self.vertices[current as usize].position);
            for &v in &connectivity[current as usize] {
                let new_distance = distance + (Vec3::from(self.vertices[v as usize].position) - position).length();
                let closest = &mut self.closest_kinematic[v as usize];
                if new_distance < closest.distance {
                    *closest = ClosestKinematic { vertex: from.vertex, hops: from.hops + 1, distance: new_distance };
                    to_visit.push((v, new_distance));
                    binary_heap_push(&mut to_visit, farther);
                }
            }
        }
    }

    /// Puts the constraints into groups that can run in parallel. The indices of the constraints change.
    ///
    /// The last group does not run in parallel with the others. Positions that are not finite and indices out of range
    /// give an error; then the constraints do not change.
    pub fn optimize(&mut self) -> Result<OptimizationResults, SoftBodyError> {
        self.update_groups.clear();

        if self.vertices.iter().any(|v| ![v.position.x, v.position.y, v.position.z].into_iter().all(f32::is_finite)) {
            return Err(error("A position is not finite"));
        }
        // C++ reads past the end of its cache when vertices were added after `create_constraints`
        if !self.closest_kinematic.is_empty() && self.closest_kinematic.len() < self.vertices.len() {
            return Err(error("Vertices were added after create_constraints"));
        }
        let connectivity = connectivity(self)?;
        let positions: Vec<Vec3> = self.vertices.iter().map(|v| Vec3::from(v.position)).collect();
        let (group_of, num_parallel) = group_vertices(&positions, &connectivity);

        let mut groups = vec![Group::default(); num_parallel + 1];
        let rods = &self.rod_stretch_shear_constraints;
        assign(&mut groups, &group_of, 0, self.edge_constraints.iter().map(|c| c.vertex))?;
        assign(&mut groups, &group_of, 1, self.lra_constraints.iter().map(|c| c.vertex))?;
        assign(&mut groups, &group_of, 2, rods.iter().map(|c| c.vertex))?;
        let bend_twist = self.rod_bend_twist_constraints.iter().map(|c| {
            let [[a, b], [c, d]] = c.rod.map(|r| rods[r as usize].vertex);
            [a, b, c, d]
        });
        assign(&mut groups, &group_of, 3, bend_twist)?;
        assign(&mut groups, &group_of, 4, self.dihedral_bend_constraints.iter().map(|c| c.vertex))?;
        assign(&mut groups, &group_of, 5, self.volume_constraints.iter().map(|c| c.vertex))?;
        assign(&mut groups, &group_of, 6, self.skinned_constraints.iter().map(|c| [c.vertex]))?;

        // The parallel groups from big to small, so that the big ones start first
        let size = |g: &Group| g.iter().map(|list| list.len() as u32).sum::<u32>();
        quick_sort(&mut groups[..num_parallel], |a, b| size(a) > size(b));

        self.calculate_closest_kinematic();
        let closest = &self.closest_kinematic;
        let distance = |vertices: &[u32]| {
            vertices.iter().map(|&v| closest[v as usize].distance).reduce(std_min).unwrap_or(f32::MAX)
        };

        for group in &mut groups {
            let [edges, lra, stretch_shear, bend_twist, dihedral, volume, skinned] = group;
            sort_by(edges, |i| {
                let c = &self.edge_constraints[i as usize];
                (distance(&c.vertex), c.get_min_vertex_index())
            });
            // The longest first, so that the shortest has the most influence
            sort_by(lra, |i| {
                let c = &self.lra_constraints[i as usize];
                (-c.max_distance, c.get_min_vertex_index())
            });
            let rods = &self.rod_stretch_shear_constraints;
            sort_by(stretch_shear, |i| {
                let c = &rods[i as usize];
                let [a, b] = c.vertex.map(|v| closest[v as usize].vertex);
                (distance(&c.vertex), a.min(b), c.get_min_vertex_index())
            });
            // Hops, not distance, because of the interleaving below
            sort_by(bend_twist, |i| {
                let [a, b] = self.rod_bend_twist_constraints[i as usize].rod.map(|r| &rods[r as usize]);
                let k = [a.vertex[0], a.vertex[1], b.vertex[0], b.vertex[1]].map(|v| &closest[v as usize]);
                let hops = k[0].hops.min(k[1].hops).min(k[2].hops.min(k[3].hops));
                let vertex = k[0].vertex.min(k[1].vertex).min(k[2].vertex.min(k[3].vertex));
                (hops, vertex, a.get_min_vertex_index().min(b.get_min_vertex_index()))
            });
            // Bilateral interleaving (figure 4 of "Position and Orientation Based Cosserat Rods"): with the twist
            // constraints sorted the simulation is often unstable
            let n = bend_twist.len();
            for i in (1..n / 2).step_by(2) {
                bend_twist.swap(i, n - i);
            }
            sort_by(dihedral, |i| {
                let c = &self.dihedral_bend_constraints[i as usize];
                (distance(&c.vertex), c.get_min_vertex_index())
            });
            sort_by(volume, |i| {
                let c = &self.volume_constraints[i as usize];
                (distance(&c.vertex), c.get_min_vertex_index())
            });
            sort_by(skinned, |i| self.skinned_constraints[i as usize].vertex);
        }

        let results = OptimizationResults {
            edge_remap: reorder(&mut self.edge_constraints, &groups, 0),
            lra_remap: reorder(&mut self.lra_constraints, &groups, 1),
            rod_stretch_shear_constraint_remap: reorder(&mut self.rod_stretch_shear_constraints, &groups, 2),
            rod_bend_twist_constraint_remap: reorder(&mut self.rod_bend_twist_constraints, &groups, 3),
            dihedral_bend_remap: reorder(&mut self.dihedral_bend_constraints, &groups, 4),
            volume_remap: reorder(&mut self.volume_constraints, &groups, 5),
            skinned_remap: reorder(&mut self.skinned_constraints, &groups, 6),
        };
        let mut end = [0; 7];
        for group in &groups {
            for (end, list) in end.iter_mut().zip(group) {
                *end += list.len() as u32;
            }
            let [edge, lra, stretch_shear, bend_twist, dihedral, volume, skinned] = end;
            self.update_groups.push(UpdateGroup {
                edge_end_index: edge,
                lra_end_index: lra,
                rod_stretch_shear_end_index: stretch_shear,
                rod_bend_twist_end_index: bend_twist,
                dihedral_bend_end_index: dihedral,
                volume_end_index: volume,
                skinned_end_index: skinned,
            });
        }

        // The stretch shear constraints moved
        for c in &mut self.rod_bend_twist_constraints {
            c.rod = c.rod.map(|r| results.rod_stretch_shear_constraint_remap[r as usize]);
        }

        self.closest_kinematic = Vec::new();
        Ok(results)
    }
}

#[cfg(test)]
#[path = "optimize_tests.rs"]
mod tests;
