// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{
    DihedralBend, EBendType, ELRAType, Edge, Face, LRA, SoftBodyError, SoftBodySharedSettings,
    SoftBodySharedSettingsVertex, VertexAttributes, Volume,
};
use rustyjolt_core::{binary_heap_pop, binary_heap_push, quick_sort};
use rustyjolt_math::{Vec3, acos_approximate, cos, sign, sin, square};

/// `Err` when an index does not fit in a list of `len` elements. C++ reads other memory then.
pub(super) fn check_indices<'a>(indices: impl IntoIterator<Item = &'a u32>, len: usize) -> Result<(), SoftBodyError> {
    let ok = indices.into_iter().all(|&i| (i as usize) < len);
    ok.then_some(()).ok_or(SoftBodyError("index out of range".into()))
}

/// The position of vertex `v`.
pub(super) fn position(vertices: &[SoftBodySharedSettingsVertex], v: u32) -> Vec3 {
    Vec3::from(vertices[v as usize].position)
}

/// An edge of a face: the two vertices, lowest first, and `face * 3 + side`.
#[derive(Clone, Copy)]
struct EdgeHelper {
    vertex: [u32; 2],
    edge_idx: u32,
}

impl SoftBodySharedSettings {
    /// Finds for each vertex the closest kinematic vertex along the edges and rods, once (Dijkstra).
    pub(super) fn calculate_closest_kinematic(&mut self) -> Result<(), SoftBodyError> {
        if !self.closest_kinematic.is_empty() {
            return Ok(());
        }

        let edges = self.edge_constraints.iter().map(|e| e.vertex);
        let connections = edges.chain(self.rod_stretch_shear_constraints.iter().map(|r| r.vertex));
        let mut connectivity = vec![Vec::new(); self.vertices.len()];
        for [a, b] in connections {
            check_indices(&[a, b], self.vertices.len())?;
            connectivity[a as usize].push(b);
            connectivity[b as usize].push(a);
        }

        self.closest_kinematic.resize(self.vertices.len(), Default::default());

        // The shortest distance first
        let less = |a: &(u32, f32), b: &(u32, f32)| a.1 > b.1;
        let mut to_visit = Vec::new();
        for (v, (vertex, closest)) in self.vertices.iter().zip(&mut self.closest_kinematic).enumerate() {
            if vertex.inv_mass == 0.0 {
                (closest.vertex, closest.hops, closest.distance) = (v as u32, 0, 0.0);
                to_visit.push((v as u32, 0.0));
                binary_heap_push(&mut to_visit, less);
            }
        }

        let mut last_closest = 0.0;
        while !to_visit.is_empty() {
            binary_heap_pop(&mut to_visit, less);
            let Some((current, distance)) = to_visit.pop() else { break };
            debug_assert!(distance >= last_closest);
            last_closest = distance;
            for &v in &connectivity[current as usize] {
                let new_distance =
                    distance + (position(&self.vertices, v) - position(&self.vertices, current)).length();
                if new_distance < self.closest_kinematic[v as usize].distance {
                    let mut closest = self.closest_kinematic[current as usize];
                    closest.hops += 1;
                    closest.distance = new_distance;
                    self.closest_kinematic[v as usize] = closest;
                    to_visit.push((v, new_distance));
                    binary_heap_push(&mut to_visit, less);
                }
            }
        }
        Ok(())
    }

    /// `Err` when `create_constraints` cannot find the closest kinematic vertices, or cannot use those of an earlier call.
    fn check_closest_kinematic(&self) -> Result<(), SoftBodyError> {
        let len = self.vertices.len();
        if self.closest_kinematic.is_empty() {
            return check_indices(self.rod_stretch_shear_constraints.iter().flat_map(|r| &r.vertex), len);
        }
        // The cache can be shorter than the vertices, or point after their end
        for (v, vertex) in self.vertices.iter().enumerate() {
            if vertex.inv_mass > 0.0 {
                let Some(closest) = self.closest_kinematic.get(v) else {
                    return Err(SoftBodyError("vertices added after the closest kinematic vertices were found".into()));
                };
                if closest.vertex != u32::MAX {
                    check_indices(&[closest.vertex], len)?;
                }
            }
        }
        Ok(())
    }

    /// Adds an edge when one of the vertices can move and both compliances enable it.
    fn add_edge(&mut self, vertex1: u32, vertex2: u32, compliance1: f32, compliance2: f32) {
        let movable = |v: u32| self.vertices[v as usize].inv_mass > 0.0;
        if (movable(vertex1) || movable(vertex2)) && compliance1 < f32::MAX && compliance2 < f32::MAX {
            let rest_length = (position(&self.vertices, vertex2) - position(&self.vertices, vertex1)).length();
            debug_assert!(rest_length > 0.0);
            let compliance = 0.5 * (compliance1 + compliance2);
            self.edge_constraints.push(Edge { vertex: [vertex1, vertex2], rest_length, compliance });
        }
    }

    /// Makes constraints from the faces. It replaces the edges and adds to the bend and LRA constraints. The last
    /// attribute holds for the vertices after it. `angle_tolerance` (radians) says when two triangles form a quad, which
    /// gets shear edges. C++ has 8 degrees and [`EBendType::Distance`] by default.
    pub fn create_constraints(
        &mut self,
        vertex_attributes: &[VertexAttributes],
        bend_type: EBendType,
        angle_tolerance: f32,
    ) -> Result<(), SoftBodyError> {
        let Some(last_attribute) = vertex_attributes.len().checked_sub(1) else {
            return Err(SoftBodyError("no vertex attributes".into()));
        };
        let attr = |v: u32| vertex_attributes[(v as usize).min(last_attribute)];
        check_indices(self.faces.iter().flat_map(|f| &f.vertex), self.vertices.len())?;
        // All errors come before the first change, so that a second call does not add constraints twice
        let has_lra = vertex_attributes.iter().any(|a| a.lra_type != ELRAType::None);
        check_indices(self.dihedral_bend_constraints.iter().flat_map(|b| &b.vertex), self.vertices.len())?;
        if has_lra {
            self.check_closest_kinematic()?;
        }

        let mut edges = Vec::with_capacity(self.faces.len() * 3);
        for (face, f) in self.faces.iter().enumerate() {
            for i in 0..3 {
                let (v0, v1) = (f.vertex[i], f.vertex[(i + 1) % 3]);
                edges.push(EdgeHelper { vertex: [v0.min(v1), v0.max(v1)], edge_idx: (face * 3 + i) as u32 });
            }
        }
        quick_sort(&mut edges, |a, b| a.vertex < b.vertex);

        let sq_sin_tolerance = square(sin(angle_tolerance));
        let sq_cos_tolerance = square(cos(angle_tolerance));
        self.edge_constraints.clear();
        let mut i = 0;
        while i < edges.len() {
            let e0 = edges[i];
            let (a0, a1) = (attr(e0.vertex[0]), attr(e0.vertex[1]));

            // Set when two triangles form a quad and this edge is its diagonal. It stays set for the next faces.
            let mut is_shear = false;

            // As C++: when all edges after this one are equal to it, the next of them is handled again
            let mut next = i + 1;
            for (j, e1) in edges.iter().enumerate().skip(i + 1) {
                if e0.vertex != e1.vertex {
                    next = j;
                    break;
                }

                let opposite = |e: EdgeHelper| {
                    let f: &Face = &self.faces[e.edge_idx as usize / 3];
                    (f.vertex, f.vertex[(e.edge_idx as usize + 2) % 3])
                };
                let ((f0, vopposite0), (f1, vopposite1)) = (opposite(e0), opposite(*e1));
                // Two triangles back to back
                if vopposite0 == vopposite1 {
                    continue;
                }
                let (a_opposite0, a_opposite1) = (attr(vopposite0), attr(vopposite1));

                // The faces are roughly in one plane
                let p = |v: u32| position(&self.vertices, v);
                let n0 = (p(f0[2]) - p(f0[0])).cross(p(f0[1]) - p(f0[0]));
                let n1 = (p(f1[2]) - p(f1[0])).cross(p(f1[1]) - p(f1[0]));
                let n0_dot_n1 = n0.dot(n1);
                if n0_dot_n1 > 0.0 && square(n0_dot_n1) > sq_cos_tolerance * n0.length_sq() * n1.length_sq() {
                    // The faces form roughly a quad
                    let e0_dir = p(vopposite0) - p(e0.vertex[0]);
                    let e1_dir = p(vopposite1) - p(e0.vertex[0]);
                    if square(e0_dir.dot(e1_dir)) < sq_sin_tolerance * e0_dir.length_sq() * e1_dir.length_sq() {
                        let (c0, c1) = (a_opposite0.shear_compliance, a_opposite1.shear_compliance);
                        self.add_edge(vopposite0, vopposite1, c0, c1);
                        is_shear = true;
                    }
                }

                match bend_type {
                    EBendType::None => {}
                    EBendType::Distance => {
                        if !is_shear {
                            self.add_edge(vopposite0, vopposite1, a0.bend_compliance, a1.bend_compliance);
                        }
                    }
                    EBendType::Dihedral => {
                        let movable = |v: u32| self.vertices[v as usize].inv_mass > 0.0;
                        if (movable(vopposite0) || movable(vopposite1))
                            && a0.bend_compliance < f32::MAX
                            && a1.bend_compliance < f32::MAX
                        {
                            let compliance = 0.5 * (a0.bend_compliance + a1.bend_compliance);
                            let [v0, v1] = e0.vertex;
                            let bend = DihedralBend::new(v0, v1, vopposite0, vopposite1, compliance);
                            self.dihedral_bend_constraints.push(bend);
                        }
                    }
                }
            }

            let compliance = |a: VertexAttributes| if is_shear { a.shear_compliance } else { a.compliance };
            self.add_edge(e0.vertex[0], e0.vertex[1], compliance(a0), compliance(a1));
            i = next;
        }

        self.calculate_bend_constraint_constants()?;

        if !has_lra {
            return Ok(());
        }
        self.calculate_closest_kinematic()?;
        for v in 0..self.vertices.len() {
            if self.vertices[v].inv_mass > 0.0 {
                let closest = self.closest_kinematic[v];
                if closest.vertex == u32::MAX {
                    continue;
                }
                let va = attr(v as u32);
                let distance = match va.lra_type {
                    ELRAType::None => continue,
                    ELRAType::EuclideanDistance => {
                        (position(&self.vertices, closest.vertex) - position(&self.vertices, v as u32)).length()
                    }
                    ELRAType::GeodesicDistance => closest.distance,
                };
                let max_distance = va.lra_max_distance_multiplier * distance;
                self.lra_constraints.push(LRA::new(closest.vertex, v as u32, max_distance));
            }
        }
        Ok(())
    }

    /// Sets the rest lengths of the edges.
    pub fn calculate_edge_lengths(&mut self) -> Result<(), SoftBodyError> {
        check_indices(self.edge_constraints.iter().flat_map(|e| &e.vertex), self.vertices.len())?;
        for e in &mut self.edge_constraints {
            debug_assert!(e.vertex[0] != e.vertex[1]);
            e.rest_length = (position(&self.vertices, e.vertex[1]) - position(&self.vertices, e.vertex[0])).length();
            debug_assert!(e.rest_length > 0.0);
        }
        Ok(())
    }

    /// Sets the maximum distances of the LRA constraints from the straight distances.
    pub fn calculate_lra_lengths(&mut self, max_distance_multiplier: f32) -> Result<(), SoftBodyError> {
        check_indices(self.lra_constraints.iter().flat_map(|l| &l.vertex), self.vertices.len())?;
        for l in &mut self.lra_constraints {
            debug_assert!(l.vertex[0] != l.vertex[1]);
            let delta = position(&self.vertices, l.vertex[1]) - position(&self.vertices, l.vertex[0]);
            l.max_distance = max_distance_multiplier * delta.length();
            debug_assert!(l.max_distance > 0.0);
        }
        Ok(())
    }

    /// Sets the initial angles of the dihedral bend constraints.
    pub fn calculate_bend_constraint_constants(&mut self) -> Result<(), SoftBodyError> {
        check_indices(self.dihedral_bend_constraints.iter().flat_map(|b| &b.vertex), self.vertices.len())?;
        for b in &mut self.dihedral_bend_constraints {
            debug_assert!((1..4).all(|i| !b.vertex[..i].contains(&b.vertex[i])));
            // The shared edge is x0 x1, the two triangles have the third corners x2 and x3
            let [x0, x1, x2, x3] = b.vertex.map(|v| position(&self.vertices, v));
            let (e0, e1, e2) = (x1 - x0, x2 - x0, x3 - x0);
            let (n1, n2) = (e0.cross(e1), e2.cross(e0));
            let denom = (n1.length_sq() * n2.length_sq()).sqrt();
            b.initial_angle = if denom < 1.0e-12 {
                0.0
            } else {
                // The runtime uses the approximation too
                sign(n2.cross(n1).dot(e0)) * acos_approximate(n1.dot(n2) / denom)
            };
        }
        Ok(())
    }

    /// Sets the rest volumes of the volume constraints.
    pub fn calculate_volume_constraint_volumes(&mut self) -> Result<(), SoftBodyError> {
        check_indices(self.volume_constraints.iter().flat_map(|v| &v.vertex), self.vertices.len())?;
        for v in &mut self.volume_constraints {
            debug_assert!((1..4).all(|i| !v.vertex[..i].contains(&v.vertex[i])));
            let [x1, x2, x3, x4] = v.vertex.map(|v| position(&self.vertices, v));
            v.six_rest_volume = (x2 - x1).cross(x3 - x1).dot(x4 - x1).abs();
        }
        Ok(())
    }

    /// A cube of `grid_size` points along each axis, optimized. C++ calls it `sCreateCube`.
    pub fn create_cube(grid_size: u32, grid_spacing: f32) -> Result<Self, SoftBodyError> {
        // In C++ `grid_size - 1` wraps for 0, and the vertex indices wrap for a huge grid
        if grid_size == 0 || grid_size.checked_pow(3).is_none() {
            return Err(SoftBodyError("bad grid size".into()));
        }
        let n = grid_size;
        let offset = Vec3::replicate(-0.5 * grid_spacing * (n - 1) as f32);
        let vertex_index = |x: u32, y: u32, z: u32| x + y * n + z * n * n;

        let mut settings = Self::default();
        for z in 0..n {
            for y in 0..n {
                for x in 0..n {
                    let grid = Vec3::new(x as f32, y as f32, z as f32);
                    let position = (offset + Vec3::replicate(grid_spacing) * grid).store_float3();
                    settings.vertices.push(SoftBodySharedSettingsVertex { position, ..Default::default() });
                }
            }
        }

        for z in 0..n {
            for y in 0..n {
                for x in 0..n {
                    let from = vertex_index(x, y, z);
                    let next = [
                        (x, vertex_index(x + 1, y, z)),
                        (y, vertex_index(x, y + 1, z)),
                        (z, vertex_index(x, y, z + 1)),
                    ];
                    for (coordinate, to) in next {
                        if coordinate < n - 1 {
                            settings.edge_constraints.push(Edge::new(from, to, 0.0));
                        }
                    }
                }
            }
        }
        settings.calculate_edge_lengths()?;

        // Six tetrahedrons fill a cube. Bit 0 of a corner is its x offset, bit 1 is y, bit 2 is z.
        const TETRAHEDRONS: [[u32; 4]; 6] =
            [[0, 6, 4, 7], [0, 2, 6, 7], [0, 4, 5, 7], [0, 5, 1, 7], [0, 3, 2, 7], [0, 1, 3, 7]];
        for z in 0..n - 1 {
            for y in 0..n - 1 {
                for x in 0..n - 1 {
                    for tetrahedron in TETRAHEDRONS {
                        let [a, b, c, d] =
                            tetrahedron.map(|t| vertex_index(x + (t & 1), y + (t >> 1 & 1), z + (t >> 2)));
                        settings.volume_constraints.push(Volume::new(a, b, c, d, 0.0));
                    }
                }
            }
        }
        settings.calculate_volume_constraint_volumes()?;

        let m = n - 1;
        for y in 0..n - 1 {
            for x in 0..n - 1 {
                // Two triangles on each of the six sides
                let v = vertex_index;
                let sides = [
                    [v(x, y, 0), v(x, y + 1, 0), v(x + 1, y + 1, 0), v(x + 1, y, 0)],
                    [v(x, y, m), v(x + 1, y + 1, m), v(x, y + 1, m), v(x + 1, y, m)],
                    [v(x, 0, y), v(x + 1, 0, y + 1), v(x, 0, y + 1), v(x + 1, 0, y)],
                    [v(x, m, y), v(x, m, y + 1), v(x + 1, m, y + 1), v(x + 1, m, y)],
                    [v(0, x, y), v(0, x, y + 1), v(0, x + 1, y + 1), v(0, x + 1, y)],
                    [v(m, x, y), v(m, x + 1, y + 1), v(m, x, y + 1), v(m, x + 1, y)],
                ];
                for (side, [a, b, c, d]) in sides.into_iter().enumerate() {
                    settings.add_face(Face::new(a, b, c, 0));
                    // The second triangle of the sides 0, 3 and 4 goes on from the first one, the others come before it
                    let second = if matches!(side, 0 | 3 | 4) { [a, c, d] } else { [a, d, b] };
                    settings.add_face(Face::new(second[0], second[1], second[2], 0));
                }
            }
        }

        settings.optimize()?;
        Ok(settings)
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;
    use crate::soft_body::shared_settings::ClosestKinematic;
    use crate::soft_body::{RodStretchShear, Skinned};
    use rustyjolt_math::Float3;

    fn vertex(x: f32, z: f32, inv_mass: f32) -> SoftBodySharedSettingsVertex {
        SoftBodySharedSettingsVertex::new(Float3::new(x, 0.0, z), Float3::default(), inv_mass)
    }

    /// The settings part of `TestLRAConstraints`: a cloth that hangs from its first row.
    #[test]
    fn lra_of_a_hanging_cloth() {
        const NUM_X: u32 = 5;
        const NUM_Z: u32 = 10;
        const SPACING: f32 = 0.1;
        for lra_type in [ELRAType::None, ELRAType::EuclideanDistance, ELRAType::GeodesicDistance] {
            let mut settings = SoftBodySharedSettings::default();
            for z in 0..NUM_Z {
                for x in 0..NUM_X {
                    let inv_mass = if z == 0 { 0.0 } else { 1.0 };
                    settings.vertices.push(vertex(x as f32 * SPACING, z as f32 * SPACING, inv_mass));
                }
            }
            for z in 0..NUM_Z - 1 {
                for x in 0..NUM_X - 1 {
                    let v = |x, z| x + z * NUM_X;
                    settings.add_face(Face::new(v(x, z), v(x, z + 1), v(x + 1, z), 0));
                    settings.add_face(Face::new(v(x + 1, z), v(x, z + 1), v(x + 1, z + 1), 0));
                }
            }
            let attributes = VertexAttributes::new(1.0e-2, 1.0e-2, f32::MAX, lra_type, 1.0);
            settings.create_constraints(&[attributes], EBendType::None, 8.0_f32.to_radians()).unwrap();
            let expected = if lra_type == ELRAType::None { 0 } else { NUM_X * (NUM_Z - 1) };
            assert_eq!(settings.lra_constraints.len(), expected as usize);
            let check = |settings: &SoftBodySharedSettings, multiplier: f32| {
                for &LRA { vertex: [a, b], max_distance } in &settings.lra_constraints {
                    assert!(
                        settings.vertices[a as usize].inv_mass == 0.0 && settings.vertices[b as usize].inv_mass > 0.0
                    );
                    assert_eq!(a, b % NUM_X);
                    assert!((max_distance - multiplier * SPACING * (b / NUM_X) as f32).abs() <= 1.0e-5);
                }
            };
            check(&settings, 1.0);
            settings.calculate_lra_lengths(1.1).unwrap();
            check(&settings, 1.1);
        }
    }

    fn triangle() -> SoftBodySharedSettings {
        let vertices = vec![vertex(0.0, 0.0, 0.0), vertex(1.0, 0.0, 1.0), vertex(0.0, 1.0, 1.0)];
        SoftBodySharedSettings { vertices, faces: vec![Face::new(0, 1, 2, 0)], ..Default::default() }
    }

    /// C++ reads other memory for this input.
    #[test]
    fn bad_input() {
        let lra = [VertexAttributes { lra_type: ELRAType::GeodesicDistance, ..Default::default() }];
        let create =
            |s: &mut SoftBodySharedSettings, a: &[VertexAttributes]| s.create_constraints(a, EBendType::Distance, 0.1);
        assert!(create(&mut triangle(), &[]).is_err());

        let mut settings = triangle();
        settings.faces[0].vertex[2] = 3;
        assert!(create(&mut settings, &lra).is_err());

        let mut settings = triangle();
        settings.rod_stretch_shear_constraints.push(RodStretchShear::new(0, 3, 0.0));
        assert!(create(&mut settings, &lra).is_err());
        assert!(settings.calculate_rod_properties().is_err());

        // The closest kinematic vertices of the first call are kept
        let mut settings = triangle();
        create(&mut settings, &lra).unwrap();
        settings.vertices.push(vertex(1.0, 1.0, 1.0));
        assert!(create(&mut settings, &lra).is_err());
        settings.vertices.truncate(3);
        settings.vertices.swap(0, 2);
        create(&mut settings, &lra).unwrap();
        settings.closest_kinematic[1].vertex = 3;
        assert!(create(&mut settings, &lra).is_err());

        let mut settings = triangle();
        settings.edge_constraints.push(Edge::new(0, 3, 0.0));
        assert!(settings.calculate_edge_lengths().is_err());
        settings.lra_constraints.push(LRA::new(3, 0, 0.0));
        assert!(settings.calculate_lra_lengths(1.0).is_err());
        settings.dihedral_bend_constraints.push(DihedralBend::new(0, 1, 2, 3, 0.0));
        assert!(settings.calculate_bend_constraint_constants().is_err());
        settings.volume_constraints.push(Volume::new(0, 1, 2, 3, 0.0));
        assert!(settings.calculate_volume_constraint_volumes().is_err());

        assert!(SoftBodySharedSettings::create_cube(0, 1.0).is_err());
        assert!(SoftBodySharedSettings::create_cube(1626, 1.0).is_err());
    }

    /// An error leaves the constraints as they were.
    #[test]
    fn an_error_adds_nothing() {
        let lra = [VertexAttributes { lra_type: ELRAType::GeodesicDistance, ..Default::default() }];
        let mut bad_rod = triangle();
        bad_rod.rod_stretch_shear_constraints.push(RodStretchShear::new(0, 3, 0.0));
        let mut added_vertex = triangle();
        added_vertex.create_constraints(&lra, EBendType::Distance, 0.1).unwrap();
        added_vertex.vertices.push(vertex(1.0, 1.0, 1.0));
        let mut bad_cache = added_vertex.clone();
        bad_cache.closest_kinematic = vec![ClosestKinematic { vertex: 4, hops: 1, distance: 1.0 }; 4];
        let mut bad_bend = triangle();
        bad_bend.dihedral_bend_constraints.push(DihedralBend::new(0, 1, 2, 3, 0.0));
        for mut settings in [bad_rod, added_vertex, bad_cache, bad_bend] {
            settings.edge_constraints = vec![Edge::new(1, 2, 0.5)];
            let lists = |s: &SoftBodySharedSettings| {
                (s.edge_constraints.clone(), s.dihedral_bend_constraints.len(), s.lra_constraints.len())
            };
            let before = lists(&settings);
            assert!(settings.create_constraints(&lra, EBendType::Dihedral, 0.1).is_err());
            assert_eq!(lists(&settings), before);
        }
    }

    /// As a release build of C++, which keeps the low 8 bits of the number of faces.
    #[test]
    fn too_many_faces_at_a_skinned_vertex() {
        let mut settings = triangle();
        settings.skinned_constraints = (0..3).map(|v| Skinned::new(v, 1.0, 1.0, 1.0)).collect();
        settings.faces = vec![Face::new(0, 1, 2, 0); 255];
        settings.calculate_skinned_constraint_normals().unwrap();
        assert_eq!(settings.skinned_constraints[2].normal_info, 2 * 255 + (255 << 24));
        settings.faces.push(Face::new(0, 1, 2, 0));
        settings.calculate_skinned_constraint_normals().unwrap();
        assert_eq!(settings.skinned_constraints[2].normal_info, 2 * 256);
        assert_eq!(settings.skinned_constraint_normals.len(), 3 * 256);
        settings.faces.push(Face::new(0, 1, 2, 0));
        settings.calculate_skinned_constraint_normals().unwrap();
        assert_eq!(settings.skinned_constraints[2].normal_info, 2 * 257 + (1 << 24));
    }

    /// The start of the faces of a vertex has 24 bits. After these it goes into the number, as in C++.
    #[test]
    fn more_normals_than_24_bits() {
        let mut settings = triangle();
        settings.faces = vec![Face::new(0, 1, 2, 0); 255];
        let constraints = (1 << 24) / 255 + 2;
        settings.skinned_constraints = vec![Skinned::new(0, 1.0, 1.0, 1.0); constraints];
        // A face counts when each of its vertices has a skinned constraint
        settings.skinned_constraints[0].vertex = 1;
        settings.skinned_constraints[1].vertex = 2;
        settings.calculate_skinned_constraint_normals().unwrap();
        let start = ((constraints - 1) * 255) as u32;
        assert!(start > 1 << 24);
        assert_eq!(settings.skinned_constraints[constraints - 1].normal_info, start.wrapping_add(255 << 24));
        assert_eq!(settings.validate_indices(), Ok(()));
    }
}
