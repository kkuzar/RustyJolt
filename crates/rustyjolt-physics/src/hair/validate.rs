// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::{
    HAIR_PER_GRID_CELL_BATCH, HAIR_PER_RENDER_VERTEX_BATCH, HAIR_PER_STRAND_BATCH, HAIR_PER_VERTEX_BATCH, HairError,
    HairSettings, NO_INFLUENCE,
};
use rustyjolt_compute::MAX_THREAD_GROUPS;
use rustyjolt_math::{Float3, Float4, Vec3};

/// The count of a strand and the index of its material are one byte.
const MAX_VERTICES_PER_STRAND: u32 = 255;
const MAX_MATERIALS: usize = 256;
/// Our limits of the grid: C++ has none.
const MAX_GRID_SIZE: u32 = 1024;

fn check(ok: bool, message: &'static str) -> Result<(), HairError> {
    if ok { Ok(()) } else { Err(HairError::Invalid(message.into())) }
}

/// The number of threads that one dispatch of a shader with this group size can run.
fn max_threads(group_size: u32) -> u64 {
    u64::from(MAX_THREAD_GROUPS) * u64::from(group_size)
}

/// The dispatches of `Hair::update` whose number of groups comes from the settings.
fn check_dispatches(
    num_strands: u64,
    max_vertices_per_strand: u64,
    num_grid_points: u64,
    num_render_vertices: u64,
    num_skin_vertices: u64,
) -> Result<(), HairError> {
    check(num_strands <= max_threads(HAIR_PER_STRAND_BATCH), "Too many strands for the shaders")?;
    check(
        num_strands.saturating_mul(max_vertices_per_strand) <= max_threads(HAIR_PER_VERTEX_BATCH),
        "Too many vertices for the shaders",
    )?;
    check(num_grid_points <= max_threads(HAIR_PER_GRID_CELL_BATCH), "Too many grid cells for the shaders")?;
    check(
        num_render_vertices <= max_threads(HAIR_PER_RENDER_VERTEX_BATCH),
        "Too many render vertices for the shaders",
    )?;
    check(num_skin_vertices <= max_threads(HAIR_PER_VERTEX_BATCH), "Too many scalp vertices for the shaders")
}

fn is_finite(v: &Float3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn is_finite4(v: &Float4) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite() && v.w.is_finite()
}

impl HairSettings {
    /// Checks all members, also those that `init` has calculated. After this no index of the shaders is out of range.
    /// Not in C++.
    pub fn validate(&self) -> Result<(), HairError> {
        self.validate_inputs()?;
        let num_strands = self.sim_strands.len();

        let max = self.max_vertices_per_strand;
        check(
            max <= MAX_VERTICES_PER_STRAND && self.sim_strands.iter().all(|s| s.vertex_count() <= max),
            "max_vertices_per_strand does not fit the strands",
        )?;
        // The scalp is skinned by a shader only with joints
        let skinned = !self.scalp_inverse_bind_pose.is_empty() && !self.scalp_vertices.is_empty();
        check_dispatches(
            num_strands as u64,
            u64::from(max),
            self.neutral_density.len() as u64,
            self.render_vertices.len() as u64,
            if skinned { self.scalp_vertices.len() as u64 } else { 0 },
        )?;
        check(self.max_delta_time >= 0.0 || self.max_delta_time.is_nan(), "max_delta_time is negative")?;

        // Vertices of strands, which have computed values and can move render vertices
        let mut in_strand = vec![false; self.sim_vertices.len()];
        for strand in &self.sim_strands {
            let range = strand.start_vtx as usize..strand.end_vtx as usize;
            in_strand[range.clone()].fill(true);
            for v in &self.sim_vertices[range] {
                let fraction = v.strand_fraction * 255.0;
                check(
                    is_finite4(&v.bishop) && is_finite4(&v.omega0) && fraction > -1.0 && fraction < 4_294_967_296.0,
                    "A computed value of a vertex is out of range",
                )?;
            }
        }
        check(
            self.render_vertices
                .iter()
                .flat_map(|v| &v.influences)
                .all(|i| i.vertex_index == NO_INFLUENCE || in_strand[i.vertex_index as usize]),
            "An influence refers to a vertex without a strand",
        )?;

        check(self.neutral_density.len() >= self.num_grid_cells() as usize, "neutral_density is too small")?;

        // The scalp
        let num_triangles = self.scalp_triangles.len();
        check(
            (num_triangles == 0 || self.skin_points.len() >= num_strands)
                && self.skin_points.iter().all(|p| (p.triangle_index as usize) < num_triangles),
            "The skin points do not fit the strands and the scalp",
        )?;
        let num_joints = self.scalp_inverse_bind_pose.len();
        check(
            self.scalp_skin_weights
                .iter()
                .all(|w| (w.joint_idx as usize) < num_joints || w.weight <= 0.0 || w.weight.is_nan()),
            "A skin weight has a bad joint index",
        )?;
        let weights = self.scalp_vertices.len().checked_mul(self.scalp_num_skin_weights_per_vertex as usize);
        check(
            !skinned || (num_triangles > 0 && self.scalp_num_skin_weights_per_vertex > 0),
            "The skinning data is not complete",
        )?;
        check(
            (!skinned && self.scalp_skin_weights.is_empty())
                || weights.is_some_and(|n| n <= self.scalp_skin_weights.len()),
            "Too few skin weights",
        )
    }

    /// The part of [`validate`](Self::validate) for the members that `init` reads.
    pub(crate) fn validate_inputs(&self) -> Result<(), HairError> {
        check((1..=MAX_MATERIALS).contains(&self.materials.len()), "There must be 1 to 256 materials")?;
        check(!self.sim_strands.is_empty(), "There are no strands")?;
        let positions = self.sim_vertices.iter().map(|v| &v.position);
        let positions = positions.chain(self.render_vertices.iter().map(|v| &v.position));
        check(positions.chain(&self.scalp_vertices).all(is_finite), "A position is not finite")?;
        for strand in &self.sim_strands {
            // The count first, so that the time is at most 255 times the number of strands
            let vertices = self.sim_vertices.get(strand.start_vtx as usize..strand.end_vtx as usize);
            let vertices = vertices.filter(|v| (2..=MAX_VERTICES_PER_STRAND as usize).contains(&v.len()));
            check(vertices.is_some(), "A strand must have 2 to 255 vertices")?;
            check((strand.material_index as usize) < self.materials.len(), "A strand has a bad material index")?;
            check(
                vertices.into_iter().flat_map(|v| v.windows(2)).all(|v| {
                    let length = (Vec3::from(v[1].position) - Vec3::from(v[0].position)).length();
                    length > 0.0 && length.is_finite()
                }),
                "A rod has no length",
            )?;
        }
        let num_render_vertices = self.render_vertices.len();
        check(
            self.render_strands.iter().all(|s| s.start_vtx <= s.end_vtx && s.end_vtx as usize <= num_render_vertices),
            "A render strand is out of range",
        )?;
        check(
            self.render_vertices
                .iter()
                .flat_map(|v| &v.influences)
                .all(|i| i.vertex_index == NO_INFLUENCE || (i.vertex_index as usize) < self.sim_vertices.len()),
            "An influence refers to a vertex that does not exist",
        )?;
        check(
            self.scalp_triangles.iter().flat_map(|t| t.idx).all(|i| (i as usize) < self.scalp_vertices.len()),
            "A triangle of the scalp has a bad index",
        )?;
        let size = [self.grid_size.get_x(), self.grid_size.get_y(), self.grid_size.get_z()];
        check(
            size.iter().all(|n| (2..=MAX_GRID_SIZE).contains(n))
                && u64::from(self.num_grid_cells()) <= max_threads(HAIR_PER_GRID_CELL_BATCH),
            "The grid must have 2 to 1024 cells per axis, and at most 2097120 cells",
        )
    }

    /// The number of cells of the grid. It saturates.
    fn num_grid_cells(&self) -> u32 {
        let size = self.grid_size;
        size.get_x().saturating_mul(size.get_y()).saturating_mul(size.get_z())
    }
}

#[cfg(test)]
mod tests {
    use super::check_dispatches;
    use crate::hair::HairSettings;
    use rustyjolt_math::UVec4;

    /// The largest number of each dispatch passes, and the next one does not. Data of this size would use gigabytes.
    #[test]
    fn dispatch_limits() {
        for (position, limit) in [(0, 2_097_120), (2, 2_097_120), (3, 8_388_480), (4, 4_194_240)] {
            for (count, ok) in [(limit, true), (limit + 1, false)] {
                let mut n = [0; 5];
                n[position] = count;
                let [a, b, c, d, e] = n;
                assert_eq!(check_dispatches(a, b, c, d, e).is_ok(), ok, "{position} {count}");
            }
        }
        // The vertices with the unused places
        assert!(check_dispatches(65_535 * 32, 2, 0, 0, 0).is_ok());
        assert!(check_dispatches(16_448, 255, 0, 0, 0).is_ok());
        assert!(check_dispatches(16_449, 255, 0, 0, 0).is_err());
    }

    #[test]
    fn grid_limit() {
        // 257 * 510 * 16 = 65535 groups of 32
        for (size, ok) in [(UVec4::new(257, 510, 16, 0), true), (UVec4::new(1024, 1024, 2, 0), false)] {
            let settings = HairSettings { grid_size: size, ..Default::default() };
            let cells = settings.num_grid_cells() as u64;
            assert_eq!(check_dispatches(0, 0, cells, 0, 0).is_ok(), ok);
        }
    }
}
