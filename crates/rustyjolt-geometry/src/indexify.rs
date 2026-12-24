// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{AABox, IndexedTriangle, IndexedTriangleList, Triangle, TriangleList};
use rustyjolt_math::{Float3, Vec3, VertexList, square};

fn get_float3(triangles: &[Triangle], vertex_index: u32) -> Float3 {
    triangles[vertex_index as usize / 3].v[vertex_index as usize % 3]
}

/// Follows the links to the lowest vertex.
fn find_lowest(welded_vertices: &[u32], mut idx: u32) -> u32 {
    loop {
        let new_idx = welded_vertices[idx as usize];
        if new_idx >= idx {
            return idx;
        }
        idx = new_idx;
    }
}

/// Compares each vertex with those behind it, until it is welded.
fn indexify_vertices_brute_force(
    triangles: &[Triangle],
    vertex_indices: &[u32],
    welded_vertices: &mut [u32],
    vertex_weld_distance: f32,
) {
    let weld_dist_sq = square(vertex_weld_distance);
    for (i, &v1_idx) in vertex_indices.iter().enumerate() {
        let v1 = Vec3::from(get_float3(triangles, v1_idx));
        for &v2_idx in &vertex_indices[i + 1..] {
            let v2 = Vec3::from(get_float3(triangles, v2_idx));
            if (v2 - v1).length_sq() <= weld_dist_sq {
                let idx1 = find_lowest(welded_vertices, v1_idx);
                let idx2 = find_lowest(welded_vertices, v2_idx);
                let (lowest, highest) = (idx1.min(idx2), idx1.max(idx2));

                // Link the highest to the lowest, and also the vertices where we started, to keep the chains short
                for idx in [highest, v1_idx, v2_idx] {
                    welded_vertices[idx as usize] = lowest;
                }
                break;
            }
        }
    }
}

/// Splits the vertices with a plane until there are few. Vertices near the plane go to both sides.
fn indexify_vertices_recursively(
    triangles: &[Triangle],
    vertex_indices: &mut [u32],
    scratch: &mut [u32],
    welded_vertices: &mut [u32],
    vertex_weld_distance: f32,
    max_recursion: u32,
) {
    // At the maximum depth all points are very close: each step only removed a few
    if vertex_indices.len() <= 8 || max_recursion == 0 {
        indexify_vertices_brute_force(triangles, vertex_indices, welded_vertices, vertex_weld_distance);
        return;
    }

    let mut bounds = AABox::default();
    vertex_indices.iter().for_each(|&v| bounds.encapsulate(get_float3(triangles, v).into()));
    let split_axis = bounds.get_extent().get_highest_component_index();
    let split_value = bounds.get_center()[split_axis];

    // Partition the vertices
    let (mut read, mut write, mut end, mut both) = (0, 0, vertex_indices.len(), 0);
    while read < end {
        let distance_to_split_plane = get_float3(triangles, vertex_indices[read])[split_axis] - split_value;
        if distance_to_split_plane < -vertex_weld_distance {
            vertex_indices[write] = vertex_indices[read];
            read += 1;
            write += 1;
        } else if distance_to_split_plane > vertex_weld_distance {
            end -= 1;
            vertex_indices.swap(read, end);
        } else {
            scratch[both] = vertex_indices[read];
            both += 1;
            read += 1;
        }
    }

    // No progress
    if both == vertex_indices.len() {
        indexify_vertices_brute_force(triangles, vertex_indices, welded_vertices, vertex_weld_distance);
        return;
    }

    debug_assert!(write + both == end);
    vertex_indices[write..end].copy_from_slice(&scratch[..both]);

    // The first call can change the order of the vertices that are on both sides
    for side in [0..end, write..vertex_indices.len()] {
        indexify_vertices_recursively(
            triangles,
            &mut vertex_indices[side],
            scratch,
            welded_vertices,
            vertex_weld_distance,
            max_recursion - 1,
        );
    }
}

/// Finds the unique vertices of the triangles, and makes triangles with their indices. Degenerate triangles are removed.
///
/// Vertices that are at most `vertex_weld_distance` apart become one vertex. The default of C++ is 1.0e-4.
pub fn indexify(triangles: &[Triangle], vertex_weld_distance: f32) -> (VertexList, IndexedTriangleList) {
    let num_vertices = triangles.len() as u32 * 3;

    // Each vertex is linked to itself
    let mut vertex_indices: Vec<u32> = (0..num_vertices).collect();
    let mut welded_vertices = vertex_indices.clone();
    let mut scratch = vec![0; vertex_indices.len()];
    indexify_vertices_recursively(
        triangles,
        &mut vertex_indices,
        &mut scratch,
        &mut welded_vertices,
        vertex_weld_distance,
        32,
    );

    // Replace each link by the index of the new vertex. A link goes to a lower vertex, which already has its new index.
    let mut vertices = VertexList::new();
    for i in 0..num_vertices {
        let link = welded_vertices[i as usize];
        debug_assert!(link <= i);
        welded_vertices[i as usize] = if link == i {
            vertices.push(get_float3(triangles, i));
            vertices.len() as u32 - 1
        } else {
            welded_vertices[link as usize]
        };
    }

    let indexed_triangles = triangles
        .iter()
        .zip(welded_vertices.as_chunks::<3>().0.iter())
        .map(|(t, idx)| IndexedTriangle::new(idx[0], idx[1], idx[2], t.material_index, t.user_data))
        .filter(|t| !t.is_degenerate(&vertices))
        .collect();
    (vertices, indexed_triangles)
}

/// Replaces the indices of the triangles by the vertices.
pub fn deindexify(vertices: &[Float3], triangles: &[IndexedTriangle]) -> TriangleList {
    let vertex = |i: u32| vertices[i as usize];
    triangles
        .iter()
        .map(|t| Triangle { v: t.idx.map(vertex), material_index: t.material_index, user_data: t.user_data })
        .collect()
}
