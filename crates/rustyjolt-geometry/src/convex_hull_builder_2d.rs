// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{Vec3, square, std_max};

/// Tells how a hull got created. C++ calls it `ConvexHullBuilder::EResult`; its errors are
/// [`ConvexHullError`](crate::ConvexHullError).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConvexHullResult {
    /// Hull building finished successfully.
    Success,
    /// The desired accuracy was not reached because the limit of the number of vertices was reached.
    MaxVerticesReached,
}

/// Creates 2D hulls as accurately as possible, for offline processing.
pub struct ConvexHullBuilder2D<'a> {
    positions: &'a [Vec3],
}

/// An edge in the circular list of edges.
struct Edge {
    /// Normal of the edge (not normalized)
    normal: Vec3,
    /// Center of the edge
    center: Vec3,
    /// The positions that are closest to this edge. The last one is the furthest away, the others are unsorted.
    conflict_list: Vec<u32>,
    prev: usize,
    next: usize,
    /// The position where this edge starts
    start_idx: u32,
    /// Squared distance of the last point of the conflict list
    furthest_point_distance_sq: f32,
}

impl Edge {
    fn is_facing(&self, position: Vec3) -> bool {
        self.normal.dot(position - self.center) > 0.0
    }
}

impl<'a> ConvexHullBuilder2D<'a> {
    /// Uses only X and Y of `positions`.
    pub fn new(positions: &'a [Vec3]) -> Self {
        Self { positions }
    }

    /// Builds the hull and returns the indices of its positions, counter clockwise.
    ///
    /// `idx1`, `idx2` and `idx3` are the initial hull, in any order. Points that are closer to the hull than
    /// `tolerance` are discarded. Use `usize::MAX` for no limit of the number of vertices.
    pub fn initialize(
        &self,
        mut idx1: u32,
        mut idx2: u32,
        idx3: u32,
        max_vertices: usize,
        tolerance: f32,
    ) -> (ConvexHullResult, Vec<u32>) {
        let position = |idx: u32| self.positions[idx as usize];

        // Determine a suitable tolerance for detecting that points are colinear
        // Formula as per: Implementing Quickhull - Dirk Gregorius.
        let vmax = self.positions.iter().fold(Vec3::zero(), |vmax, v| Vec3::max(vmax, v.abs()));
        let colinear_tolerance_sq = square(2.0 * f32::EPSILON * (vmax.get_x() + vmax.get_y()));

        // Increase desired tolerance if accuracy doesn't allow it
        let tolerance_sq = std_max(colinear_tolerance_sq, square(tolerance));

        // Start with the initial indices in counter clockwise order
        let z = (position(idx2) - position(idx1)).cross(position(idx3) - position(idx1)).get_z();
        if z < 0.0 {
            std::mem::swap(&mut idx1, &mut idx2);
        }

        // Edges that are no longer part of the hull stay in this list. Each step adds one position and two edges.
        let mut edges = vec![self.edge(idx1, idx2, 2, 1), self.edge(idx2, idx3, 0, 2), self.edge(idx3, idx1, 1, 0)];
        let mut first = 0;
        let mut num_edges = 3;

        // Build the initial conflict lists
        for idx in 0..self.positions.len() as u32 {
            if idx != idx1 && idx != idx2 && idx != idx3 {
                self.assign_point_to_edge(idx, &mut edges);
            }
        }

        // Add the remaining points to the hull
        let mut result = ConvexHullResult::Success;
        loop {
            // Check if we've reached the max amount of vertices that are allowed
            if num_edges >= max_vertices {
                result = ConvexHullResult::MaxVerticesReached;
                break;
            }

            // Find the edge with the furthest point on it
            let mut edge_with_furthest_point = None;
            let mut furthest_dist_sq = 0.0;
            for edge in ring(&edges, first) {
                if edges[edge].furthest_point_distance_sq > furthest_dist_sq {
                    furthest_dist_sq = edges[edge].furthest_point_distance_sq;
                    edge_with_furthest_point = Some(edge);
                }
            }

            // If there is none closer than our tolerance value, we're done
            let Some(furthest) = edge_with_furthest_point else { break };
            if furthest_dist_sq < tolerance_sq {
                break;
            }

            // Take the furthest point
            let Some(furthest_point_idx) = edges[furthest].conflict_list.pop() else { break };
            let furthest_point = position(furthest_point_idx);

            // Find the horizon of edges that need to be removed
            let mut first_edge = furthest;
            while edges[edges[first_edge].prev].is_facing(furthest_point) {
                first_edge = edges[first_edge].prev;
                if first_edge == furthest {
                    break;
                }
            }
            let mut last_edge = furthest;
            while edges[edges[last_edge].next].is_facing(furthest_point) {
                last_edge = edges[last_edge].next;
                if last_edge == furthest {
                    break;
                }
            }

            // Create new edges
            let (prev, next) = (edges[first_edge].prev, edges[last_edge].next);
            let e1 = edges.len();
            let e2 = e1 + 1;
            let first_idx = edges[first_edge].start_idx;
            edges.push(self.edge(first_idx, furthest_point_idx, prev, e2));
            edges.push(self.edge(furthest_point_idx, edges[next].start_idx, e1, next));
            edges[prev].next = e1;
            edges[next].prev = e2;
            first = e1;
            num_edges += 2;

            // Remove the old edges and redistribute the points in their conflict lists
            loop {
                for idx in std::mem::take(&mut edges[first_edge].conflict_list) {
                    self.assign_point_to_edge(idx, &mut edges[e1..]);
                }
                num_edges -= 1;
                if first_edge == last_edge {
                    break;
                }
                first_edge = edges[first_edge].next;
            }
        }

        // Convert the edge list to a list of indices
        (result, ring(&edges, first).map(|e| edges[e].start_idx).collect())
    }

    /// Creates the edge from `start_idx` to `end_idx`.
    fn edge(&self, start_idx: u32, end_idx: u32, prev: usize, next: usize) -> Edge {
        let p1 = self.positions[start_idx as usize];
        let p2 = self.positions[end_idx as usize];

        // Create outward pointing normal.
        // We have two choices for the normal (which satisfies normal . edge = 0):
        // normal1 = (-edge.y, edge.x, 0)
        // normal2 = (edge.y, -edge.x, 0)
        // We want (normal x edge).z > 0 so that the normal points out of the polygon. Only normal2 satisfies this
        // condition.
        let edge = p2 - p1;
        Edge {
            normal: Vec3::new(edge.get_y(), -edge.get_x(), 0.0),
            center: 0.5 * (p1 + p2),
            conflict_list: Vec::new(),
            prev,
            next,
            start_idx,
            furthest_point_distance_sq: 0.0,
        }
    }

    /// Assigns a position to the edge of `edges` that it is furthest in front of.
    fn assign_point_to_edge(&self, position_idx: u32, edges: &mut [Edge]) {
        let point = self.positions[position_idx as usize];

        let mut best_edge = None;
        let mut best_dist_sq = 0.0;
        for (i, edge) in edges.iter().enumerate() {
            // Determine distance to edge
            let dot = edge.normal.dot(point - edge.center);
            if dot > 0.0 {
                let dist_sq = dot * dot / edge.normal.length_sq();
                if dist_sq > best_dist_sq {
                    best_edge = Some(i);
                    best_dist_sq = dist_sq;
                }
            }
        }

        if let Some(best_edge) = best_edge {
            let edge = &mut edges[best_edge];
            add_conflict(&mut edge.conflict_list, &mut edge.furthest_point_distance_sq, position_idx, best_dist_sq);
        }
    }
}

/// The edges of the circular list that contains `first`.
fn ring(edges: &[Edge], first: usize) -> impl Iterator<Item = usize> {
    std::iter::successors(Some(first), move |&e| Some(edges[e].next).filter(|&next| next != first))
}

/// Adds a point to a conflict list, as the last one if it is the furthest away and else as the one before the last.
pub(crate) fn add_conflict(conflict_list: &mut Vec<u32>, furthest_dist_sq: &mut f32, position_idx: u32, dist_sq: f32) {
    conflict_list.push(position_idx);
    if dist_sq > *furthest_dist_sq {
        *furthest_dist_sq = dist_sq;
    } else if let [.., furthest, new] = &mut conflict_list[..] {
        std::mem::swap(furthest, new);
    }
}
