// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::{StaticArray, binary_heap_pop, binary_heap_push};
use rustyjolt_math::{Vec3, difference_of_products};

// Due to the Euler characteristic (https://en.wikipedia.org/wiki/Euler_characteristic) we know that
// Vertices - Edges + Faces = 2. In our case we only have triangles and they are always fully connected, so each edge is
// shared exactly between 2 faces: Edges = Faces * 3 / 2
// Substituting: Vertices = Faces / 2 + 2 which is approximately Faces / 2.

/// Max triangles in hull.
const MAX_TRIANGLES: usize = 256;
/// Max number of points in hull.
pub const MAX_POINTS: usize = MAX_TRIANGLES / 2;
/// Max number of edges in `find_edge`.
const MAX_EDGE_LENGTH: usize = 128;
/// Triangles with a smaller area are not added to the priority queue.
const MIN_TRIANGLE_AREA: f32 = 1.0e-10;
/// Used to determine if a point is in the interior of a triangle.
const BARYCENTRIC_EPSILON: f32 = 1.0e-3;

/// A support point.
#[derive(Clone, Copy, Default)]
pub struct SupportPoint {
    /// Point on A - B
    pub y: Vec3,
    /// Point on A
    pub p: Vec3,
    /// Point on B
    pub q: Vec3,
}

/// An edge of a triangle, and the triangle on the other side of it.
#[derive(Clone, Copy, Default)]
pub struct Edge {
    /// Index of the triangle that neighbours this triangle.
    neighbour_triangle: Option<u8>,
    /// Index in `edge` of the neighbour that this edge is connected to.
    neighbour_edge: u8,
    /// Index of the position where this edge starts.
    pub start_idx: u8,
}

/// A triangle of the hull, aligned so that it is in one cache line.
#[repr(align(64))]
#[derive(Clone, Copy, Default)]
pub struct Triangle {
    /// The 3 edges.
    pub edge: [Edge; 3],
    /// The length is 2 times the area of the triangle.
    pub normal: Vec3,
    /// The center.
    pub centroid: Vec3,
    /// Closest distance^2 from the origin to the triangle, negative when the triangle faces the origin.
    pub closest_len_sq: f32,
    /// Barycentric coordinates of the point closest to the origin.
    pub lambda: [f32; 2],
    /// How to calculate the closest point, true: `y0 + l0 * (y1 - y0) + l1 * (y2 - y0)`,
    /// false: `y1 + l0 * (y0 - y1) + l1 * (y2 - y1)`.
    pub lambda_relative_to_0: bool,
    /// The point closest to the origin is an interior point.
    closest_point_interior: bool,
    /// The triangle is no longer part of the hull.
    pub removed: bool,
    /// The triangle was placed in the queue. This stays true when it leaves the queue, because then the main EPA loop
    /// frees the triangle.
    in_queue: bool,
    /// The next free triangle when this one is not used.
    next_free: Option<u8>,
}

impl Triangle {
    #[inline(always)] // So that the result is not copied
    fn new(idx: [u8; 3], positions: &[SupportPoint; MAX_POINTS]) -> Self {
        debug_assert!(idx[0] != idx[1] && idx[0] != idx[2] && idx[1] != idx[2]);

        // Get vertex positions
        let [y0, y1, y2] = idx.map(|i| positions[usize::from(i)].y);

        // Calculate edges
        let y10 = y1 - y0;
        let y20 = y2 - y0;
        let y21 = y2 - y1;

        // The most accurate normal is calculated by using the two shortest edges
        // See: https://box2d.org/posts/2014/01/troublesome-triangle/
        // The difference in normals is most pronounced when one edge is much smaller than the others (in which case the
        // other 2 must have roughly the same length). Therefore we can suffice by just picking the shortest from 2
        // edges and use that with the 3rd edge to calculate the normal.
        // We first check which of the edges is shorter.
        let y20_dot_y20 = y20.dot(y20);
        let y21_dot_y21 = y21.dot(y21);
        let relative_to_0 = y20_dot_y20 < y21_dot_y21;
        // The reference vertex, the shortest edge and its squared length. The vertex is selected by index and the edge is
        // calculated again, because the compiler makes a branch that is hard to predict if it must select the vectors.
        let y = positions[usize::from(if relative_to_0 { idx[0] } else { idx[1] })].y;
        let e = y2 - y;
        let e_dot_e = if relative_to_0 { y20_dot_y20 } else { y21_dot_y21 };
        let normal = y10.cross_precise(e);

        let mut t = Self {
            edge: idx.map(|start_idx| Edge { neighbour_triangle: None, neighbour_edge: 0, start_idx }),
            normal,
            centroid: (y0 + y1 + y2) / 3.0,
            closest_len_sq: f32::MAX,
            lambda_relative_to_0: relative_to_0,
            ..Self::default()
        };

        // Check if triangle is degenerate
        let normal_len_sq = normal.length_sq();
        if normal_len_sq > MIN_TRIANGLE_AREA {
            // Determine distance between triangle and origin: distance = (centroid - origin) . normal / |normal|
            // Note that this way of calculating the closest point is much more accurate than first calculating
            // barycentric coordinates and then calculating the closest point based on those coordinates. Note that we
            // preserve the sign of the distance to check on which side the origin is.
            let c_dot_n = t.centroid.dot(normal);
            t.closest_len_sq = c_dot_n.abs() * c_dot_n / normal_len_sq;

            // Calculate closest point to origin using barycentric coordinates:
            //
            // v = y0 + l0 * (y1 - y0) + l1 * (y2 - y0)
            // v . (y1 - y0) = 0
            // v . (y2 - y0) = 0
            //
            // Written in matrix form:
            //
            // | y10.y10  y20.y10 | | l0 | = | -y0.y10 |
            // | y10.y20  y20.y20 | | l1 |   | -y0.y20 |
            //
            // (y10 = y1 - y0 etc.)
            //
            // or with y1 as the reference vertex:
            //
            // v = y1 + l0 * (y0 - y1) + l1 * (y2 - y1)
            //
            // | y10.y10  -y21.y10 | | l0 | = | y1.y10 |
            // | -y10.y21  y21.y21 | | l1 |   | -y1.y21 |
            //
            // Cramers rule to invert matrix. If determinant == 0 then the system is linearly dependent and the triangle
            // is degenerate, since y10.10 * y20.y20 > y10.y20^2 it should also be > 0
            //
            // C++ has separate code for both cases. They differ only in the order of the subtraction for l0.
            let y10_dot_y10 = y10.length_sq();
            let y10_dot_e = y10.dot(e);
            let y_dot_y10 = y.dot(y10);
            let y_dot_e = y.dot(e);
            let determinant = difference_of_products(y10_dot_y10, e_dot_e, y10_dot_e, y10_dot_e);
            let (l0_a, l0_b) = (y10_dot_e * y_dot_e, e_dot_e * y_dot_y10);
            let l0 = if relative_to_0 { l0_a - l0_b } else { l0_b - l0_a } / determinant;
            let l1 = difference_of_products(y10_dot_e, y_dot_y10, y10_dot_y10, y_dot_e) / determinant;

            // Check if closest point is interior to the triangle. For a convex hull which contains the origin each face
            // must contain the origin, but because our faces are triangles, we can have multiple coplanar triangles and
            // only 1 will have the origin as an interior point. We want to use this triangle to calculate the contact
            // points because it gives the most accurate results, so we will only add these triangles to the priority
            // queue.
            if determinant > 0.0 {
                t.lambda = [l0, l1];
                t.closest_point_interior =
                    l0 > -BARYCENTRIC_EPSILON && l1 > -BARYCENTRIC_EPSILON && l0 + l1 < 1.0 + BARYCENTRIC_EPSILON;
            }
        }
        t
    }

    /// Checks if the triangle faces `position`.
    #[inline(always)]
    pub fn is_facing(&self, position: Vec3) -> bool {
        debug_assert!(!self.removed);
        self.normal.dot(position - self.centroid) > 0.0
    }

    /// Checks if the triangle faces the origin.
    #[inline(always)]
    pub fn is_facing_origin(&self) -> bool {
        debug_assert!(!self.removed);
        self.normal.dot(self.centroid) < 0.0
    }
}

/// A convex hull builder specifically made for the EPA penetration depth calculation. It trades accuracy for speed and
/// will simply abort if the hull forms defects due to numerical precision problems.
///
/// C++ links the triangles with pointers, here they are indices in `triangles`. A `u8` is
/// always a valid index, so there are no bounds checks. The caller owns the positions.
pub struct EPAConvexHullBuilder {
    /// The triangles, in use or in the list of free triangles.
    pub triangles: [Triangle; MAX_TRIANGLES],
    /// First of the free triangles.
    next_free: Option<u8>,
    /// From here the triangles were never used.
    high_watermark: u16,
    /// Triangles that still need to be checked (if not removed), a heap with the closest to the origin in front.
    /// The `closest_len_sq` of a triangle is with its index, so that the heap does not read the triangles.
    triangle_queue: StaticArray<(f32, u8), MAX_TRIANGLES>,
    /// The triangles that the last `add_point` created.
    pub new_triangles: StaticArray<u8, MAX_EDGE_LENGTH>,
    /// The result of `find_edge`.
    edges: StaticArray<Edge, MAX_EDGE_LENGTH>,
    /// The stack of `find_edge`: triangle, first edge and number of the next edge to visit.
    stack: [(u8, u8, u8); MAX_EDGE_LENGTH],
}

impl Default for EPAConvexHullBuilder {
    fn default() -> Self {
        Self {
            triangles: [Triangle::default(); MAX_TRIANGLES],
            next_free: None,
            high_watermark: 0,
            triangle_queue: StaticArray::default(),
            new_triangles: StaticArray::default(),
            edges: StaticArray::default(),
            stack: [(0, 0, 0); MAX_EDGE_LENGTH],
        }
    }
}

impl EPAConvexHullBuilder {
    /// Starts the hull with 2 triangles, back to back.
    pub fn initialize(&mut self, idx1: u8, idx2: u8, idx3: u8, positions: &[SupportPoint; MAX_POINTS]) {
        // Release the previous hull
        self.next_free = None;
        self.high_watermark = 2;
        self.triangle_queue.clear();

        self.triangles[0] = Triangle::new([idx1, idx2, idx3], positions);
        self.triangles[1] = Triangle::new([idx1, idx3, idx2], positions);

        // Link triangles edges
        self.link_triangle(0, 0, 1, 2);
        self.link_triangle(0, 1, 1, 1);
        self.link_triangle(0, 2, 1, 0);

        // Always add both triangles to the priority queue
        self.push_queue(0);
        self.push_queue(1);
    }

    /// Checks if there's another triangle to process from the queue.
    pub fn has_next_triangle(&self) -> bool {
        !self.triangle_queue.is_empty()
    }

    /// The triangle in the queue that is closest to the origin. The queue must not be empty.
    pub fn peek_closest_triangle_in_queue(&self) -> u8 {
        self.triangle_queue[0].1
    }

    /// Removes the closest triangle from the queue, which must not be empty.
    pub fn pop_closest_triangle_from_queue(&mut self) -> u8 {
        binary_heap_pop(&mut self.triangle_queue, Self::is_further);
        self.triangle_queue.pop().expect("the caller checked has_next_triangle").1
    }

    fn push_queue(&mut self, t: u8) {
        let triangle = &mut self.triangles[usize::from(t)];
        triangle.in_queue = true;
        self.triangle_queue.push((triangle.closest_len_sq, t));
        binary_heap_push(&mut self.triangle_queue, Self::is_further);
    }

    /// The order of the queue. C++ calls it `sTriangleSorter`.
    #[inline(always)]
    fn is_further(t1: &(f32, u8), t2: &(f32, u8)) -> bool {
        t1.0 > t2.0
    }

    /// Finds the triangle on which `position` is the furthest to the front.
    /// This works as long as all points have been added with `add_point(..., f32::MAX, ...)`.
    pub fn find_facing_triangle(&self, position: Vec3) -> Option<u8> {
        let mut best = None;
        let mut best_dist_sq = 0.0;
        for &(_, i) in self.triangle_queue.iter() {
            let t = &self.triangles[usize::from(i)];
            if !t.removed {
                let dot = t.normal.dot(position - t.centroid);
                if dot > 0.0 {
                    let dist_sq = dot * dot / t.normal.length_sq();
                    if dist_sq > best_dist_sq {
                        best = Some(i);
                        best_dist_sq = dist_sq;
                    }
                }
            }
        }
        best
    }

    /// Adds point `idx` to the hull. `facing_triangle` must face it. Returns false if this
    /// failed; then the hull is not valid any more. Else the new triangles are in `new_triangles`.
    pub fn add_point(
        &mut self,
        facing_triangle: u8,
        idx: u8,
        closest_dist_sq: f32,
        positions: &[SupportPoint; MAX_POINTS],
    ) -> bool {
        // Find edge of convex hull of triangles that are not facing the new vertex w
        if !self.find_edge(facing_triangle, positions[usize::from(idx)].y) {
            return false;
        }

        // Create new triangles
        self.new_triangles.clear();
        let num_edges = self.edges.len();
        for i in 0..num_edges {
            let next = self.edges[(i + 1) % num_edges].start_idx;
            let Some(nt) = self.create_triangle([self.edges[i].start_idx, next, idx], positions) else {
                return false;
            };
            self.new_triangles.push(nt);

            // Check if we need to put this triangle in the priority queue: for the main algorithm, or for when the
            // origin is not inside the hull yet
            let t = &self.triangles[usize::from(nt)];
            if (t.closest_point_interior && t.closest_len_sq < closest_dist_sq) || t.closest_len_sq < 0.0 {
                self.push_queue(nt);
            }
        }

        // Link edges
        for i in 0..num_edges {
            let nt = self.new_triangles[i];
            let edge = self.edges[i];
            self.link_triangle(
                nt,
                0,
                edge.neighbour_triangle.expect("find_edge returns edges with a neighbour"),
                edge.neighbour_edge,
            );
            self.link_triangle(nt, 1, self.new_triangles[(i + 1) % num_edges], 2);
        }
        true
    }

    /// Returns `None` when all triangles are in use.
    fn create_triangle(&mut self, idx: [u8; 3], positions: &[SupportPoint; MAX_POINTS]) -> Option<u8> {
        let t = if let Some(t) = self.next_free {
            // Entry available from the free list
            self.next_free = self.triangles[usize::from(t)].next_free;
            t
        } else {
            // Allocate from never used before triangle store
            let t = u8::try_from(self.high_watermark).ok()?;
            self.high_watermark += 1;
            t
        };
        self.triangles[usize::from(t)] = Triangle::new(idx, positions);
        Some(t)
    }

    /// Makes a triangle available again. It must be removed from the hull and from the queue.
    pub fn free_triangle(&mut self, t: u8) {
        let triangle = &mut self.triangles[usize::from(t)];
        debug_assert!(triangle.removed);
        debug_assert!(triangle.edge.iter().all(|e| e.neighbour_triangle.is_none()));
        triangle.next_free = self.next_free;
        self.next_free = Some(t);
    }

    /// Links an edge of a triangle to an edge of another triangle.
    fn link_triangle(&mut self, t1: u8, edge1: u8, t2: u8, edge2: u8) {
        let (i1, i2) = (usize::from(edge1), usize::from(edge2));
        let (triangle1, triangle2) = (&self.triangles[usize::from(t1)], &self.triangles[usize::from(t2)]);

        // Check not connected yet
        debug_assert!(triangle1.edge[i1].neighbour_triangle.is_none());
        debug_assert!(triangle2.edge[i2].neighbour_triangle.is_none());

        // Check vertices match
        debug_assert!(triangle1.edge[i1].start_idx == triangle2.edge[(i2 + 1) % 3].start_idx);
        debug_assert!(triangle2.edge[i2].start_idx == triangle1.edge[(i1 + 1) % 3].start_idx);

        // Link up
        let e1 = &mut self.triangles[usize::from(t1)].edge[i1];
        (e1.neighbour_triangle, e1.neighbour_edge) = (Some(t2), edge2);
        let e2 = &mut self.triangles[usize::from(t2)].edge[i2];
        (e2.neighbour_triangle, e2.neighbour_edge) = (Some(t1), edge1);
    }

    /// Unlinks a triangle from its neighbours.
    fn unlink_triangle(&mut self, t: u8) {
        for i in 0..3 {
            let edge = self.triangles[usize::from(t)].edge[i];
            if let Some(neighbour) = edge.neighbour_triangle {
                let neighbour = &mut self.triangles[usize::from(neighbour)];
                let neighbour_edge = &mut neighbour.edge[usize::from(edge.neighbour_edge)];

                // Validate that neighbour points to us
                debug_assert!(neighbour_edge.neighbour_triangle == Some(t));
                debug_assert!(usize::from(neighbour_edge.neighbour_edge) == i);

                // Unlink
                neighbour_edge.neighbour_triangle = None;
                self.triangles[usize::from(t)].edge[i].neighbour_triangle = None;
            }
        }

        // If this triangle is not in the priority queue, we can delete it now
        if !self.triangles[usize::from(t)].in_queue {
            self.free_triangle(t);
        }
    }

    /// Given one triangle that faces `vertex`, puts the edges of the triangles that are not facing `vertex` in
    /// `edges`.
    /// Will flag all triangles that face it as removed.
    fn find_edge(&mut self, facing_triangle: u8, vertex: Vec3) -> bool {
        // Should start with a facing triangle
        debug_assert!(self.triangles[usize::from(facing_triangle)].is_facing(vertex));

        // Flag as removed
        self.triangles[usize::from(facing_triangle)].removed = true;

        // Instead of recursing, we build our own stack with the information we need
        self.edges.clear();
        self.stack[0] = (facing_triangle, 0, 0);
        let mut stack_size = 1;

        // Next index that we expect to find, if we don't then there are 'islands'
        let mut next_expected_start_idx = None;

        while stack_size > 0 {
            let (t, first_edge, iter) = self.stack[stack_size - 1];
            if iter >= 3 {
                // This triangle needs to be removed, unlink it now
                self.unlink_triangle(t);
                stack_size -= 1;
                continue;
            }

            // Visit neighbour
            let e = self.triangles[usize::from(t)].edge[usize::from((first_edge + iter) % 3)];
            self.stack[stack_size - 1].2 += 1;
            let Some(neighbour) = e.neighbour_triangle else {
                continue;
            };
            let n = &mut self.triangles[usize::from(neighbour)];
            if n.removed {
                continue;
            }

            // Check if vertex is on the front side of this triangle
            if n.is_facing(vertex) {
                // Vertex on front, this triangle needs to be removed
                n.removed = true;

                // Add element to the stack of elements to visit. We don't need to test its first edge since we came
                // from it. C++ writes past the end of a full stack.
                if stack_size == MAX_EDGE_LENGTH {
                    return false;
                }
                self.stack[stack_size] = (neighbour, e.neighbour_edge, 1);
                stack_size += 1;
            } else {
                // Detect if edge doesn't connect to previous edge, if this happens we have found an 'island' which
                // means the newly added point is so close to the triangles of the hull that we classified some (nearly)
                // coplanar triangles as before and some behind the point. At this point we just abort adding the point
                // because we've reached numerical precision.
                // Note that we do not need to test if the first and last edge connect, since when there are islands
                // there should be at least 2 disconnects.
                if next_expected_start_idx.is_some_and(|idx| idx != e.start_idx) {
                    return false;
                }

                // Next expected index is the start index of our neighbour's edge
                next_expected_start_idx = Some(n.edge[usize::from(e.neighbour_edge)].start_idx);

                // Vertex behind, keep edge. C++ writes past the end of a full array.
                if self.edges.len() == MAX_EDGE_LENGTH {
                    return false;
                }
                self.edges.push(e);
            }
        }

        // Assert that we have a fully connected loop
        debug_assert!(self.edges.is_empty() || Some(self.edges[0].start_idx) == next_expected_start_idx);

        // When we start with two triangles facing away from each other and adding a point that is on the plane,
        // sometimes we consider the point in front of both causing both triangles to be removed resulting in an empty
        // edge list. In this case we fail to add the point which will result in no collision reported (the shapes are
        // contacting in 1 point so there's 0 penetration)
        self.edges.len() >= 3
    }
}

/// The float code only decides which triangles face a point, which go to the queue and which comes first. These tests
/// choose the answers themselves, also those that only a NaN gives. They are not a proof: `all_small_hulls` tries all
/// answers only for the first 3 points, larger hulls are random, and the queue gets all new triangles or those that the
/// float code gives for the positions. Kani needs too long for a hull.
#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_testkit::Random;

    /// Gives a number below its argument.
    type Choose<'a> = &'a mut dyn FnMut(usize) -> usize;
    /// Chooses the triangles that a point faces: this one and others of the hull.
    type Facing<'a> = &'a dyn Fn(Choose, &EPAConvexHullBuilder, u8) -> [bool; MAX_TRIANGLES];

    /// Each edge of the hull and its neighbour have the same corners and point to each other. No triangle is in the queue
    /// twice, or in the queue and free.
    fn check(hull: &EPAConvexHullBuilder) {
        let used = usize::from(hull.high_watermark);
        assert!(hull.triangles[..used].iter().any(|triangle| !triangle.removed));
        for (t, triangle) in hull.triangles[..used].iter().enumerate().filter(|(_, triangle)| !triangle.removed) {
            for (i, edge) in triangle.edge.iter().enumerate() {
                let neighbour = &hull.triangles[usize::from(edge.neighbour_triangle.unwrap())];
                let back = neighbour.edge[usize::from(edge.neighbour_edge)];
                assert!(!neighbour.removed);
                assert_eq!((back.neighbour_triangle, usize::from(back.neighbour_edge)), (Some(t as u8), i));
                assert_eq!(back.start_idx, triangle.edge[(i + 1) % 3].start_idx);
            }
        }
        let mut seen = [false; MAX_TRIANGLES];
        let mut next_free = hull.next_free;
        while let Some(t) = next_free {
            assert!(!std::mem::replace(&mut seen[usize::from(t)], true));
            next_free = hull.triangles[usize::from(t)].next_free;
        }
        for &(_, t) in hull.triangle_queue.iter() {
            assert!(!std::mem::replace(&mut seen[usize::from(t)], true) && hull.triangles[usize::from(t)].in_queue);
        }
    }

    /// Does what the loops of `expand_polytope` do. Returns the number of points when the hull refuses one.
    fn add_points(
        hull: &mut EPAConvexHullBuilder,
        positions: &[SupportPoint; MAX_POINTS],
        num_points: usize,
        choose: Choose,
        is_facing: Facing,
    ) -> usize {
        hull.initialize(0, 1, 2, positions);
        let queue_all = choose(2) == 0;
        // The triangle of the queue is free after the point, as in the first loop, or after the next one, as in the main
        // loop, or it stays in the queue, as for the first points
        let (free_now, stays) = [(true, false), (false, false), (false, true)][choose(3)];
        let mut last = None;
        let mut idx = 3;
        while idx < num_points && hull.has_next_triangle() {
            let end = hull.triangle_queue.len() - 1;
            let next = choose(end + 1);
            hull.triangle_queue.swap(next, end);
            let (_, t) = hull.triangle_queue[end];
            let removed = hull.triangles[usize::from(t)].removed;
            if removed || !stays {
                hull.triangle_queue.pop();
            }
            if removed {
                hull.free_triangle(t);
                continue;
            }
            if !free_now
                && !stays
                && let Some(last) = last.replace(t)
            {
                hull.free_triangle(last);
            }
            let facing = is_facing(choose, hull, t);
            for (triangle, facing) in hull.triangles.iter_mut().zip(facing) {
                let side = if facing { 1.0 } else { -1.0 };
                (triangle.normal, triangle.centroid) = (Vec3::new(side, 0.0, 0.0), positions[idx].y - Vec3::axis_x());
            }
            if !hull.add_point(t, idx as u8, f32::MAX, positions) {
                return idx;
            }
            if free_now {
                hull.free_triangle(t);
            }
            if queue_all {
                for i in 0..hull.new_triangles.len() {
                    let new = hull.new_triangles[i];
                    if !hull.triangles[usize::from(new)].in_queue {
                        hull.push_queue(new);
                    }
                }
            }
            check(hull);
            idx += 1;
        }
        idx
    }

    fn positions(random: &mut Random) -> [SupportPoint; MAX_POINTS] {
        std::array::from_fn(|_| {
            let mut v = || random.range(-1.0, 1.0);
            SupportPoint { y: Vec3::new(v(), v(), v()), ..Default::default() }
        })
    }

    /// Tries all choices for the first 3 points.
    #[test]
    fn all_small_hulls() {
        let positions = positions(&mut Random::default());
        let mut hull = EPAConvexHullBuilder::default();
        // The choices of this run with their numbers of possibilities, as the digits of a number that counts up
        let mut choices: Vec<(usize, usize)> = Vec::new();
        let (mut num_runs, mut num_complete) = (0, 0);
        loop {
            let mut place = 0;
            let mut choose = |n| {
                if place == choices.len() {
                    choices.push((0, n));
                }
                place += 1;
                choices[place - 1].0
            };
            let any = |choose: Choose, hull: &EPAConvexHullBuilder, t: u8| {
                let used = usize::from(hull.high_watermark);
                std::array::from_fn(|i| i == usize::from(t) || i < used && !hull.triangles[i].removed && choose(2) == 1)
            };
            num_complete += u32::from(add_points(&mut hull, &positions, 6, &mut choose, &any) == 6);
            num_runs += 1;
            while choices.last().is_some_and(|&(choice, n)| choice + 1 == n) {
                choices.pop();
            }
            let Some((choice, _)) = choices.last_mut() else { break };
            *choice += 1;
        }
        println!("{num_runs} runs, {num_complete} with all points");
        assert!(num_runs > 10_000 && num_complete > 1_000);
    }

    /// Large hulls, until all triangles are in use.
    #[test]
    fn random_large_hulls() {
        let mut random = Random::new(3);
        let mut hull = EPAConvexHullBuilder::default();
        let (mut most_points, mut num_full, mut most_edges) = (0, 0, 0);
        for i in 0..5_000 {
            let positions = positions(&mut random);
            let most_facing = [2, 4, 8, 250][i % 4];
            // Neighbours of neighbours. A new corner keeps the edge of the hole in one piece; without one, it can break.
            let patch = |choose: Choose, hull: &EPAConvexHullBuilder, t: u8| {
                // All triangles: this fills the stack of `find_edge`
                if choose(100) == 0 {
                    return [true; MAX_TRIANGLES];
                }
                let (mut facing, mut corners) = ([false; MAX_TRIANGLES], [false; MAX_POINTS]);
                let mut patch = vec![t];
                facing[usize::from(t)] = true;
                hull.triangles[usize::from(t)].edge.iter().for_each(|e| corners[usize::from(e.start_idx)] = true);
                for _ in 1..1 + choose(most_facing) {
                    let from = &hull.triangles[usize::from(patch[choose(patch.len())])].edge[choose(3)];
                    let neighbour = from.neighbour_triangle.unwrap();
                    let edges = &hull.triangles[usize::from(neighbour)].edge;
                    let corner = usize::from(edges[usize::from((from.neighbour_edge + 2) % 3)].start_idx);
                    if !facing[usize::from(neighbour)] && (!corners[corner] || choose(200) == 0) {
                        (facing[usize::from(neighbour)], corners[corner]) = (true, true);
                        patch.push(neighbour);
                    }
                }
                facing
            };
            let mut choose = |n| random.bits() as usize % n;
            most_points = most_points.max(add_points(&mut hull, &positions, MAX_POINTS, &mut choose, &patch));
            most_edges = most_edges.max(hull.edges.len());
            num_full += u32::from(hull.high_watermark == 256 && hull.next_free.is_none());
        }
        println!("up to {most_points} points, {most_edges} edges, {num_full} times all triangles in use");
        assert!(most_points > 100 && num_full > 0);
    }
}
