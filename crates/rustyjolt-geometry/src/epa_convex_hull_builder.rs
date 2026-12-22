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
/// The index that means "no triangle".
const NONE: u16 = u16::MAX;

/// An edge of a triangle, and the triangle on the other side of it.
#[derive(Clone, Copy)]
pub struct Edge {
    /// Index of the triangle that neighbours this triangle.
    neighbour_triangle: u16,
    /// Index in `edge` of the neighbour that this edge is connected to.
    neighbour_edge: u8,
    /// Index of the position where this edge starts.
    pub start_idx: u8,
}

impl Default for Edge {
    fn default() -> Self {
        Self { neighbour_triangle: NONE, neighbour_edge: 0, start_idx: 0 }
    }
}

/// A triangle of the hull.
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
    next_free: u16,
}

impl Triangle {
    #[inline]
    fn new(idx: [u8; 3], positions: &[Vec3]) -> Self {
        debug_assert!(idx[0] != idx[1] && idx[0] != idx[2] && idx[1] != idx[2]);

        // Get vertex positions
        let [y0, y1, y2] = idx.map(|i| positions[usize::from(i)]);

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
        let normal = y10.cross_precise(if relative_to_0 { y20 } else { y21 });

        let mut t = Self {
            edge: idx.map(|start_idx| Edge { start_idx, ..Edge::default() }),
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
            let y10_dot_y10 = y10.length_sq();
            let (determinant, l0, l1);
            if relative_to_0 {
                let y10_dot_y20 = y10.dot(y20);
                let y0_dot_y10 = y0.dot(y10);
                let y0_dot_y20 = y0.dot(y20);
                determinant = difference_of_products(y10_dot_y10, y20_dot_y20, y10_dot_y20, y10_dot_y20);
                l0 = difference_of_products(y10_dot_y20, y0_dot_y20, y20_dot_y20, y0_dot_y10) / determinant;
                l1 = difference_of_products(y10_dot_y20, y0_dot_y10, y10_dot_y10, y0_dot_y20) / determinant;
            } else {
                let y10_dot_y21 = y10.dot(y21);
                let y1_dot_y10 = y1.dot(y10);
                let y1_dot_y21 = y1.dot(y21);
                determinant = difference_of_products(y10_dot_y10, y21_dot_y21, y10_dot_y21, y10_dot_y21);
                l0 = difference_of_products(y21_dot_y21, y1_dot_y10, y10_dot_y21, y1_dot_y21) / determinant;
                l1 = difference_of_products(y10_dot_y21, y1_dot_y10, y10_dot_y10, y1_dot_y21) / determinant;
            }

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

type Edges = StaticArray<Edge, MAX_EDGE_LENGTH>;
/// Indices of triangles.
pub type NewTriangles = StaticArray<u16, MAX_EDGE_LENGTH>;

/// A convex hull builder specifically made for the EPA penetration depth calculation. It trades accuracy for speed and
/// will simply abort if the hull forms defects due to numerical precision problems.
///
/// C++ links the triangles with pointers, here they are indices in `triangles`. The caller owns the positions.
pub struct EPAConvexHullBuilder {
    /// The triangles, in use or in the list of free triangles.
    pub triangles: [Triangle; MAX_TRIANGLES],
    /// First of the free triangles.
    next_free: u16,
    /// From here the triangles were never used.
    high_watermark: u16,
    /// Triangles that still need to be checked (if not removed), a heap with the closest to the origin in front.
    triangle_queue: StaticArray<u16, MAX_TRIANGLES>,
}

impl EPAConvexHullBuilder {
    /// Starts the hull with 2 triangles, back to back. C++ calls it `Initialize`.
    pub fn new(idx1: u8, idx2: u8, idx3: u8, positions: &[Vec3]) -> Self {
        let mut hull = Self {
            triangles: [Triangle::default(); MAX_TRIANGLES],
            next_free: NONE,
            high_watermark: 2,
            triangle_queue: StaticArray::default(),
        };
        hull.triangles[0] = Triangle::new([idx1, idx2, idx3], positions);
        hull.triangles[1] = Triangle::new([idx1, idx3, idx2], positions);

        // Link triangles edges
        hull.link_triangle(0, 0, 1, 2);
        hull.link_triangle(0, 1, 1, 1);
        hull.link_triangle(0, 2, 1, 0);

        // Always add both triangles to the priority queue
        hull.push_queue(0);
        hull.push_queue(1);
        hull
    }

    /// Checks if there's another triangle to process from the queue.
    pub fn has_next_triangle(&self) -> bool {
        !self.triangle_queue.is_empty()
    }

    /// The triangle in the queue that is closest to the origin. The queue must not be empty.
    pub fn peek_closest_triangle_in_queue(&self) -> u16 {
        self.triangle_queue[0]
    }

    /// Removes the closest triangle from the queue, which must not be empty.
    pub fn pop_closest_triangle_from_queue(&mut self) -> u16 {
        let triangles = &self.triangles;
        binary_heap_pop(&mut self.triangle_queue, |&t1, &t2| Self::is_further(triangles, t1, t2));
        self.triangle_queue.pop().expect("the caller checked has_next_triangle")
    }

    fn push_queue(&mut self, t: u16) {
        self.triangle_queue.push(t);
        self.triangles[usize::from(t)].in_queue = true;
        let triangles = &self.triangles;
        binary_heap_push(&mut self.triangle_queue, |&t1, &t2| Self::is_further(triangles, t1, t2));
    }

    /// The order of the queue. C++ calls it `sTriangleSorter`.
    #[inline(always)]
    fn is_further(triangles: &[Triangle; MAX_TRIANGLES], t1: u16, t2: u16) -> bool {
        triangles[usize::from(t1)].closest_len_sq > triangles[usize::from(t2)].closest_len_sq
    }

    /// Finds the triangle on which `position` is the furthest to the front.
    /// This works as long as all points have been added with `add_point(..., f32::MAX, ...)`.
    pub fn find_facing_triangle(&self, position: Vec3) -> Option<u16> {
        let mut best = None;
        let mut best_dist_sq = 0.0;
        for &i in self.triangle_queue.iter() {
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

    /// Adds point `idx` to the hull. `facing_triangle` must face it. Returns the new triangles, or `None` if this
    /// failed; then the hull is not valid any more.
    pub fn add_point(
        &mut self,
        facing_triangle: u16,
        idx: u8,
        closest_dist_sq: f32,
        positions: &[Vec3],
    ) -> Option<NewTriangles> {
        // Find edge of convex hull of triangles that are not facing the new vertex w
        let edges = self.find_edge(facing_triangle, positions[usize::from(idx)])?;

        // Create new triangles
        let mut new_triangles = NewTriangles::default();
        let num_edges = edges.len();
        for i in 0..num_edges {
            let next = edges[(i + 1) % num_edges].start_idx;
            let nt = self.create_triangle([edges[i].start_idx, next, idx], positions)?;
            new_triangles.push(nt);

            // Check if we need to put this triangle in the priority queue: for the main algorithm, or for when the
            // origin is not inside the hull yet
            let t = &self.triangles[usize::from(nt)];
            if (t.closest_point_interior && t.closest_len_sq < closest_dist_sq) || t.closest_len_sq < 0.0 {
                self.push_queue(nt);
            }
        }

        // Link edges
        for i in 0..num_edges {
            let nt = new_triangles[i];
            self.link_triangle(nt, 0, edges[i].neighbour_triangle, edges[i].neighbour_edge);
            self.link_triangle(nt, 1, new_triangles[(i + 1) % num_edges], 2);
        }
        Some(new_triangles)
    }

    /// Returns `None` when all triangles are in use.
    fn create_triangle(&mut self, idx: [u8; 3], positions: &[Vec3]) -> Option<u16> {
        let mut t = self.next_free;
        if t != NONE {
            // Entry available from the free list
            self.next_free = self.triangles[usize::from(t)].next_free;
        } else {
            // Allocate from never used before triangle store
            t = self.high_watermark;
            if usize::from(t) >= MAX_TRIANGLES {
                return None;
            }
            self.high_watermark += 1;
        }
        self.triangles[usize::from(t)] = Triangle::new(idx, positions);
        Some(t)
    }

    /// Makes a triangle available again. It must be removed from the hull and from the queue.
    pub fn free_triangle(&mut self, t: u16) {
        let triangle = &mut self.triangles[usize::from(t)];
        debug_assert!(triangle.removed);
        debug_assert!(triangle.edge.iter().all(|e| e.neighbour_triangle == NONE));
        triangle.next_free = self.next_free;
        self.next_free = t;
    }

    /// Links an edge of a triangle to an edge of another triangle.
    fn link_triangle(&mut self, t1: u16, edge1: u8, t2: u16, edge2: u8) {
        let (i1, i2) = (usize::from(edge1), usize::from(edge2));
        let (e1, e2) = (self.triangles[usize::from(t1)].edge, self.triangles[usize::from(t2)].edge);

        // Check not connected yet
        debug_assert!(e1[i1].neighbour_triangle == NONE);
        debug_assert!(e2[i2].neighbour_triangle == NONE);

        // Check vertices match
        debug_assert!(e1[i1].start_idx == e2[(i2 + 1) % 3].start_idx);
        debug_assert!(e2[i2].start_idx == e1[(i1 + 1) % 3].start_idx);

        // Link up
        self.triangles[usize::from(t1)].edge[i1] =
            Edge { neighbour_triangle: t2, neighbour_edge: edge2, start_idx: e1[i1].start_idx };
        self.triangles[usize::from(t2)].edge[i2] =
            Edge { neighbour_triangle: t1, neighbour_edge: edge1, start_idx: e2[i2].start_idx };
    }

    /// Unlinks a triangle from its neighbours.
    fn unlink_triangle(&mut self, t: u16) {
        for i in 0..3 {
            let edge = self.triangles[usize::from(t)].edge[i];
            if edge.neighbour_triangle != NONE {
                let neighbour = &mut self.triangles[usize::from(edge.neighbour_triangle)];
                let neighbour_edge = &mut neighbour.edge[usize::from(edge.neighbour_edge)];

                // Validate that neighbour points to us
                debug_assert!(neighbour_edge.neighbour_triangle == t);
                debug_assert!(usize::from(neighbour_edge.neighbour_edge) == i);

                // Unlink
                neighbour_edge.neighbour_triangle = NONE;
                self.triangles[usize::from(t)].edge[i].neighbour_triangle = NONE;
            }
        }

        // If this triangle is not in the priority queue, we can delete it now
        if !self.triangles[usize::from(t)].in_queue {
            self.free_triangle(t);
        }
    }

    /// Given one triangle that faces `vertex`, finds the edges of the triangles that are not facing `vertex`.
    /// Will flag all triangles that face it as removed.
    fn find_edge(&mut self, facing_triangle: u16, vertex: Vec3) -> Option<Edges> {
        // Should start with a facing triangle
        debug_assert!(self.triangles[usize::from(facing_triangle)].is_facing(vertex));

        // Flag as removed
        self.triangles[usize::from(facing_triangle)].removed = true;

        // Instead of recursing, we build our own stack with the information we need: triangle, first edge and number of
        // the next edge to visit
        let mut edges = Edges::default();
        let mut stack = [(0_u16, 0_u8, 0_u8); MAX_EDGE_LENGTH];
        stack[0] = (facing_triangle, 0, 0);
        let mut stack_size = 1;

        // Next index that we expect to find, if we don't then there are 'islands'
        let mut next_expected_start_idx = None;

        while stack_size > 0 {
            let (t, first_edge, iter) = &mut stack[stack_size - 1];
            if *iter >= 3 {
                // This triangle needs to be removed, unlink it now
                self.unlink_triangle(*t);
                stack_size -= 1;
                continue;
            }

            // Visit neighbour
            let e = self.triangles[usize::from(*t)].edge[usize::from((*first_edge + *iter) % 3)];
            *iter += 1;
            if e.neighbour_triangle == NONE {
                continue;
            }
            let n = &mut self.triangles[usize::from(e.neighbour_triangle)];
            if n.removed {
                continue;
            }

            // Check if vertex is on the front side of this triangle
            if n.is_facing(vertex) {
                // Vertex on front, this triangle needs to be removed
                n.removed = true;

                // Add element to the stack of elements to visit. We don't need to test its first edge since we came
                // from it. C++ writes past the end of a full stack.
                *stack.get_mut(stack_size)? = (e.neighbour_triangle, e.neighbour_edge, 1);
                stack_size += 1;
            } else {
                // Detect if edge doesn't connect to previous edge, if this happens we have found an 'island' which
                // means the newly added point is so close to the triangles of the hull that we classified some (nearly)
                // coplanar triangles as before and some behind the point. At this point we just abort adding the point
                // because we've reached numerical precision.
                // Note that we do not need to test if the first and last edge connect, since when there are islands
                // there should be at least 2 disconnects.
                if next_expected_start_idx.is_some_and(|idx| idx != e.start_idx) {
                    return None;
                }

                // Next expected index is the start index of our neighbour's edge
                next_expected_start_idx = Some(n.edge[usize::from(e.neighbour_edge)].start_idx);

                // Vertex behind, keep edge. C++ writes past the end of a full array.
                if edges.len() == MAX_EDGE_LENGTH {
                    return None;
                }
                edges.push(e);
            }
        }

        // Assert that we have a fully connected loop
        debug_assert!(edges.is_empty() || Some(edges[0].start_idx) == next_expected_start_idx);

        // When we start with two triangles facing away from each other and adding a point that is on the plane,
        // sometimes we consider the point in front of both causing both triangles to be removed resulting in an empty
        // edge list. In this case we fail to add the point which will result in no collision reported (the shapes are
        // contacting in 1 point so there's 0 penetration)
        if edges.len() >= 3 { Some(edges) } else { None }
    }
}
