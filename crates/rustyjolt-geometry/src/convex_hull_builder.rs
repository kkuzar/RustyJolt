// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::closest_point::get_closest_point_on_line;
use crate::convex_hull_builder_2d::{ConvexHullBuilder2D, ConvexHullResult, add_conflict};
use rustyjolt_math::{Vec3, Vec4, square, std_max, std_min};
use std::fmt;
use std::mem::{swap, take};

/// Tells why no hull got created. In C++ these are values of `ConvexHullBuilder::EResult`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConvexHullError {
    /// Too few points to create a hull.
    TooFewPoints,
    /// Too few faces in the created hull (signifies precision errors during building).
    TooFewFaces,
    /// Degenerate hull detected.
    Degenerate,
}

impl fmt::Display for ConvexHullError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(match self {
            Self::TooFewPoints => "Need at least 3 points to make a hull",
            Self::TooFewFaces => "Too few faces in hull",
            Self::Degenerate => "Could not find a suitable initial triangle because its area was too small",
        })
    }
}

impl std::error::Error for ConvexHullError {}

/// A face of the created hull.
#[derive(Clone, Debug)]
pub struct Face {
    /// The normal, its length is 2 times the area of the face.
    pub normal: Vec3,
    /// The center.
    pub centroid: Vec3,
    /// The indices of the positions that form the face, counter clockwise.
    pub indices: Vec<u32>,
}

/// The point that is furthest outside of the hull, see [`ConvexHullBuilder::determine_max_error`].
#[derive(Clone, Copy, Debug)]
pub struct MaxError {
    /// Index of the face that caused the error.
    pub face: Option<usize>,
    /// The maximum distance of a point to the hull.
    pub error: f32,
    /// The index of the point that had this distance.
    pub position_idx: Option<usize>,
    /// Points that are less than this distance from the hull are considered on the hull. This should be used as a lower
    /// bound for the allowed error.
    pub coplanar_distance: f32,
}

/// Creates hulls as accurately as possible, for offline processing.
pub struct ConvexHullBuilder<'a> {
    positions: &'a [Vec3],
    faces: Vec<Face>,
}

/// Minimal square area of a triangle (used for merging and checking if a triangle is degenerate)
const MIN_TRIANGLE_AREA_SQ: f32 = 1.0e-12;

/// Extra slop used to determine if the hull is coplanar / a point is on a face.
const COPLANAR_SLOP_FACTOR: f32 = 6.0;

impl<'a> ConvexHullBuilder<'a> {
    /// Takes the positions of which [`ConvexHullBuilder::initialize`] makes the hull.
    pub fn new(positions: &'a [Vec3]) -> Self {
        Self { positions, faces: Vec::new() }
    }

    /// Builds the hull. Points that are closer to the hull than `tolerance` are discarded.
    /// Use `usize::MAX` for no limit of the number of vertices.
    pub fn initialize(&mut self, max_vertices: usize, tolerance: f32) -> Result<ConvexHullResult, ConvexHullError> {
        self.faces.clear();
        let positions = self.positions;

        // Test that we have at least 3 points
        if positions.len() < 3 {
            return Err(ConvexHullError::TooFewPoints);
        }

        // Determine a suitable tolerance for detecting that points are coplanar
        let coplanar_tolerance_sq = square(self.determine_coplanar_distance());

        // Increase desired tolerance if accuracy doesn't allow it
        let tolerance_sq = std_max(coplanar_tolerance_sq, square(tolerance));

        // Finds the point with the highest value. None is found when every value is NaN.
        let find_furthest = |exclude: &[usize], value: &dyn Fn(Vec3) -> f32| {
            let mut best = (None, -1.0);
            for (i, &v) in positions.iter().enumerate() {
                if !exclude.contains(&i) {
                    let value = value(v);
                    if value > best.1 {
                        best = (Some(i), value);
                    }
                }
            }
            best
        };

        // Find point furthest from the origin
        let (Some(idx1), _) = find_furthest(&[], &|v| v.length_sq()) else {
            return Err(ConvexHullError::Degenerate);
        };
        let p1 = positions[idx1];

        // Find point that is furthest away from this point
        let (Some(idx2), _) = find_furthest(&[idx1], &|v| (v - p1).length_sq()) else {
            return Err(ConvexHullError::Degenerate);
        };
        let p2 = positions[idx2];

        // Find point that forms the biggest triangle
        let (Some(idx3), best_triangle_area_sq) = find_furthest(&[idx1, idx2], &|v| (p1 - v).cross(p2 - v).length_sq())
        else {
            return Err(ConvexHullError::Degenerate);
        };
        if best_triangle_area_sq < MIN_TRIANGLE_AREA_SQ {
            return Err(ConvexHullError::Degenerate);
        }
        let p3 = positions[idx3];
        let (i1, mut i2, mut i3) = (idx1 as u32, idx2 as u32, idx3 as u32);

        // Check if we have only 3 vertices
        if positions.len() == 3 {
            // Create two triangles (back to back)
            for indices in [vec![i1, i2, i3], vec![i1, i3, i2]] {
                let (normal, centroid) = normal_and_centroid(self.vertices(&indices));
                self.faces.push(Face { normal, centroid, indices });
            }
            return Ok(ConvexHullResult::Success);
        }

        // Find point that forms the biggest tetrahedron
        let initial_plane_normal = (p2 - p1).cross(p3 - p1).normalized();
        let initial_plane_centroid = (p1 + p2 + p3) / 3.0;
        let mut idx4 = None;
        let mut max_dist = 0.0_f32;
        for (i, &v) in positions.iter().enumerate() {
            if i != idx1 && i != idx2 && i != idx3 {
                let dist = (v - initial_plane_centroid).dot(initial_plane_normal);
                if dist.abs() > max_dist.abs() {
                    max_dist = dist;
                    idx4 = Some(i as u32);
                }
            }
        }

        // Check if the hull is coplanar
        if square(max_dist) <= square(COPLANAR_SLOP_FACTOR) * coplanar_tolerance_sq {
            // First project all points in 2D space
            let base1 = initial_plane_normal.get_normalized_perpendicular();
            let base2 = initial_plane_normal.cross(base1);
            let positions_2d: Vec<_> = positions.iter().map(|&v| Vec3::new(base1.dot(v), base2.dot(v), 0.0)).collect();

            // Build hull
            let (result, indices) =
                ConvexHullBuilder2D::new(&positions_2d).initialize(i1, i2, i3, max_vertices, tolerance);

            // Create faces (back to back)
            let (normal, centroid) = normal_and_centroid(self.vertices(&indices));
            let reversed = indices.iter().rev().copied().collect();
            self.faces.push(Face { normal, centroid, indices });
            self.faces.push(Face { normal: -normal, centroid, indices: reversed });
            return Ok(result);
        }

        // Only a coordinate that is NaN leads to this
        let Some(i4) = idx4 else { return Err(ConvexHullError::Degenerate) };

        // Ensure the planes are facing outwards
        if max_dist < 0.0 {
            swap(&mut i2, &mut i3);
        }

        let mut hull =
            Hull { positions, faces: Vec::new(), face_order: Vec::new(), edges: Vec::new(), coplanar_list: Vec::new() };
        let result = hull.build([i1, i2, i3, i4], max_vertices, coplanar_tolerance_sq, tolerance_sq);
        let result = result.ok_or(ConvexHullError::TooFewFaces)?;
        self.faces = hull
            .face_order
            .iter()
            .map(|&f| Face {
                normal: hull.faces[f].normal,
                centroid: hull.faces[f].centroid,
                indices: hull.ring(f).map(|e| hull.edges[e].start_idx).collect(),
            })
            .collect();

        // Check if we are left with a hull. It is possible that hull building fails if the points are nearly coplanar.
        if result == ConvexHullResult::Success && self.faces.len() < 2 {
            return Err(ConvexHullError::TooFewFaces);
        }
        Ok(result)
    }

    /// The number of positions that the hull uses.
    pub fn get_num_vertices_used(&self) -> usize {
        count_distinct(self.positions.len(), self.faces.iter().flat_map(|f| f.indices.iter().copied()))
    }

    /// Tests if the hull contains the polygon `indices` (counter clockwise). As in C++, a face with more vertices also
    /// counts when its first ones are `indices`.
    pub fn contains_face(&self, indices: &[u32]) -> bool {
        self.faces.iter().any(|f| {
            indices.iter().position(|&i| i == f.indices[0]).is_some_and(|p| {
                let rotated = indices[p..].iter().chain(&indices[..p]).cycle();
                f.indices.iter().zip(rotated).take_while(|(a, b)| a == b).count() == indices.len()
            })
        })
    }

    /// The center of mass and the volume of the hull.
    pub fn get_center_of_mass_and_volume(&self) -> (Vec3, f32) {
        // Fourth point is the average of all face centroids
        let mut v4 = Vec3::zero();
        for f in &self.faces {
            v4 += f.centroid;
        }
        v4 /= self.faces.len() as f32;

        // Calculate mass and center of mass of this convex hull by summing all tetrahedrons
        let mut volume = 0.0;
        let mut center_of_mass = Vec3::zero();
        for f in &self.faces {
            // Create a triangle fan
            let mut vertices = self.vertices(&f.indices);
            let (Some(v1), Some(mut v2)) = (vertices.next(), vertices.next()) else { continue };
            for v3 in vertices {
                // Calculate center of mass and mass of this tetrahedron,
                // see: https://en.wikipedia.org/wiki/Tetrahedron#Volume
                let volume_tetrahedron = (v1 - v4).dot((v2 - v4).cross(v3 - v4)); // Needs to be divided by 6, postpone this until the end of the loop
                let center_of_mass_tetrahedron = v1 + v2 + v3 + v4; // Needs to be divided by 4, postpone this until the end of the loop

                // Accumulate results
                volume += volume_tetrahedron;
                center_of_mass += volume_tetrahedron * center_of_mass_tetrahedron;

                // Update v2 for next triangle
                v2 = v3;
            }
        }

        // Calculate center of mass, fall back to average point in case there is no volume (everything is on a plane in
        // this case)
        if volume > f32::EPSILON {
            center_of_mass /= 4.0 * volume;
        } else {
            center_of_mass = v4;
        }
        (center_of_mass, volume / 6.0)
    }

    /// Determines the point that is furthest outside of the hull and how far it is outside of the hull (which indicates
    /// a failure during hull building).
    pub fn determine_max_error(&self) -> MaxError {
        let coplanar_distance = self.determine_coplanar_distance();

        // This measures the distance from a polygon to the furthest point outside of the hull
        let mut max = MaxError { face: None, error: 0.0, position_idx: None, coplanar_distance };

        for (i, &v) in self.positions.iter().enumerate() {
            // This measures the closest edge from all faces to point v
            // Note that we take the min of all faces since there may be multiple near coplanar faces so if we were to
            // test this per face we may find that a point is outside of a polygon and mark it as an error, while it is
            // actually inside a nearly coplanar polygon.
            let mut min_edge_dist_sq = f32::MAX;
            let mut min_edge_dist_face = None;

            for (face, f) in self.faces.iter().enumerate() {
                // Check if point is on or in front of plane
                let plane_dist = f.normal.dot(v - f.centroid) / f.normal.length();
                if plane_dist > -COPLANAR_SLOP_FACTOR * coplanar_distance {
                    // Check distance to the edges of this face
                    let edge_dist_sq = distance_to_edge_sq(v, f.normal, self.vertices(&f.indices));
                    if edge_dist_sq < min_edge_dist_sq {
                        min_edge_dist_sq = edge_dist_sq;
                        min_edge_dist_face = Some(face);
                    }

                    // If the point is inside the polygon and the point is in front of the plane, measure the distance
                    if edge_dist_sq == 0.0 && plane_dist > max.error {
                        max = MaxError { face: Some(face), error: plane_dist, position_idx: Some(i), ..max };
                    }
                }
            }

            // If the minimum distance to an edge is further than our current max error, we use that as max error
            let min_edge_dist = min_edge_dist_sq.sqrt();
            if min_edge_dist_face.is_some() && min_edge_dist > max.error {
                max = MaxError { face: min_edge_dist_face, error: min_edge_dist, position_idx: Some(i), ..max };
            }
        }
        max
    }

    /// The faces of the hull.
    pub fn get_faces(&self) -> &[Face] {
        &self.faces
    }

    /// Determines a suitable tolerance for detecting that points are coplanar.
    fn determine_coplanar_distance(&self) -> f32 {
        // Formula as per: Implementing Quickhull - Dirk Gregorius.
        let vmax = self.positions.iter().fold(Vec3::zero(), |vmax, v| Vec3::max(vmax, v.abs()));
        3.0 * f32::EPSILON * (vmax.get_x() + vmax.get_y() + vmax.get_z())
    }

    fn vertices(&self, indices: &[u32]) -> impl DoubleEndedIterator<Item = Vec3> + Clone {
        indices.iter().map(|&i| self.positions[i as usize])
    }
}

/// Calculates the normal and the centroid of a face.
fn normal_and_centroid(mut vertices: impl Iterator<Item = Vec3>) -> (Vec3, Vec3) {
    // Get the points that we use to construct a triangle fan
    let y0 = vertices.next().unwrap_or(Vec3::zero());
    let mut y1 = vertices.next().unwrap_or(y0);

    // Start accumulating the centroid and the normal
    let mut centroid = y0 + y1;
    let mut n = 2;
    let mut normal = Vec3::zero();

    // Loop over remaining edges accumulating normals in a triangle fan fashion
    for y2 in vertices {
        // Calculate edges (counter clockwise)
        let e0 = y1 - y0;
        let e1 = y2 - y1;
        let e2 = y0 - y2;

        // The best normal is calculated by using the two shortest edges
        // See: https://box2d.org/posts/2014/01/troublesome-triangle/
        // The difference in normals is most pronounced when one edge is much smaller than the others (in which case the
        // others must have roughly the same length). Therefore we can suffice by just picking the shortest from 2 edges
        // and use that with the 3rd edge to calculate the normal.
        // We first check which of the edges is shorter: e1 or e2
        let e1_shorter_than_e2 = Vec4::less(e1.dot_v4(e1), e2.dot_v4(e2));
        normal += Vec3::select(e2.cross(e0), e0.cross(e1), e1_shorter_than_e2);

        // Accumulate centroid
        centroid += y2;
        n += 1;

        // Update y1 for next triangle
        y1 = y2;
    }
    (normal, centroid / n as f32)
}

/// Returns 0 if the projection of `point` on the plane of a face is inside the face, otherwise the squared distance to
/// the closest edge.
fn distance_to_edge_sq(point: Vec3, normal: Vec3, vertices: impl Iterator<Item = Vec3> + Clone) -> f32 {
    let mut all_inside = true;
    let mut edge_dist_sq = f32::MAX;

    // Test if it is inside the edges of the polygon
    let mut p1 = vertices.clone().last().unwrap_or(point);
    for p2 in vertices {
        if (p2 - p1).cross(point - p1).dot(normal) < 0.0 {
            // It is outside
            all_inside = false;

            // Measure distance to this edge
            edge_dist_sq = std_min(edge_dist_sq, get_closest_point_on_line(p1 - point, p2 - point).0.length_sq());
        }
        p1 = p2;
    }
    if all_inside { 0.0 } else { edge_dist_sq }
}

/// The number of different values in `indices`, which are less than `count`.
fn count_distinct(count: usize, indices: impl Iterator<Item = u32>) -> usize {
    let mut used = vec![false; count];
    indices.filter(|&i| !std::mem::replace(&mut used[i as usize], true)).count()
}

/// The null pointer of C++.
const NONE: usize = usize::MAX;

/// An edge of a hull under construction. C++ uses pointers instead of indices.
struct Edge {
    /// Face that this edge belongs to, `NONE` when C++ has deleted the edge
    face: usize,
    /// Next edge of this face
    next: usize,
    /// Edge that this edge is connected to or `NONE`
    neighbour: usize,
    /// The position where this edge starts
    start_idx: u32,
}

/// A face of a hull under construction.
struct HullFace {
    normal: Vec3,
    centroid: Vec3,
    /// The positions that are closest to this face. The last one is the furthest away.
    conflict_list: Vec<u32>,
    first_edge: usize,
    /// Squared distance of the last point of the conflict list
    furthest_point_distance_sq: f32,
    /// The face is no longer part of the hull
    removed: bool,
    /// C++ has deleted the face and its edges
    freed: bool,
}

/// An edge that connects a face that stays with a face that will be removed.
struct FullEdge {
    neighbour: usize,
    start_idx: u32,
    end_idx: u32,
}

/// A point that is coplanar to a face but outside of the face, these are added to the hull at the end.
struct Coplanar {
    position_idx: u32,
    /// Distance to the edge of closest face (should be > 0)
    distance_sq: f32,
}

/// A hull under construction.
///
/// Rounding errors can make the faces inconsistent: an edge can have a neighbour that has another neighbour or that is
/// deleted. C++ continues, and uses a null pointer or freed memory or never stops if it needs such an edge. Only then the
/// functions here return `None`. The edges of a face always form a ring that belongs to no other face, and a face that is
/// not removed has at least 3 edges, so every loop stops. This is an argument that `tests/convex_hull_robustness.rs` tests,
/// not a proof.
struct Hull<'a> {
    positions: &'a [Vec3],
    /// All faces, also those that are removed
    faces: Vec<HullFace>,
    /// The faces that are part of the hull, in the order of C++
    face_order: Vec<usize>,
    /// All edges, also those of removed faces
    edges: Vec<Edge>,
    coplanar_list: Vec<Coplanar>,
}

impl Hull<'_> {
    fn build(
        &mut self,
        indices: [u32; 4],
        max_vertices: usize,
        coplanar_tolerance_sq: f32,
        tolerance_sq: f32,
    ) -> Option<ConvexHullResult> {
        // Create tetrahedron. The edges of face i are 3 * i, 3 * i + 1 and 3 * i + 2.
        let [idx1, idx2, idx3, idx4] = indices;
        let mut new_faces = vec![
            self.create_triangle(idx1, idx2, idx4),
            self.create_triangle(idx2, idx3, idx4),
            self.create_triangle(idx3, idx1, idx4),
            self.create_triangle(idx1, idx3, idx2),
        ];
        for (edge1, edge2) in [(0, 11), (1, 5), (2, 7), (3, 10), (4, 8), (6, 9)] {
            self.link_face(edge1, edge2);
        }

        // Build the initial conflict lists
        for idx in 0..self.positions.len() as u32 {
            if !indices.contains(&idx) {
                self.assign_point_to_face(idx, &new_faces, tolerance_sq);
            }
        }

        // Overestimate of the actual amount of vertices we use, for limiting the amount of vertices in the hull
        let mut num_vertices_used = 4;

        // Loop through the remainder of the points and add them
        loop {
            // Find the face with the furthest point on it
            let mut face_with_furthest_point = None;
            let mut furthest_dist_sq = 0.0;
            for &f in &self.face_order {
                if self.faces[f].furthest_point_distance_sq > furthest_dist_sq {
                    furthest_dist_sq = self.faces[f].furthest_point_distance_sq;
                    face_with_furthest_point = Some(f);
                }
            }

            let (face, furthest_point_idx) = if let Some(face) = face_with_furthest_point {
                // Take the furthest point
                (face, self.faces[face].conflict_list.pop()?)
            } else {
                // Try to assign points to faces (this also recalculates the distance to the hull for the coplanar
                // vertices)
                let mut added = false;
                let faces = take(&mut self.face_order);
                for c in take(&mut self.coplanar_list) {
                    added |= self.assign_point_to_face(c.position_idx, &faces, tolerance_sq);
                }
                self.face_order = faces;

                // If we were able to assign a point, loop again to pick it up
                if added {
                    continue;
                }

                // Take the vertex that is furthest from the hull and the face for which it is furthest away, until there
                // is such a face
                let mut next = None;
                while next.is_none()
                    && let Some(idx) = self.take_furthest_coplanar()
                {
                    let (face, _) = self.get_face_for_point(self.position(idx), &self.face_order);
                    next = face.map(|face| (face, idx));
                }

                // If there are no more vertices, we're done
                let Some(next) = next else { return Some(ConvexHullResult::Success) };
                next
            };

            // Check if we have a limit on the max vertices that we should produce
            if num_vertices_used >= max_vertices {
                // Count the actual amount of used vertices (we did not take the removal of any vertices into account)
                let used = self.face_order.iter().flat_map(|&f| self.ring(f)).map(|e| self.edges[e].start_idx);
                num_vertices_used = count_distinct(self.positions.len(), used);

                // Check if there are too many
                if num_vertices_used >= max_vertices {
                    return Some(ConvexHullResult::MaxVerticesReached);
                }
            }

            // We're about to add another vertex
            num_vertices_used += 1;

            // Add the point to the hull
            new_faces = self.add_point(face, furthest_point_idx, coplanar_tolerance_sq)?;

            // Redistribute points on conflict lists belonging to removed faces
            for i in 0..self.face_order.len() {
                let face = self.face_order[i];
                if self.faces[face].removed {
                    for idx in take(&mut self.faces[face].conflict_list) {
                        self.assign_point_to_face(idx, &new_faces, tolerance_sq);
                    }
                }
            }

            // Drop the faces that we removed in add_point
            self.face_order.retain(|&f| {
                let face = &mut self.faces[f];
                face.freed = face.removed;
                !face.removed
            });
        }
    }

    fn position(&self, idx: u32) -> Vec3 {
        self.positions[idx as usize]
    }

    /// The edges of a face.
    fn ring(&self, face: usize) -> impl Iterator<Item = usize> + Clone {
        let first = self.faces[face].first_edge;
        std::iter::successors(Some(first), move |&e| Some(self.edges[e].next).filter(|&next| next != first))
    }

    /// The vertices of a face.
    fn vertices(&self, face: usize) -> impl Iterator<Item = Vec3> + Clone {
        self.ring(face).map(|e| self.position(self.edges[e].start_idx))
    }

    fn get_previous_edge(&self, edge: usize) -> usize {
        let mut prev_edge = edge;
        while self.edges[prev_edge].next != edge {
            prev_edge = self.edges[prev_edge].next;
        }
        prev_edge
    }

    /// The neighbour of `edge` and its face, if C++ can use them.
    fn neighbour(&self, edge: usize) -> Option<(usize, usize)> {
        let neighbour = self.edges[edge].neighbour;
        let face = self.edges.get(neighbour)?.face;
        (!self.faces.get(face)?.freed).then_some((neighbour, face))
    }

    fn calculate_normal_and_centroid(&mut self, face: usize) {
        let (normal, centroid) = normal_and_centroid(self.vertices(face));
        self.faces[face].normal = normal;
        self.faces[face].centroid = centroid;
    }

    fn is_facing(&self, face: usize, position: Vec3) -> bool {
        let face = &self.faces[face];
        debug_assert!(!face.removed);
        face.normal.dot(position - face.centroid) > 0.0
    }

    /// Finds the face for which `point` is furthest to the front and the squared distance to its plane.
    fn get_face_for_point(&self, point: Vec3, faces: &[usize]) -> (Option<usize>, f32) {
        let mut best = (None, 0.0);
        for &f in faces {
            let face = &self.faces[f];
            if !face.removed {
                // Determine distance to face
                let dot = face.normal.dot(point - face.centroid);
                if dot > 0.0 {
                    let dist_sq = dot * dot / face.normal.length_sq();
                    if dist_sq > best.1 {
                        best = (Some(f), dist_sq);
                    }
                }
            }
        }
        best
    }

    /// Assigns a position to the face of `faces` that it is furthest in front of. Returns false if it was discarded or
    /// added to the coplanar list, because it is closer to the plane of the face than the tolerance.
    fn assign_point_to_face(&mut self, position_idx: u32, faces: &[usize], tolerance_sq: f32) -> bool {
        let point = self.position(position_idx);

        // Find the face for which the point is furthest away
        let (Some(best_face), best_dist_sq) = self.get_face_for_point(point, faces) else { return false };

        // Check if this point is within the tolerance margin to the plane
        if best_dist_sq <= tolerance_sq {
            // Check distance to edges
            let distance_sq = distance_to_edge_sq(point, self.faces[best_face].normal, self.vertices(best_face));
            if distance_sq > tolerance_sq {
                // Point is outside of the face and too far away to discard
                self.coplanar_list.push(Coplanar { position_idx, distance_sq });
            }
            return false;
        }

        // This point is in front of the face, add it to the conflict list
        let face = &mut self.faces[best_face];
        add_conflict(&mut face.conflict_list, &mut face.furthest_point_distance_sq, position_idx, best_dist_sq);
        true
    }

    /// Removes the point that is furthest from the hull from the coplanar list.
    fn take_furthest_coplanar(&mut self) -> Option<u32> {
        let mut best_idx = 0;
        for (idx, c) in self.coplanar_list.iter().enumerate() {
            if c.distance_sq > self.coplanar_list[best_idx].distance_sq {
                best_idx = idx;
            }
        }
        (!self.coplanar_list.is_empty()).then(|| self.coplanar_list.swap_remove(best_idx).position_idx)
    }

    /// Adds a point to the hull and returns the new faces, of which some can be removed again.
    fn add_point(&mut self, facing_face: usize, idx: u32, coplanar_tolerance_sq: f32) -> Option<Vec<usize>> {
        // Find edge of convex hull of faces that are not facing the new vertex
        let edges = self.find_edge(facing_face, self.position(idx))?;

        // Create new faces
        let first_edge = self.edges.len();
        let new_faces: Vec<_> = edges.iter().map(|e| self.create_triangle(e.start_idx, e.end_idx, idx)).collect();

        // Link edges
        for (i, e) in edges.iter().enumerate() {
            self.link_face(first_edge + 3 * i, e.neighbour);
            self.link_face(first_edge + 3 * i + 1, first_edge + 3 * ((i + 1) % edges.len()) + 2);
        }

        // Loop on faces that were modified until nothing needs to be checked anymore
        let mut affected_faces = new_faces.clone();
        while let Some(face) = affected_faces.pop() {
            if !self.faces[face].removed {
                // Merge with neighbour if this is a degenerate face
                self.merge_degenerate_face(face, &mut affected_faces)?;

                // Merge with coplanar neighbours (or when the neighbour forms a concave edge)
                if !self.faces[face].removed {
                    self.merge_coplanar_or_concave_faces(face, coplanar_tolerance_sq, &mut affected_faces)?;
                }
            }
        }
        Some(new_faces)
    }

    fn create_triangle(&mut self, idx1: u32, idx2: u32, idx3: u32) -> usize {
        let face = self.faces.len();
        let first_edge = self.edges.len();
        for (i, start_idx) in [idx1, idx2, idx3].into_iter().enumerate() {
            let next = first_edge + (i + 1) % 3;
            self.edges.push(Edge { face, next, neighbour: NONE, start_idx });
        }
        let (normal, centroid) = normal_and_centroid([idx1, idx2, idx3].into_iter().map(|i| self.position(i)));
        self.faces.push(HullFace {
            normal,
            centroid,
            conflict_list: Vec::new(),
            first_edge,
            furthest_point_distance_sq: 0.0,
            removed: false,
            freed: false,
        });
        self.face_order.push(face);
        face
    }

    /// Links the edges of two faces.
    fn link_face(&mut self, edge1: usize, edge2: usize) {
        self.edges[edge1].neighbour = edge2;
        self.edges[edge2].neighbour = edge1;
    }

    /// Removes a face from its neighbours.
    fn unlink_face(&mut self, face: usize) -> Option<()> {
        let first_edge = self.faces[face].first_edge;
        let mut e = first_edge;
        loop {
            if self.edges[e].neighbour != NONE {
                let (neighbour, _) = self.neighbour(e)?;
                self.edges[neighbour].neighbour = NONE;
                self.edges[e].neighbour = NONE;
            }
            e = self.edges[e].next;
            if e == first_edge {
                return Some(());
            }
        }
    }

    /// Starts at a face that faces `vertex` and finds the edges of the faces that are not facing `vertex`.
    /// Removes the faces that do.
    fn find_edge(&mut self, facing_face: usize, vertex: Vec3) -> Option<Vec<FullEdge>> {
        let mut full_edges = Vec::new();
        self.faces[facing_face].removed = true;

        // Instead of recursing, we build our own stack with the first and the next edge of each face
        let first_edge = self.faces[facing_face].first_edge;
        let mut stack = vec![(first_edge, Some(first_edge))];
        while let Some((first_edge, next)) = stack.last_mut() {
            let Some(e) = *next else {
                // We've completed the face
                let face = self.edges[*first_edge].face;
                self.unlink_face(face)?;
                stack.pop();
                continue;
            };
            *next = Some(self.edges[e].next).filter(|&next| next != *first_edge);

            // Visit neighbour face
            if self.edges[e].neighbour == NONE {
                continue;
            }
            let (neighbour, n) = self.neighbour(e)?;
            if !self.faces[n].removed {
                // Check if vertex is on the front side of this face
                if self.is_facing(n, vertex) {
                    // Vertex on front, this face needs to be removed. We don't need to test the edge that we came from.
                    self.faces[n].removed = true;
                    stack.push((neighbour, Some(self.edges[neighbour].next)));
                } else {
                    // Vertex behind, keep edge
                    let (start_idx, end_idx) = (self.edges[e].start_idx, self.edges[neighbour].start_idx);
                    full_edges.push(FullEdge { neighbour, start_idx, end_idx });
                }
            }
        }
        Some(full_edges)
    }

    /// Merges the face on the other side of `edge` into the face of `edge`.
    fn merge_faces(&mut self, edge: usize) -> Option<()> {
        let face = self.edges[edge].face;

        // Find the previous and next edge
        let next_edge = self.edges[edge].next;
        let prev_edge = self.get_previous_edge(edge);

        // Get the other face
        let (other_edge, other_face) = self.neighbour(edge)?;

        // Merging a face with itself or with a face that has no other edges is not possible
        let mut e = self.edges[other_edge].next;
        if face == other_face || e == other_edge {
            return None;
        }

        // Loop over the edges of the other face and make them belong to face
        self.edges[prev_edge].next = e;
        loop {
            self.edges[e].face = face;
            if self.edges[e].next == other_edge {
                // Terminate when we are back at other_edge
                self.edges[e].next = next_edge;
                break;
            }
            e = self.edges[e].next;
        }

        // If the first edge happens to be edge we need to fix it because this edge is no longer part of the face.
        // Note that we replace it with the first edge of the merged face so that if this function is called from a loop
        // that loops around the face that it will still terminate after visiting all edges once.
        if self.faces[face].first_edge == edge {
            self.faces[face].first_edge = self.edges[prev_edge].next;
        }

        // Free the edges
        self.edges[edge].face = NONE;
        self.edges[other_edge].face = NONE;

        // Mark the other face as removed
        self.faces[other_face].removed = true;

        // Recalculate plane
        self.calculate_normal_and_centroid(face);

        // Merge conflict lists
        let other_list = take(&mut self.faces[other_face].conflict_list);
        let other_dist_sq = self.faces[other_face].furthest_point_distance_sq;
        let face = &mut self.faces[face];
        if face.furthest_point_distance_sq > other_dist_sq {
            // This face has a point that's further away, make sure it remains the last one as we add the other points to
            // this faces list
            let furthest = face.conflict_list.pop();
            face.conflict_list.extend(other_list);
            face.conflict_list.extend(furthest);
        } else {
            // The other face has a point that's furthest away, add that list at the end.
            face.conflict_list.extend(other_list);
            face.furthest_point_distance_sq = other_dist_sq;
        }
        Some(())
    }

    /// Merges a face with a neighbour if it is degenerate (a sliver).
    fn merge_degenerate_face(&mut self, face: usize, affected_faces: &mut Vec<usize>) -> Option<()> {
        // Check area of face
        if self.faces[face].normal.length_sq() < MIN_TRIANGLE_AREA_SQ {
            // Find longest edge, since this face is a sliver this should keep the face convex
            let mut max_length_sq = 0.0;
            let mut longest_edge = None;
            for e in self.ring(face) {
                let edge = &self.edges[e];
                let length_sq =
                    (self.position(self.edges[edge.next].start_idx) - self.position(edge.start_idx)).length_sq();
                if length_sq >= max_length_sq {
                    max_length_sq = length_sq;
                    longest_edge = Some(e);
                }
            }

            // Merge with face on longest edge
            self.merge_faces(longest_edge?)?;

            // Remove any invalid edges
            self.remove_invalid_edges(face, affected_faces)?;
        }
        Some(())
    }

    /// Merges any coplanar neighbours as well as neighbours that form a non-convex edge into `face`.
    fn merge_coplanar_or_concave_faces(
        &mut self,
        face: usize,
        coplanar_tolerance_sq: f32,
        affected_faces: &mut Vec<usize>,
    ) -> Option<()> {
        let mut merged = false;

        let mut edge = self.faces[face].first_edge;
        loop {
            // Store next edge since this edge can be removed
            let next_edge = self.edges[edge].next;

            // Test if centroid of one face is above plane of the other face by coplanar_tolerance_sq.
            // If so we need to merge other face into face.
            let this = &self.faces[face];
            let other = &self.faces[self.neighbour(edge)?.1];
            let delta_centroid = other.centroid - this.centroid;
            let dist_other_face_centroid = this.normal.dot(delta_centroid);
            let signed_dist_other_face_centroid_sq = dist_other_face_centroid.abs() * dist_other_face_centroid;
            let dist_face_centroid = -other.normal.dot(delta_centroid);
            let signed_dist_face_centroid_sq = dist_face_centroid.abs() * dist_face_centroid;
            let face_normal_len_sq = this.normal.length_sq();
            let other_face_normal_len_sq = other.normal.length_sq();
            if (signed_dist_other_face_centroid_sq > -coplanar_tolerance_sq * face_normal_len_sq
                || signed_dist_face_centroid_sq > -coplanar_tolerance_sq * other_face_normal_len_sq)
                && this.normal.dot(other.normal) > 0.0
            // Never merge faces that are back to back
            {
                self.merge_faces(edge)?;
                merged = true;
            }

            edge = next_edge;
            if edge == self.faces[face].first_edge {
                break;
            }
        }

        if merged { self.remove_invalid_edges(face, affected_faces) } else { Some(()) }
    }

    /// Removes all invalid edges:
    /// 1. Merges `face` with faces that share two edges with it since this means one of them cannot be convex or the edge
    ///    is colinear.
    /// 2. Removes edges that are interior to `face` (that have `face` on both sides).
    ///
    /// Adds the faces that need to be checked for validity to `affected_faces`.
    fn remove_invalid_edges(&mut self, face: usize, affected_faces: &mut Vec<usize>) -> Option<()> {
        // We delay the calculation of the plane until the end of the function since we don't use the plane and we want
        // to avoid calculating it multiple times
        let mut recalculate_plane = false;

        // We keep going through this loop until no more edges were removed. We only remove 1 edge at a time.
        loop {
            let mut invalid = None;
            for edge in self.ring(face) {
                let next_edge = self.edges[edge].next;
                let (neighbour_edge, neighbour_face) = self.neighbour(edge)?;
                let next_neighbour = self.neighbour(next_edge)?;
                // Either this edge leads back to the starting point or there are two edges that connect to the same face
                let is_invalid = if neighbour_face == face {
                    neighbour_edge == next_edge
                } else {
                    neighbour_face == next_neighbour.1
                };
                if is_invalid {
                    invalid = Some((edge, next_edge, next_neighbour));
                    break;
                }
            }
            let Some((edge, next_edge, (neighbour_edge, neighbour_face))) = invalid else { break };
            self.edges[next_edge].face = NONE;
            if self.edges[edge].neighbour == next_edge {
                // The edge is interior and needs to be removed
                let prev_edge = self.get_previous_edge(edge);
                debug_assert!(prev_edge != next_edge);
                self.edges[prev_edge].next = self.edges[next_edge].next;
                let first_edge = &mut self.faces[face].first_edge;
                if *first_edge == edge || *first_edge == next_edge {
                    *first_edge = prev_edge;
                }
                self.edges[edge].face = NONE;
            } else {
                // There are two edges that connect to the same face, we will remove the second one
                // First merge the neighbours edges
                let next_neighbour_edge = self.edges[neighbour_edge].next;
                if self.faces[neighbour_face].first_edge == next_neighbour_edge {
                    self.faces[neighbour_face].first_edge = neighbour_edge;
                }
                self.edges[neighbour_edge].next = self.edges[next_neighbour_edge].next;
                self.edges[next_neighbour_edge].face = NONE;

                // Then merge my own edges
                if self.faces[face].first_edge == next_edge {
                    self.faces[face].first_edge = edge;
                }
                self.edges[edge].next = self.edges[next_edge].next;
                self.link_face(edge, neighbour_edge);

                // Check if neighbour has only 2 edges left
                if !self.remove_two_edge_face(neighbour_face, affected_faces)? {
                    // No, we need to recalculate its plane
                    self.calculate_normal_and_centroid(neighbour_face);

                    // Mark neighbour face as affected
                    mark_affected(neighbour_face, affected_faces);
                }
            }

            // Check if face now has only 2 edges left
            if self.remove_two_edge_face(face, affected_faces)? {
                return Some(()); // Bail if face no longer exists
            }
            recalculate_plane = true;
        }

        // Recalculate plane?
        if recalculate_plane {
            self.calculate_normal_and_centroid(face);
        }
        Some(())
    }

    /// Removes `face` if it consists of only 2 edges and links its neighbouring faces together. Returns true if it did.
    /// Adds the faces that need to be checked for validity to `affected_faces`.
    fn remove_two_edge_face(&mut self, face: usize, affected_faces: &mut Vec<usize>) -> Option<bool> {
        // Check if this face contains only 2 edges
        let edge = self.faces[face].first_edge;
        let next_edge = self.edges[edge].next;
        if self.edges[next_edge].next != edge {
            return Some(false);
        }

        // Schedule both neighbours for re-checking
        let (neighbour_edge, neighbour_face) = self.neighbour(edge)?;
        let (next_neighbour_edge, next_neighbour_face) = self.neighbour(next_edge)?;
        mark_affected(neighbour_face, affected_faces);
        mark_affected(next_neighbour_face, affected_faces);

        // Link my neighbours to each other
        self.link_face(neighbour_edge, next_neighbour_edge);

        // Unlink my edges
        self.edges[edge].neighbour = NONE;
        self.edges[next_edge].neighbour = NONE;

        // Mark this face as removed
        self.faces[face].removed = true;
        Some(true)
    }
}

/// Marks a face as affected if it is not already in the list.
fn mark_affected(face: usize, affected_faces: &mut Vec<usize>) {
    if !affected_faces.contains(&face) {
        affected_faces.push(face);
    }
}
