// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_geometry::Plane;
use rustyjolt_math::*;

/// A vertex of the polyhedron. C++: `PolyhedronSubmergedVolumeCalculator::Point`.
#[derive(Clone, Copy, Debug, Default)]
pub struct PolyhedronSubmergedVolumeCalculatorPoint {
    /// The position in world space.
    pub position: Vec3,
    /// The signed distance to the surface, negative below it.
    pub distance_to_surface: f32,
    /// If the vertex is on or above the surface.
    pub above_surface: bool,
}

use PolyhedronSubmergedVolumeCalculatorPoint as Point;

/// Calculates the volume and the center of buoyancy of the part of a polyhedron that is below a fluid surface.
///
/// Create it, add all faces that do not use the reference point with [`Self::add_face`], then call
/// [`Self::get_result`].
#[derive(Debug)]
pub struct PolyhedronSubmergedVolumeCalculator<'a> {
    points: &'a [Point],
    all_below: bool,
    all_above: bool,
    reference_point_idx: usize,
    /// Times 6
    submerged_volume: f32,
    /// Times 4 and the volume above
    center_of_buoyancy: Vec3,
}

/// The volume * 6 and center of mass * 4 of a tetrahedron that is submerged.
#[inline]
fn tetrahedron_volume4(v1: Vec3, v2: Vec3, v3: Vec3, v4: Vec3) -> (f32, Vec3) {
    // See: https://en.wikipedia.org/wiki/Tetrahedron#Volume
    // All volumes should be positive because the reference point is on the surface of the hull
    (std_max((v1 - v4).dot((v2 - v4).cross(v3 - v4)), 0.0), v1 + v2 + v3 + v4)
}

/// Where the edge between two points on opposite sides of the surface cuts it.
#[inline]
fn get_plane_intersection(p1: &Point, p2: &Point) -> Vec3 {
    let (v1, d1) = (p1.position, p1.distance_to_surface);
    let (v2, d2) = (p2.position, p2.distance_to_surface);
    debug_assert!(sign(d1) != sign(d2), "Assuming both points are on opposite ends of the plane");
    let delta = d1 - d2;
    if delta.abs() < 1.0e-6 {
        v1 // Parallel to the surface, just pick a point
    } else {
        v1 + d1 * (v2 - v1) / delta
    }
}

/// As [`tetrahedron_volume4`], only `p1` is submerged.
#[inline]
fn tetrahedron_volume1(p1: &Point, p2: &Point, p3: &Point, p4: &Point) -> (f32, Vec3) {
    // The surface cuts 3 edges, which gives a new tetrahedron
    let v2 = get_plane_intersection(p1, p2);
    let v3 = get_plane_intersection(p1, p3);
    let v4 = get_plane_intersection(p1, p4);
    #[cfg(feature = "debug-renderer")]
    crate::draw::submerged_cut(&[[v4, v3, v2]]);
    tetrahedron_volume4(p1.position, v2, v3, v4)
}

/// As [`tetrahedron_volume4`], only `p1` and `p2` are submerged.
#[inline]
fn tetrahedron_volume2(p1: &Point, p2: &Point, p3: &Point, p4: &Point) -> (f32, Vec3) {
    // The surface cuts 4 edges, which gives a quad
    let c = get_plane_intersection(p1, p3);
    let d = get_plane_intersection(p1, p4);
    let e = get_plane_intersection(p2, p4);
    let f = get_plane_intersection(p2, p3);

    #[cfg(feature = "debug-renderer")]
    crate::draw::submerged_cut(&[[c, e, d], [c, f, e]]);
    // With c as reference 3 tetrahedrons are left, the faces in the same plane as c have no volume
    let (volume1, center1) = tetrahedron_volume4(e, f, p2.position, c);
    let (volume2, center2) = tetrahedron_volume4(e, p1.position, d, c);
    let (volume3, center3) = tetrahedron_volume4(e, p2.position, p1.position, c);

    let volume = volume1 + volume2 + volume3;
    let center =
        if volume > 0.0 { (volume1 * center1 + volume2 * center2 + volume3 * center3) / volume } else { Vec3::zero() };
    (volume, center)
}

/// As [`tetrahedron_volume4`], only `p4` is not submerged.
#[inline]
fn tetrahedron_volume3(p1: &Point, p2: &Point, p3: &Point, p4: &Point) -> (f32, Vec3) {
    // The surface cuts 3 edges, which gives a new tetrahedron above it
    let v1 = get_plane_intersection(p1, p4);
    let v2 = get_plane_intersection(p2, p4);
    let v3 = get_plane_intersection(p3, p4);

    #[cfg(feature = "debug-renderer")]
    crate::draw::submerged_cut(&[[v3, v2, v1]]);
    // The submerged part is the total without the dry part
    let (dry_volume, dry_center) = tetrahedron_volume4(v1, v2, v3, p4.position);
    let (total_volume, total_center) = tetrahedron_volume4(p1.position, p2.position, p3.position, p4.position);

    let volume = std_max(total_volume - dry_volume, 0.0);
    let center =
        if volume > 0.0 { (total_center * total_volume - dry_center * dry_volume) / volume } else { Vec3::zero() };
    (volume, center)
}

impl<'a> PolyhedronSubmergedVolumeCalculator<'a> {
    /// Transforms the points with `transform`. The normal of `surface` points up, out of the fluid. `buffer` needs a
    /// place for each point.
    pub fn new(
        transform: Mat44,
        points: impl IntoIterator<Item = Vec3>,
        surface: &Plane,
        buffer: &'a mut [Point],
    ) -> Self {
        let (mut all_below, mut all_above, mut reference_point_idx) = (true, true, 0);
        let mut reference_dist = f32::MAX;
        for (p, point) in points.into_iter().enumerate() {
            let position = transform * point;
            let dist = surface.signed_distance(position);
            let above = dist >= 0.0;

            all_above &= above;
            all_below &= !above;

            // The lowest point makes a tetrahedron of each face
            if reference_dist > dist {
                reference_point_idx = p;
                reference_dist = dist;
            }

            buffer[p] = Point { position, distance_to_surface: dist, above_surface: above };
        }
        Self {
            points: buffer,
            all_below,
            all_above,
            reference_point_idx,
            submerged_volume: 0.0,
            center_of_buoyancy: Vec3::zero(),
        }
    }

    /// If all points are above the surface. Then add no faces.
    #[inline]
    pub fn are_all_above(&self) -> bool {
        self.all_above
    }

    /// If all points are below the surface. Then no faces are needed.
    #[inline]
    pub fn are_all_below(&self) -> bool {
        self.all_below
    }

    /// The index of the lowest point.
    #[inline]
    pub fn get_reference_point_idx(&self) -> usize {
        self.reference_point_idx
    }

    /// Adds a face: the indices of its points in counterclockwise order.
    pub fn add_face(&mut self, idx1: usize, idx2: usize, idx3: usize) {
        debug_assert!(
            ![idx1, idx2, idx3].contains(&self.reference_point_idx),
            "A face using the reference point will not contribute to the volume"
        );

        let reference = &self.points[self.reference_point_idx];
        let [p1, p2, p3] = [idx1, idx2, idx3].map(|i| &self.points[i]);

        // The order of the points sets the rounding
        let (volume, center) = match (!p1.above_surface, !p2.above_surface, !p3.above_surface) {
            (false, false, false) => tetrahedron_volume1(reference, p3, p2, p1),
            (true, false, false) => tetrahedron_volume2(reference, p1, p3, p2),
            (false, true, false) => tetrahedron_volume2(reference, p2, p1, p3),
            (false, false, true) => tetrahedron_volume2(reference, p3, p2, p1),
            (true, true, false) => tetrahedron_volume3(reference, p2, p1, p3),
            (true, false, true) => tetrahedron_volume3(reference, p1, p3, p2),
            (false, true, true) => tetrahedron_volume3(reference, p3, p2, p1),
            (true, true, true) => tetrahedron_volume4(reference.position, p3.position, p2.position, p1.position),
        };

        self.submerged_volume += volume;
        self.center_of_buoyancy += volume * center;
    }

    /// The submerged volume and its center of buoyancy, after all faces were added.
    pub fn get_result(&self) -> (f32, Vec3) {
        let center_of_buoyancy = if self.submerged_volume > 0.0 {
            self.center_of_buoyancy / (4.0 * self.submerged_volume)
        } else {
            Vec3::zero()
        };
        (self.submerged_volume / 6.0, center_of_buoyancy)
    }
}
