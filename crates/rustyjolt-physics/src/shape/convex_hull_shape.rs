// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[cfg(feature = "debug-renderer")]
mod draw;

use super::base::invalid;
use super::convex_shape::furthest;
use super::get_triangles_context::{GetTrianglesContext, Triangles};
use crate::shape::scale_helpers::{is_inside_out, is_not_scaled, scale_convex_radius};
use crate::*;
use rustyjolt_geometry::closest_point::get_closest_point_on_line;
use rustyjolt_geometry::{AABox, ConvexHullBuilder, ConvexHullResult, Plane};
use rustyjolt_math::{Float3, Mat44, Quat, Vec3, Vec4, cos, degrees_to_radians, std_max, std_min};
use rustyjolt_stream::{BinaryState, StreamIn, binary_state, rtti};
use std::io::{Result, Write};
use std::iter::zip;

/// Creates the convex hull of points.
#[derive(Clone)]
pub struct ConvexHullShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// The points.
    pub points: Vec<Vec3>,
    /// The largest convex radius. The shape gets a smaller one if it is too small for it.
    pub max_convex_radius: f32,
    /// How far the corners can move when the hull shrinks by the convex radius and grows again.
    pub max_error_convex_radius: f32,
    /// Points that are less than this outside of the hull are left out.
    pub hull_tolerance: f32,
}

rtti!(ConvexHullShapeSettings, "ConvexHullShapeSettings": dyn ShapeSettings {
    ..base, "mPoints": points, "mMaxConvexRadius": max_convex_radius, "mMaxErrorConvexRadius": max_error_convex_radius, "mHullTolerance": hull_tolerance
});

impl Default for ConvexHullShapeSettings {
    fn default() -> Self {
        Self {
            base: ConvexShapeSettings::default(),
            points: Vec::new(),
            max_convex_radius: 0.0,
            max_error_convex_radius: 0.05,
            hull_tolerance: 1.0e-3,
        }
    }
}

impl ConvexHullShapeSettings {
    /// The settings with the default density. A constructor of C++ with points has [`DEFAULT_CONVEX_RADIUS`] by default,
    /// settings without points have 0.
    pub fn new(points: Vec<Vec3>, max_convex_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            points,
            max_convex_radius,
            ..Self::default()
        }
    }
}

impl ShapeSettings for ConvexHullShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| ConvexHullShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

/// A corner of a hull.
#[derive(Clone, Copy, Default)]
struct Point {
    position: Vec3,
    /// The first of its faces in `face_idx`.
    first_face: u32,
    /// How many of its faces, 1 to 3, set where the corner goes when the hull shrinks by the convex radius.
    num_faces_for_shrinking: u32,
    num_faces: u32,
    /// The fourth float of the position in the file. It has no meaning, but a restored hull saves the same bytes again.
    w: f32,
}

/// C++ saves the whole struct. For a new hull the fourth float of the position is what C++ has for points from
/// `Vec3(x, y, z)`: Z. Points that C++ calculated, for example with `Mat44 * Vec3`, can have another value there. The last
/// number is not used.
impl BinaryState for Point {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.position.save_binary_state(stream)?;
        self.w.save_binary_state(stream)?;
        [self.first_face, self.num_faces_for_shrinking, self.num_faces, 0].save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.position.restore_binary_state(stream)?;
        self.w.restore_binary_state(stream)?;
        let mut numbers = [0; 4];
        numbers.restore_binary_state(stream)?;
        [self.first_face, self.num_faces_for_shrinking, self.num_faces, _] = numbers;
        Ok(())
    }
}

/// A polygon of a hull.
#[derive(Clone, Copy, Default)]
struct HullFace {
    /// The first of its vertices in `vertex_idx`.
    first_vertex: u16,
    num_vertices: u16,
}

binary_state!(HullFace { first_vertex, num_vertices });

/// The convex hull of points.
pub struct ConvexHullShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    center_of_mass: Vec3,
    /// For density 1. The last element has no meaning.
    inertia: Mat44,
    local_bounds: AABox,
    points: Vec<Point>,
    /// The points without the convex radius for scale 1, empty if the radius is 0. C++ calculates them for each query.
    /// They are not saved.
    shrunk_points: Vec<Vec3>,
    faces: Vec<HullFace>,
    /// The plane of each face.
    planes: Vec<Plane>,
    /// The points of each face, one face after the other.
    vertex_idx: Vec<u8>,
    /// The faces of each point, one point after the other.
    face_idx: Vec<u16>,
    convex_radius: f32,
    volume: f32,
    inner_radius: f32,
    /// What was drawn: not part of a clone or of the saved data.
    #[cfg(feature = "debug-renderer")]
    draw_cache: super::draw::DrawCache<(), rustyjolt_debug::GeometryRef>,
}

/// The support function of a hull with its full size.
#[derive(Clone, Copy)]
pub struct HullWithConvex<'a>(&'a [Point]);

/// The same with a scale.
#[derive(Clone, Copy)]
pub struct HullWithConvexScaled<'a>(&'a [Point], Vec3);

/// The point that is furthest in `direction`, zero if none is further than `-f32::MAX`.
#[inline(always)]
fn get_support(points: &[Point], direction: Vec3, scaled: impl Fn(Vec3) -> Vec3) -> Vec3 {
    furthest(points, |point| scaled(point.position).dot(direction)).map_or(Vec3::zero(), |point| scaled(point.position))
}

impl HullWithConvex<'_> {
    pub(super) fn get_convex_radius(&self) -> f32 {
        0.0
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        get_support(self.0, direction, |position| position)
    }
}

impl HullWithConvexScaled<'_> {
    pub(super) fn get_convex_radius(&self) -> f32 {
        0.0
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        get_support(self.0, direction, |position| self.1 * position)
    }
}

/// Where a corner goes when the hull shrinks by the convex radius. `plane` gives the planes of the faces for shrinking.
#[inline(always)]
fn shrink(position: Vec3, convex_radius: f32, num_faces: u32, plane: impl Fn(usize) -> Plane) -> Vec3 {
    let p1 = plane(0);
    let normal1 = p1.get_normal();
    let moved_back = || position - normal1 * convex_radius;
    if num_faces == 1 {
        return moved_back();
    }
    let p2 = plane(1);
    let p3 = if num_faces == 3 {
        plane(2).offset(-convex_radius)
    } else {
        // Perpendicular to the other two planes and through the corner
        debug_assert!(num_faces == 2);
        Plane::from_point_and_normal(position, normal1.cross(p2.get_normal()))
    };
    Plane::intersect_planes(&p1.offset(-convex_radius), &p2.offset(-convex_radius), &p3).unwrap_or_else(moved_back)
}

/// A number as `%g` of `printf` writes it.
fn format_g(v: f32) -> String {
    let text = format!("{v:.5e}");
    let Some((mantissa, exponent)) = text.split_once('e') else { return text.to_lowercase() };
    let exponent: i32 = exponent.parse().expect("a number");
    let without_zeros = |text: &str| match text.contains('.') {
        true => text.trim_end_matches('0').trim_end_matches('.').to_string(),
        false => text.to_string(),
    };
    if (-4..6).contains(&exponent) {
        without_zeros(&format!("{v:.*}", (5 - exponent) as usize))
    } else {
        let sign = if exponent < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", without_zeros(mantissa), exponent.abs())
    }
}

fn error<T>(text: impl Into<std::borrow::Cow<'static, str>>) -> std::result::Result<T, ShapeError> {
    Err(ShapeError(text.into()))
}

impl ConvexHullShape {
    /// The largest number of corners of a hull. The settings can have more points: those inside of the hull do not count.
    /// C++ calls it `cMaxPointsInHull`.
    pub const MAX_POINTS_IN_HULL: usize = SupportBuffer::MAX_POINTS;

    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self {
            base: ConvexShape::default(),
            center_of_mass: Vec3::zero(),
            inertia: Mat44::zero(),
            local_bounds: AABox::default(),
            points: Vec::new(),
            shrunk_points: Vec::new(),
            faces: Vec::new(),
            planes: Vec::new(),
            vertex_idx: Vec::new(),
            face_idx: Vec::new(),
            convex_radius: 0.0,
            volume: 0.0,
            inner_radius: f32::MAX,
            #[cfg(feature = "debug-renderer")]
            draw_cache: Default::default(),
        }
    }

    /// A hull with the user data, material and density of the settings.
    pub fn from_settings(settings: &ConvexHullShapeSettings) -> std::result::Result<Self, ShapeError> {
        // Also an error for NaN, unlike C++
        if settings.max_convex_radius < 0.0 || settings.max_convex_radius.is_nan() {
            return error("Invalid convex radius");
        }

        // Build convex hull
        let mut builder = ConvexHullBuilder::new(&settings.points);
        let result = builder
            .initialize(Self::MAX_POINTS_IN_HULL, settings.hull_tolerance)
            .map_err(|e| ShapeError(e.to_string().into()))?;

        // Check the consistency of the resulting hull if we fully built it
        if result == ConvexHullResult::Success {
            let max = builder.determine_max_error();
            // Coplanar distance could be bigger than the allowed tolerance if the points are far apart
            if max.error > 4.0 * std_max(max.coplanar_distance, settings.hull_tolerance) {
                return error(format!(
                    "Hull building failed, point {} had an error of {} (relative to tolerance: {})",
                    max.position_idx.map_or(-1, |i| i as i32),
                    format_g(max.error),
                    format_g(max.error / settings.hull_tolerance)
                ));
            }
        }

        let (center_of_mass, volume) = builder.get_center_of_mass_and_volume();
        let mut shape = Self { base: (&settings.base).into(), center_of_mass, volume, ..Self::empty() };

        // Calculate covariance matrix
        // See:
        // - Why the inertia tensor is the inertia tensor - Jonathan Blow
        //   (http://number-none.com/blow/inertia/deriving_i.html)
        // - How to find the inertia tensor (or other mass properties) of a 3D solid body represented by a triangle mesh
        //   (Draft) - Jonathan Blow, Atman J Binstock (http://number-none.com/blow/inertia/bb_inertia.doc)
        let (diagonal, other) = (1.0 / 60.0, 1.0 / 120.0);
        let covariance_canonical = Mat44::new(
            Vec4::new(diagonal, other, other, 0.0),
            Vec4::new(other, diagonal, other, 0.0),
            Vec4::new(other, other, diagonal, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0),
        );
        let mut covariance_matrix = Mat44::zero();
        for face in builder.get_faces() {
            // The fourth point of each tetrahedron is the center of mass, so that this vertex is at zero. The first point
            // of the face forms a triangle fan.
            let mut vertices = face.indices.iter().map(|&i| settings.points[i as usize] - center_of_mass);
            let (Some(v1), Some(mut v2)) = (vertices.next(), vertices.next()) else { continue };
            for v3 in vertices {
                // Affine transform that transforms a unit tetrahedron (with vertices (0, 0, 0), (1, 0, 0), (0, 1, 0) and
                // (0, 0, 1)) to this tetrahedron
                let a = Mat44::with_translation(
                    Vec4::from_vec3(v1, 0.0),
                    Vec4::from_vec3(v2, 0.0),
                    Vec4::from_vec3(v3, 0.0),
                    Vec3::zero(),
                );

                // Add the covariance matrix of this tetrahedron
                covariance_matrix += a.get_determinant_3x3() * (a * covariance_canonical * a.transposed());

                v2 = v3;
            }
        }
        let trace = covariance_matrix[(0, 0)] + covariance_matrix[(1, 1)] + covariance_matrix[(2, 2)];
        shape.inertia = Mat44::identity() * trace - covariance_matrix;

        // Convert the faces. Not all points of the settings are corners of the hull.
        let mut new_indices = vec![None; settings.points.len()];
        for face in builder.get_faces() {
            let first_vertex = shape.vertex_idx.len() as u16;
            for &i in &face.indices {
                let i = i as usize;
                let new_index = *new_indices[i].get_or_insert_with(|| {
                    let position = settings.points[i] - center_of_mass;
                    shape.local_bounds.encapsulate(position);
                    shape.points.push(Point { position, w: position.get_z(), ..Default::default() });
                    shape.points.len() - 1
                });
                shape.vertex_idx.push(new_index as u8);
            }
            shape.faces.push(HullFace { first_vertex, num_vertices: face.indices.len() as u16 });
            let point = face.centroid - center_of_mass;
            shape.planes.push(Plane::from_point_and_normal(point, face.normal.normalized()));
        }

        // Test if get_support_function can support this many points
        let num_points = shape.points.len();
        if num_points > Self::MAX_POINTS_IN_HULL {
            let max = Self::MAX_POINTS_IN_HULL;
            return error(format!("Internal error: Too many points in hull ({num_points}), max allowed {max}"));
        }
        for p in 0..num_points {
            shape.add_faces_of_point(p)?;
        }
        shape.validate()?;

        shape.convex_radius = settings.max_convex_radius;
        shape.reduce_convex_radius(settings.max_error_convex_radius);
        if shape.convex_radius < 0.0 {
            return error("Invalid convex radius"); // The largest error is negative, C++ makes a hull that grows
        }

        // The inner radius is the minimum distance from the origin to the planes of the hull. It is negative only by round
        // off, for flat hulls.
        let inner_radius = shape.planes.iter().fold(f32::MAX, |radius, p| std_min(radius, -p.get_constant()));
        shape.inner_radius = std_max(0.0, inner_radius);
        shape.shrink_points();
        Ok(shape)
    }

    /// Finds the faces that use a point, first those for shrinking the hull.
    fn add_faces_of_point(&mut self, p: usize) -> std::result::Result<(), ShapeError> {
        let uses_point = |f: &u16| self.vertices(self.faces[usize::from(*f)]).iter().any(|&v| usize::from(v) == p);
        let faces: Vec<u16> = (0..self.faces.len() as u16).filter(uses_point).collect();
        if faces.len() < 2 {
            return error("A point must be connected to 2 or more faces!");
        }
        let normals: Vec<_> = faces.iter().map(|&f| self.planes[usize::from(f)].get_normal()).collect();

        // Find the 3 normals that form the largest tetrahedron
        // The largest tetrahedron we can get is ((1, 0, 0) x (0, 1, 0)) . (0, 0, 1) = 1, if the volume is only 5% of that,
        // the three vectors are too coplanar and we fall back to using only 2 plane normals
        let (mut best3, mut biggest_volume) = (None, 0.05);

        // When using 2 normals, we get the two with the biggest angle between them with a minimal difference of 1 degree
        // otherwise we fall back to just using 1 plane normal
        let (mut best2, mut smallest_dot) = (None, cos(degrees_to_radians(1.0)));

        for (face1, &normal1) in normals.iter().enumerate() {
            for (face2, &normal2) in normals.iter().enumerate().skip(face1 + 1) {
                let cross = normal1.cross(normal2);

                // Determine the 2 face normals that are most apart
                let dot = normal1.dot(normal2);
                if dot < smallest_dot {
                    smallest_dot = dot;
                    best2 = Some([faces[face1], faces[face2]]);
                }

                // Determine the 3 face normals that form the largest tetrahedron
                for (face3, &normal3) in normals.iter().enumerate().skip(face2 + 1) {
                    let volume = cross.dot(normal3).abs();
                    if volume > biggest_volume {
                        biggest_volume = volume;
                        best3 = Some([faces[face1], faces[face2], faces[face3]]);
                    }
                }
            }
        }

        // If we didn't find 3 planes, use 2, if we didn't find 2 use 1
        let best = match (&best3, &best2) {
            (Some(best), _) => &best[..],
            (_, Some(best)) => &best[..],
            _ => &faces[..1],
        };
        self.points[p].first_face = self.face_idx.len() as u32;
        self.points[p].num_faces_for_shrinking = best.len() as u32;
        self.points[p].num_faces = faces.len() as u32;
        self.face_idx.extend_from_slice(best);
        self.face_idx.extend(faces.iter().filter(|f| !best.contains(f)));
        Ok(())
    }

    /// Limits the convex radius to what fits in the hull and gives no larger error than `max_error` at a corner.
    fn reduce_convex_radius(&mut self, max_error: f32) {
        // If the convex radius is already zero, there's no point in further reducing it
        if self.convex_radius > 0.0 {
            // Find out how thin the hull is: the distance of each plane to the point that is furthest away from it
            let mut min_size = f32::MAX;
            for plane in &self.planes {
                let mut max_dist = 0.0;
                for point in &self.points {
                    let dist = -plane.signed_distance(point.position); // Points are always behind the plane
                    if dist > max_dist {
                        max_dist = dist;
                    }
                }
                min_size = std_min(min_size, max_dist);
            }

            // The convex radius must fit 2 times
            self.convex_radius = std_min(self.convex_radius, 0.5 * min_size);
        }

        // Now walk over all points and see if we have to further reduce the convex radius because of sharp edges
        if self.convex_radius > 0.0 {
            for point in &self.points {
                if point.num_faces_for_shrinking == 1 {
                    continue; // Shifting back is easy, no need to reduce the convex radius
                }
                let normal = |i| self.planes[usize::from(self.faces_of(point)[i])].get_normal();
                let (n1, n2) = (normal(0), normal(1));
                let (n3, offset_mask) = if point.num_faces_for_shrinking == 3 {
                    // All 3 planes will be offset by the convex radius
                    (normal(2), Vec3::one())
                } else {
                    // The third plane is perpendicular to the others and only guides the intersection point
                    (n1.cross(n2), Vec3::new(1.0, 1.0, 0.0))
                };

                // Plane equation: point . normal + constant = 0
                // Offsetting the plane backwards with convex radius r: point . normal + constant + r = 0
                // To find the intersection 'point' of 3 planes we solve:
                // |n1x n1y n1z| |x|     | r + c1 |
                // |n2x n2y n2z| |y| = - | r + c2 | <=> n point = -r (1, 1, 1) - (c1, c2, c3)
                // |n3x n3y n3z| |z|     | r + c3 |
                // Where point = (x, y, z), n1x is the x component of the first plane, c1 = plane constant of plane 1, etc.
                // The relation between how much the intersection point shifts as a function of r is:
                // -r * n^-1 (1, 1, 1) = r * offset
                // Where offset = -n^-1 (1, 1, 1) or -n^-1 (1, 1, 0) in case only the first 2 planes are offset
                // The error that is introduced by a convex radius r is: error = r * |offset| - r
                // So the max convex radius given error is: r = error / (|offset| - 1)
                let [n1, n2, n3] = [n1, n2, n3].map(|n| Vec4::from_vec3(n, 0.0));
                let n = Mat44::with_translation(n1, n2, n3, Vec3::zero()).transposed();
                let det_n = n.get_determinant_3x3();
                if det_n == 0.0 {
                    // No solution exists to move the point backwards
                    self.convex_radius = 0.0;
                    break;
                }
                let offset = ((n.adjointed_3x3() * offset_mask) / det_n).length();
                debug_assert!(offset > 1.0);
                self.convex_radius = std_min(self.convex_radius, max_error / (offset - 1.0));
            }
        }
    }

    /// Tests everything that the functions of a hull rely on. In C++ there is no such test.
    fn validate(&self) -> std::result::Result<(), ShapeError> {
        /// Tests that each range starts where the one before ends, and that they fill the list.
        fn fills(mut ranges: impl Iterator<Item = (usize, usize)>, length: usize) -> bool {
            ranges.try_fold(0, |end, (first, count)| if first == end { end.checked_add(count) } else { None })
                == Some(length)
        }

        let valid = !self.faces.is_empty()
            && self.points.len() <= Self::MAX_POINTS_IN_HULL
            && self.planes.len() == self.faces.len()
            && fills(self.faces.iter().map(|f| (f.first_vertex.into(), f.num_vertices.into())), self.vertex_idx.len())
            && fills(self.points.iter().map(|p| (p.first_face as usize, p.num_faces as usize)), self.face_idx.len())
            && self.faces.iter().all(|f| f.num_vertices >= 3)
            && self.points.iter().all(|p| p.num_faces >= 2 && (1..=3).contains(&p.num_faces_for_shrinking))
            && self.points.iter().all(|p| p.num_faces_for_shrinking <= p.num_faces)
            && self.vertex_idx.iter().all(|&v| usize::from(v) < self.points.len())
            && self.face_idx.iter().all(|&f| usize::from(f) < self.faces.len());
        if !valid {
            return error("Invalid convex hull");
        }
        // The squares of the points too, because the queries calculate with them
        let vectors = [self.center_of_mass, self.local_bounds.min, self.local_bounds.max];
        let mut numbers = (vectors.into_iter().flat_map(|v| [v.get_x(), v.get_y(), v.get_z()]))
            .chain(self.points.iter().map(|p| p.position.length_sq()))
            .chain(self.planes.iter().map(Plane::get_constant))
            .chain([self.volume, self.convex_radius, self.inner_radius]);
        if !numbers.all(f32::is_finite) {
            // Also for a new hull that is so thin or large that a face has no normal and its plane is NaN. C++ accepts it.
            return error("The convex hull is not finite");
        }
        if !self.planes.iter().all(|p| p.get_normal().is_normalized(1.0e-3)) {
            return error("The convex hull has an invalid plane");
        }
        if self.convex_radius < 0.0 {
            return error("Invalid convex radius");
        }
        Ok(())
    }

    /// The points of a face, counterclockwise.
    #[inline]
    fn vertices(&self, face: HullFace) -> &[u8] {
        &self.vertex_idx[usize::from(face.first_vertex)..][..usize::from(face.num_vertices)]
    }

    /// A plane for shrinking the hull at a point.
    #[inline]
    fn plane_for_shrinking(&self, point: &Point, i: usize) -> Plane {
        self.planes[usize::from(self.face_idx[point.first_face as usize + i])]
    }

    fn shrink_points(&mut self) {
        if self.convex_radius > 0.0 {
            let shrink = |p: &Point| {
                shrink(p.position, self.convex_radius, p.num_faces_for_shrinking, |i| self.plane_for_shrinking(p, i))
            };
            self.shrunk_points = self.points.iter().map(shrink).collect();
        }
    }

    /// The faces of a point.
    #[inline]
    fn faces_of(&self, point: &Point) -> &[u16] {
        &self.face_idx[point.first_face as usize..][..point.num_faces as usize]
    }

    #[inline]
    fn position(&self, vertex: u8) -> Vec3 {
        self.points[usize::from(vertex)].position
    }

    /// The convex radius.
    pub fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    /// The plane of each face, relative to the center of mass.
    pub fn get_planes(&self) -> &[Plane] {
        &self.planes
    }

    /// The number of corners.
    pub fn get_num_points(&self) -> usize {
        self.points.len()
    }

    /// A corner, relative to the center of mass.
    pub fn get_point(&self, index: usize) -> Vec3 {
        self.points[index].position
    }

    /// The number of faces.
    pub fn get_num_faces(&self) -> usize {
        self.faces.len()
    }

    /// The number of corners of a face.
    pub fn get_num_vertices_in_face(&self, face_index: usize) -> usize {
        self.faces[face_index].num_vertices.into()
    }

    /// The corners of a face for [`Self::get_point`], counterclockwise.
    pub fn get_face_vertices(&self, face_index: usize) -> &[u8] {
        self.vertices(self.faces[face_index])
    }

    /// The fractions where the infinite ray enters and leaves the hull. `None` when there is no hit.
    fn cast_ray_helper(&self, ray: &RayCast) -> Option<(f32, f32)> {
        if let ([face, _], [plane, _]) = (&self.faces[..], &self.planes[..]) {
            // A flat hull: test edges instead of planes

            // Calculate intersection point, there is none if the plane is parallel to the ray
            let plane_normal = plane.get_normal();
            let direction_projection = ray.direction.dot(plane_normal);
            let distance_to_plane = ray.origin.dot(plane_normal) + plane.get_constant();
            let fraction = (direction_projection.abs() >= 1.0e-12)
                .then(|| -distance_to_plane / direction_projection)
                .filter(|fraction| (0.0..=1.0).contains(fraction))?;
            let intersection_point = ray.origin + fraction * ray.direction;

            // Test all edges to see if point is inside polygon.
            // As C++, this starts at the vertex after those of the face, which is the first one of the other face and not
            // the last one of this face. Both are the same when the faces are each other's reverse. The two faces of a hull
            // of 3 points both start at the first point, so there is no test of the edge from the last to the first point.
            let mut p1 = self.position(self.vertex_idx[usize::from(face.first_vertex + face.num_vertices)]);
            for &v in self.vertices(*face) {
                let p2 = self.position(v);
                if (p2 - p1).cross(intersection_point - p1).dot(plane_normal) < 0.0 {
                    return None;
                }
                p1 = p2;
            }
            return Some((fraction, fraction));
        }

        // Clip ray against all planes
        let (mut enters, mut leaves, mut all_inside) = (false, false, true);
        let (mut min_fraction, mut max_fraction) = (0.0, 1.0 + f32::EPSILON);
        for plane in &self.planes {
            // Check if the ray origin is behind this plane
            let plane_normal = plane.get_normal();
            let distance_to_plane = ray.origin.dot(plane_normal) + plane.get_constant();
            let is_outside = distance_to_plane > 0.0;
            all_inside &= !is_outside;

            // Check if plane is parallel to ray
            let direction_projection = ray.direction.dot(plane_normal);
            if direction_projection.abs() >= 1.0e-12 {
                // Update interval of ray that is inside the hull
                let fraction = -distance_to_plane / direction_projection;
                if direction_projection < 0.0 {
                    min_fraction = std_max(fraction, min_fraction);
                    enters = true;
                } else {
                    max_fraction = std_min(fraction, max_fraction);
                    leaves = true;
                }
            } else if is_outside {
                return None; // Outside the plane and parallel, no hit!
            }
        }

        if enters && leaves {
            // Test if the infinite ray intersects with the hull (the length will be checked later)
            (min_fraction <= max_fraction && max_fraction >= 0.0).then_some((min_fraction, max_fraction))
        } else {
            // Degenerate case, either the ray is parallel to all planes or the ray has zero length
            all_inside.then_some((0.0, 1.0 + f32::EPSILON))
        }
    }
}

impl CustomShape for ConvexHullShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::ConvexHull
    }

    fn base(&self) -> &ShapeBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base.base
    }

    fn get_center_of_mass(&self) -> Vec3 {
        self.center_of_mass
    }

    fn get_local_bounds(&self) -> AABox {
        self.local_bounds
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        self.inner_radius
    }

    fn get_volume(&self) -> f32 {
        self.volume
    }

    fn get_mass_properties(&self) -> MassProperties {
        let density = self.base.density;
        let mut inertia = density * self.inertia;
        inertia[(3, 3)] = 1.0;
        MassProperties { mass: density * self.volume, inertia }
    }

    fn get_stats(&self) -> Stats {
        Stats {
            size_bytes: size_of::<Self>()
                + size_of_val(&self.points[..])
                + size_of_val(&self.shrunk_points[..])
                + size_of_val(&self.faces[..])
                + size_of_val(&self.planes[..])
                + size_of_val(&self.vertex_idx[..])
                + size_of_val(&self.face_idx[..]),
            num_triangles: self.faces.iter().map(|f| u32::from(f.num_vertices) - 2).sum(),
        }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.base.get_material().clone()
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");

        // Find the face that has the shortest distance to the surface point
        let distance = |plane: &Plane| plane.signed_distance(local_surface_position).abs();
        let mut best = &self.planes[0];
        let mut best_dist = distance(best);
        for plane in &self.planes[1..] {
            let dist = distance(plane);
            if dist < best_dist {
                (best, best_dist) = (plane, dist);
            }
        }
        best.get_normal()
    }

    fn get_supporting_face(
        &self,
        id: SubShapeID,
        direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        debug_assert!(id.is_empty(), "Invalid subshape ID");

        // Find the vertex that is closest, the face must contain that vertex
        let neg_support_direction = scale * direction;
        let mut support_point = &self.points[0];
        let mut support_dist = support_point.position.dot(neg_support_direction);
        for p in &self.points[1..] {
            let dist = p.position.dot(neg_support_direction);
            if dist < support_dist {
                (support_point, support_dist) = (p, dist);
            }
        }

        // Select the most aligned face that contains the deepest vertex
        let inv_scale = scale.reciprocal();
        let (mut best_face, mut best_dot) = (0, f32::MAX);
        for &f in self.faces_of(support_point) {
            let plane_normal = inv_scale * self.planes[usize::from(f)].get_normal();
            let dot = plane_normal.dot(direction) / plane_normal.length();
            if dot < best_dot {
                (best_face, best_dot) = (usize::from(f), dot);
            }
        }
        let face = self.vertices(self.faces[best_face]);

        // With more vertices than half of what fits, skip some. The other half is for the edges that clipping adds.
        const MAX_VERTICES_TO_RETURN: usize = 32 / 2;
        let delta_vtx = (face.len() + MAX_VERTICES_TO_RETURN) / MAX_VERTICES_TO_RETURN;

        let transform = center_of_mass_transform.pre_scaled(scale);
        let mut add = |&v: &u8| vertices.push(transform * self.position(v));
        if is_inside_out(scale) {
            // Flip winding of supporting face
            face.iter().rev().step_by(delta_vtx).for_each(&mut add);
        } else {
            face.iter().step_by(delta_vtx).for_each(&mut add);
        }
    }

    fn get_submerged_volume(&self, center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume {
        let abs_scale = scale.abs();
        let total_volume = self.volume * abs_scale.get_x() * abs_scale.get_y() * abs_scale.get_z();
        let is_inside_out = is_inside_out(scale);

        let mut buffer = vec![PolyhedronSubmergedVolumeCalculatorPoint::default(); self.points.len()];
        let mut calculator = PolyhedronSubmergedVolumeCalculator::new(
            center_of_mass_transform * Mat44::scale(scale),
            self.points.iter().map(|p| p.position),
            surface,
            &mut buffer,
        );
        let (submerged_volume, center_of_buoyancy) = if calculator.are_all_above() {
            (0.0, Vec3::zero())
        } else if calculator.are_all_below() {
            (total_volume, center_of_mass_transform.get_translation())
        } else {
            // A face with the reference point has no volume
            let reference = calculator.get_reference_point_idx();
            for face in self.faces.iter().map(|&f| self.vertices(f)) {
                if face.iter().any(|&v| usize::from(v) == reference) {
                    continue;
                }
                for v in face[1..].windows(2) {
                    let [i1, i2, i3] = [face[0], v[0], v[1]].map(usize::from);
                    if is_inside_out {
                        calculator.add_face(i1, i3, i2);
                    } else {
                        calculator.add_face(i1, i2, i3);
                    }
                }
            }
            calculator.get_result()
        };
        #[cfg(feature = "debug-renderer")]
        crate::draw::submerged_center(center_of_buoyancy);
        SubmergedVolume { total_volume, submerged_volume, center_of_buoyancy }
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        let is_not_scaled = is_not_scaled(scale);

        // If there's no convex radius, we don't need to shrink the hull
        if self.convex_radius == 0.0 || mode != ESupportMode::ExcludeConvexRadius {
            return Some(if is_not_scaled {
                ConvexSupport::HullWithConvex(HullWithConvex(&self.points))
            } else {
                ConvexSupport::HullWithConvexScaled(HullWithConvexScaled(&self.points, scale))
            });
        }

        Some(if is_not_scaled {
            ConvexSupport::Points { points: &self.shrunk_points, convex_radius: self.convex_radius }
        } else {
            let convex_radius = scale_convex_radius(self.convex_radius, scale);
            let inv_scale = scale.reciprocal();
            let points = self.points.iter().map(|p| {
                // Transform the position and the planes with the scale
                let position = scale * p.position;
                shrink(position, convex_radius, p.num_faces_for_shrinking, |i| {
                    Plane::from_point_and_normal(
                        position,
                        (inv_scale * self.plane_for_shrinking(p, i).get_normal()).normalized(),
                    )
                })
            });
            ConvexSupport::Points { points: buffer.fill(points), convex_radius }
        })
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let Some((min_fraction, _)) = self.cast_ray_helper(ray) else { return false };
        if min_fraction < hit.fraction {
            hit.fraction = min_fraction;
            hit.sub_shape_id2 = id.get_id();
            return true;
        }
        false
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        if !filter.should_collide(this, id.get_id()) {
            return;
        }

        let Some((min_fraction, max_fraction)) = self.cast_ray_helper(ray) else { return };
        if min_fraction < collector.get_early_out_fraction() {
            // Better hit than the current hit
            let body_id = TransformedShape::get_body_id(collector.get_context());
            let mut hit = RayCastResult { body_id, sub_shape_id2: id.get_id(), ..Default::default() };

            // Check front side hit
            if settings.treat_convex_as_solid || min_fraction > 0.0 {
                hit.fraction = min_fraction;
                collector.add_hit(&hit);
            }

            // Check back side hit
            if settings.back_face_mode_convex == EBackFaceMode::CollideWithBackFaces
                && max_fraction < collector.get_early_out_fraction()
            {
                hit.fraction = max_fraction;
                collector.add_hit(&hit);
            }
        }
    }

    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        // Check if point is behind all planes
        if filter.should_collide(this, id.get_id()) && !self.planes.iter().any(|p| p.signed_distance(point) > 0.0) {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            collector.add_hit(&CollidePointResult { body_id, sub_shape_id2: id.get_id() });
        }
    }

    fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
        let inverse_transform = center_of_mass_transform.inversed_rotation_translation();
        let inv_scale = scale.reciprocal();
        let is_not_scaled = is_not_scaled(scale);
        let scale_flip = if is_inside_out(scale) { -1.0 } else { 1.0 };

        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            let local_pos = inverse_transform * v.position;

            // Find most facing plane
            let (mut max_face, mut max_distance, mut max_plane_normal) = (self.faces[0], -f32::MAX, Vec3::zero());
            for (&face, plane) in zip(&self.faces, &self.planes) {
                let (normal, distance) = if is_not_scaled {
                    (plane.get_normal(), plane.signed_distance(local_pos))
                } else {
                    // Calculate plane normal and point by scaling the original plane
                    let plane_normal = (inv_scale * plane.get_normal()).normalized();
                    let plane_point = scale * self.position(self.vertices(face)[0]);
                    (plane_normal, plane_normal.dot(local_pos - plane_point))
                };
                if distance > max_distance {
                    (max_face, max_distance, max_plane_normal) = (face, distance, normal);
                }
            }

            // Project point onto that plane, in local space to the vertex
            let mut closest_point = -max_distance * max_plane_normal;

            // Check edges if we're outside the hull (when inside we know the closest face is also the closest point to the
            // surface)
            let is_outside = max_distance > 0.0;
            if is_outside {
                let mut closest_point_dist_sq = f32::MAX;
                let face = self.vertices(max_face);
                for (&v1, &v2) in zip(face, face.iter().cycle().skip(1)) {
                    let p1 = scale * self.position(v1);
                    let p2 = scale * self.position(v2);

                    // Check if the position is outside the edge (if not, the face will be closer)
                    let edge_normal = (p2 - p1).cross(max_plane_normal);
                    if scale_flip * edge_normal.dot(local_pos - p1) > 0.0 {
                        let (closest, _) = get_closest_point_on_line(p1 - local_pos, p2 - local_pos);
                        let distance_sq = closest.length_sq();
                        if distance_sq < closest_point_dist_sq {
                            (closest_point, closest_point_dist_sq) = (closest, distance_sq);
                        }
                    }
                }
            }

            // Check if this is the largest penetration
            let normal = -closest_point;
            let normal_length = normal.length();
            // `-normal` is not `closest_point`: there is no -0 in it
            let (normal, penetration) = if is_outside { (normal, -normal_length) } else { (-normal, normal_length) };
            if v.update_penetration(penetration) {
                let normal = if normal_length > 1.0e-12 { normal / normal_length } else { max_plane_normal };
                let plane = Plane::from_point_and_normal(local_pos + closest_point, normal);
                v.set_collision(plane.get_transformed(center_of_mass_transform), colliding_shape_index);
            }
        }
    }

    fn get_triangles_start<'a>(
        &'a self,
        _bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        GetTrianglesContext(Triangles::Hull(HullTriangles {
            shape: self,
            local_to_world: Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale),
            is_inside_out: is_inside_out(scale),
            current_face: 0,
            current_triangle: 0,
        }))
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::ConvexHull, stream)?;
        self.center_of_mass.save_binary_state(stream)?;
        self.inertia.save_binary_state(stream)?;
        self.local_bounds.min.save_binary_state(stream)?;
        self.local_bounds.max.save_binary_state(stream)?;
        self.points.save_binary_state(stream)?;
        self.faces.save_binary_state(stream)?;
        self.planes.iter().map(Plane::store_float4).collect::<Vec<_>>().save_binary_state(stream)?;
        self.vertex_idx.save_binary_state(stream)?;
        self.face_idx.save_binary_state(stream)?;
        [self.convex_radius, self.volume, self.inner_radius].save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.center_of_mass.restore_binary_state(stream)?;
        self.inertia.restore_binary_state(stream)?;
        self.local_bounds.min.restore_binary_state(stream)?;
        self.local_bounds.max.restore_binary_state(stream)?;
        self.points.restore_binary_state(stream)?;
        self.faces.restore_binary_state(stream)?;
        let mut planes = Vec::<Vec4>::new();
        planes.restore_binary_state(stream)?;
        self.planes = planes.into_iter().map(Plane::from).collect();
        self.vertex_idx.restore_binary_state(stream)?;
        self.face_idx.restore_binary_state(stream)?;
        let mut numbers = [0.0; 3];
        numbers.restore_binary_state(stream)?;
        [self.convex_radius, self.volume, self.inner_radius] = numbers;
        self.validate().map_err(invalid)?;
        self.shrink_points();
        Ok(())
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.base.save_material_state()
    }

    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        self.base.restore_material_state(materials)
    }
}

/// The triangles of a hull that were not returned yet. C++ calls it `CHSGetTrianglesContext`.
pub(super) struct HullTriangles<'a> {
    shape: &'a ConvexHullShape,
    local_to_world: Mat44,
    is_inside_out: bool,
    current_face: usize,
    current_triangle: usize,
}

impl HullTriangles<'_> {
    /// See [`GetTrianglesContext::get_triangles_next`].
    pub(super) fn get_triangles_next(
        &mut self,
        max_triangles: usize,
        vertices: &mut [Float3],
        materials: Option<&mut [PhysicsMaterialRef]>,
    ) -> usize {
        let shape = self.shape;
        let mut total_num_triangles = 0;
        while self.current_face < shape.faces.len() && total_num_triangles < max_triangles {
            let face = shape.get_face_vertices(self.current_face);

            // The first vertex of the polygon is shared by all triangles
            let position = |v| self.local_to_world * shape.position(v);
            let v0 = position(face[0]);
            let triangles = face[1 + self.current_triangle..].windows(2);
            let num_triangles_in_face = triangles.len();
            let out = vertices[3 * total_num_triangles..3 * max_triangles].as_chunks_mut::<3>().0.iter_mut();
            let num_triangles = std::cmp::min(num_triangles_in_face, out.len());
            for (out, v) in zip(out, triangles) {
                let (v1, v2) = if self.is_inside_out { (v[1], v[0]) } else { (v[0], v[1]) };
                out.copy_from_slice(&[v0, position(v1), position(v2)].map(Vec3::store_float3));
            }
            total_num_triangles += num_triangles;

            if num_triangles < num_triangles_in_face {
                // Remember where to start next time
                self.current_triangle += num_triangles;
                break;
            }
            self.current_triangle = 0;
            self.current_face += 1;
        }

        if let Some(materials) = materials {
            materials[..total_num_triangles].fill(shape.base.get_material().clone());
        }
        total_num_triangles
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The results of `printf`.
    /// The builder gives no such hull.
    #[test]
    fn a_point_with_one_face_is_an_error() {
        let mut shape = ConvexHullShape::empty();
        shape.points = vec![Point::default(); 3];
        shape.vertex_idx = vec![0, 1, 2, 0, 2, 1];
        shape.planes = vec![Plane::new(Vec3::axis_x(), 0.0); 2];
        shape.faces = vec![HullFace { first_vertex: 0, num_vertices: 3 }];
        let text = "A point must be connected to 2 or more faces!";
        assert_eq!(shape.add_faces_of_point(0).map_err(|e| e.to_string()), Err(text.into()));
        shape.faces.push(HullFace { first_vertex: 3, num_vertices: 3 });
        assert_eq!(shape.add_faces_of_point(0), Ok(()));
    }

    #[test]
    fn numbers_as_in_c() {
        for (v, text) in [
            (0.0, "0"),
            (-0.0, "-0"),
            (1.0, "1"),
            (100.0, "100"),
            (0.1, "0.1"),
            (1.234_567_8, "1.23457"),
            (-12.5, "-12.5"),
            (999_999.0, "999999"),
            (999_999.5, "1e+06"),
            (123_456_790.0, "1.23457e+08"),
            (0.0001, "0.0001"),
            (0.000_012_5, "1.25e-05"),
            (1.0e-10, "1e-10"),
            (2.0e30, "2e+30"),
            (f32::INFINITY, "inf"),
            (f32::NAN, "nan"),
        ] {
            assert_eq!(format_g(v), text);
        }
    }
}
