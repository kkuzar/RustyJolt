// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::renderer::calculate_bounds;
use crate::{
    Batch, CastShadow, CullMode, DebugRenderer, DrawMode, Geometry, GeometryInstance, GeometryRef, Lod, Vertex,
};
use rustyjolt_core::sync::{Mutex, MutexGuard};
use rustyjolt_core::{Hash, UnorderedMap, hash_combine_args};
use rustyjolt_geometry::{AABox, IndexedTriangleNoMaterial, OrientedBox};
use rustyjolt_math::{
    Color, Float2, Float3, LARGE_FLOAT, Mat44, Quat, RMat44, RVec3, Vec3, Vec4, cos, sign, sin, square, std_max, tan,
};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{OnceLock, PoisonError};

const MAX_LEVEL: i32 = 4;
/// Distances of the levels, for an object of about size 1.
const LOD_DISTANCE_FOR_LEVEL: [f32; MAX_LEVEL as usize] = [5.0, 10.0, 40.0, LARGE_FLOAT];
const PI: f32 = std::f32::consts::PI;

/// Tells renderers apart. No two bases of a process have the same one, also not after one is dropped.
///
/// A shape that keeps its batches keeps this with them: another renderer needs batches of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RendererId(u64);

impl Default for DebugRendererBase {
    fn default() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        Self {
            id: RendererId(NEXT.fetch_add(1, Ordering::Relaxed)),
            shapes: OnceLock::new(),
            swing_cones: Cache::default(),
            swing_pyramids: Cache::default(),
            pies: Cache::default(),
            tapered_cylinders: Cache::default(),
        }
    }
}

impl DebugRendererBase {
    /// The number of this renderer.
    pub fn id(&self) -> RendererId {
        self.id
    }
}

/// What a renderer holds for this crate: the predefined shapes, made at the first use, and the geometry of the
/// swing limits, pies and tapered cylinders of the last two frames.
pub struct DebugRendererBase {
    id: RendererId,
    shapes: OnceLock<Shapes>,
    swing_cones: Cache<2>,
    swing_pyramids: Cache<4>,
    pies: Cache<1>,
    tapered_cylinders: Cache<4>,
}

struct Shapes {
    cube: GeometryRef,
    sphere: GeometryRef,
    capsule_top: GeometryRef,
    capsule_mid: GeometryRef,
    capsule_bottom: GeometryRef,
    open_cone: GeometryRef,
    cylinder: GeometryRef,
}

/// Parameters of a cached geometry. As in C++, -0 and 0 are the same key and a NaN is never found again.
#[derive(Clone, Copy, PartialEq)]
struct Key<const N: usize>([f32; N]);

impl<const N: usize> Hash for Key<N> {
    fn get_hash(&self) -> u64 {
        hash_combine_args(&self.0[0], &self.0[1..])
    }
}

/// The maps are only searched, never iterated, so their order has no effect.
#[derive(Default)]
struct Cache<const N: usize>(Mutex<Frames<N>>);

#[derive(Default)]
struct Frames<const N: usize> {
    current: UnorderedMap<Key<N>, GeometryRef>,
    previous: UnorderedMap<Key<N>, GeometryRef>,
}

impl<const N: usize> Cache<N> {
    fn lock(&self) -> MutexGuard<'_, Frames<N>> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// The geometry of this or the last frame, else that of `make`, which is called without the lock.
    fn get(&self, key: [f32; N], make: impl FnOnce() -> Option<GeometryRef>) -> Option<GeometryRef> {
        let key = Key(key);
        {
            let mut frames = self.lock();
            if let Some((_, geometry)) = frames.current.find(&key) {
                return Some(geometry.clone());
            }
            if let Some(geometry) = frames.previous.find(&key).map(|(_, geometry)| geometry.clone()) {
                frames.current.try_emplace(key, geometry.clone());
                return Some(geometry);
            }
        }
        let geometry = make()?;
        // Another thread can have made it in the meantime. The geometry that loses is dropped after the lock: dropping
        // a batch runs code of the renderer
        let mut frames = self.lock();
        if let Some((_, winner)) = frames.current.find(&key) {
            let winner = winner.clone();
            drop(frames);
            return Some(winner);
        }
        frames.current.try_emplace(key, geometry.clone());
        Some(geometry)
    }

    fn next_frame(&self) {
        let dropped = {
            let mut frames = self.lock();
            let current = std::mem::take(&mut frames.current);
            std::mem::replace(&mut frames.previous, current)
        };
        // Outside of the lock: dropping a batch runs code of the renderer
        drop(dropped);
    }
}

/// The index of a corner of an eighth of a sphere, once its vertex is made.
type Corner = Option<u32>;

/// Vertices and indices of the parts of a sphere.
struct Octants<'a> {
    vertices: Vec<Vertex>,
    indices: Vec<u32>,
    support: &'a dyn Fn(Vec3) -> Vec3,
}

impl Octants<'_> {
    fn add(&mut self, directions: [Vec3; 3], uv: Float2, level: u32) {
        self.recurse(directions, [&mut None, &mut None, &mut None], uv, level);
    }

    fn recurse(&mut self, directions: [Vec3; 3], mut corners: [&mut Corner; 3], uv: Float2, level: u32) {
        let [d1, d2, d3] = directions;
        if level == 0 {
            for (direction, corner) in directions.into_iter().zip(&mut corners) {
                let index = *corner.get_or_insert_with(|| {
                    let position = (self.support)(direction).store_float3();
                    self.vertices.push(Vertex { position, normal: direction.store_float3(), uv, color: Color::WHITE });
                    self.vertices.len() as u32 - 1
                });
                self.indices.push(index);
            }
        } else {
            let c1 = (d1 + d2).normalized();
            let c2 = (d2 + d3).normalized();
            let c3 = (d3 + d1).normalized();
            let [i1, i2, i3] = corners;
            let (mut m1, mut m2, mut m3) = (None, None, None);
            self.recurse([d1, c1, c3], [&mut *i1, &mut m1, &mut m3], uv, level - 1);
            self.recurse([c1, c2, c3], [&mut m1, &mut m2, &mut m3], uv, level - 1);
            self.recurse([c1, d2, c2], [&mut m1, &mut *i2, &mut m2], uv, level - 1);
            self.recurse([c3, c2, d3], [&mut m3, &mut m2, &mut *i3], uv, level - 1);
        }
    }
}

fn axes() -> [Vec3; 3] {
    [Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()]
}

/// The angle of part `i` of quarter `q` of a circle that has `num_parts` parts per quarter.
fn circle(q: i32, i: i32, num_parts: i32) -> (f32, f32) {
    let angle = 0.5 * PI * (q as f32 + i as f32 / num_parts as f32);
    (sin(angle), cos(angle))
}

fn unit_box(min_y: f32, max_y: f32) -> AABox {
    AABox::new(Vec3::new(-1.0, min_y, -1.0), Vec3::new(1.0, max_y, 1.0))
}

/// A `Vec3` as a position.
fn to_real(v: Vec3) -> RVec3 {
    RVec3::from(v)
}

/// A position as a `Vec3`.
#[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))]
fn to_float(v: RVec3) -> Vec3 {
    Vec3::from(v)
}

/// The functions of `DebugRenderer` that are not virtual in C++.
impl dyn DebugRenderer + '_ {
    /// Ends a frame: forgets the cached geometry that the last frame did not use.
    pub fn next_frame(&self) {
        let base = self.base();
        base.swing_cones.next_frame();
        base.swing_pyramids.next_frame();
        base.pies.next_frame();
        base.tapered_cylinders.next_frame();
    }

    /// Makes the predefined shapes now, if they are not made yet. C++ does this in the constructor of a renderer:
    /// a recorder must call it there, so that their batches come first. Call it before the first drawing from several
    /// threads, or predefined shapes can be made twice with other batch numbers.
    pub fn initialize(&self) {
        self.shapes();
    }

    fn lines(&self, corners: [RVec3; 8], color: Color) {
        const EDGES: [(usize, usize); 12] =
            [(0, 1), (0, 2), (0, 4), (1, 3), (1, 5), (2, 3), (2, 6), (3, 7), (4, 5), (4, 6), (5, 7), (6, 7)];
        EDGES.iter().for_each(|&(a, b)| self.draw_line(corners[a], corners[b], color));
    }

    /// Draws the edges of a box.
    pub fn draw_wire_box(&self, b: &AABox, color: Color) {
        let corners = std::array::from_fn(|i| {
            let pick = |bit: usize, axis: usize| if i & bit == 0 { b.min[axis] } else { b.max[axis] };
            to_real(Vec3::new(pick(4, 0), pick(2, 1), pick(1, 2)))
        });
        self.lines(corners, color);
    }

    /// Draws the edges of an oriented box. C++: `DrawWireBox`.
    pub fn draw_wire_oriented_box(&self, b: &OrientedBox, color: Color) {
        let e = b.half_extents;
        let corners = std::array::from_fn(|i| {
            let pick = |bit: usize, v: f32| if i & bit == 0 { -v } else { v };
            to_real(b.orientation * Vec3::new(pick(4, e.get_x()), pick(2, e.get_y()), pick(1, e.get_z())))
        });
        self.lines(corners, color);
    }

    /// Draws the edges of a box that a matrix transforms. C++: `DrawWireBox`.
    pub fn draw_wire_box_transformed(&self, matrix: RMat44, b: &AABox, color: Color) {
        let corners = std::array::from_fn(|i| {
            let pick = |bit: usize, axis: usize| if i & bit == 0 { b.min[axis] } else { b.max[axis] };
            matrix * Vec3::new(pick(4, 0), pick(2, 1), pick(1, 2))
        });
        self.lines(corners, color);
    }

    /// Draws three lines through a position.
    pub fn draw_marker(&self, position: RVec3, color: Color, size: f32) {
        for delta in [Vec3::new(0.0, size, 0.0), Vec3::new(size, 0.0, 0.0), Vec3::new(0.0, 0.0, size)] {
            self.draw_line(position - delta, position + delta, color);
        }
    }

    /// Draws a line with an arrow head of length `size` at `to`.
    pub fn draw_arrow(&self, from: RVec3, to: RVec3, color: Color, size: f32) {
        self.draw_line(from, to, color);
        if size > 0.0 {
            let mut dir = to_float(to - from);
            let len = dir.length();
            if len != 0.0 {
                dir *= size / len;
            } else {
                dir = Vec3::new(size, 0.0, 0.0);
            }
            let perp = size * dir.get_normalized_perpendicular();
            self.draw_line(to - dir + perp, to, color);
            self.draw_line(to - dir - perp, to, color);
        }
    }

    /// Draws the axes of a transform: x red, y green, z blue.
    pub fn draw_coordinate_system(&self, transform: RMat44, size: f32) {
        for (axis, color) in axes().into_iter().zip([Color::RED, Color::GREEN, Color::BLUE]) {
            // C++ writes (size, 0, 0), so the other components are +0 for every size
            let pick = |i: usize| if axis[i] != 0.0 { size } else { 0.0 };
            let end = Vec3::new(pick(0), pick(1), pick(2));
            self.draw_arrow(transform.get_translation(), transform * end, color, 0.1 * size);
        }
    }

    /// Draws a square with a cross, and the normal.
    pub fn draw_plane(&self, point: RVec3, normal: Vec3, color: Color, size: f32) {
        let perp1 = normal.cross(Vec3::axis_y()).normalized_or(Vec3::axis_x());
        let perp2 = perp1.cross(normal).normalized();
        let perp1 = normal.cross(perp2);
        let corners = [perp1 + perp2, perp1 - perp2, -perp1 - perp2, -perp1 + perp2].map(|c| point + size * c);
        for (a, b) in [(0, 2), (1, 3), (0, 1), (1, 2), (2, 3), (3, 0)] {
            self.draw_line(corners[a], corners[b], color);
        }
        self.draw_arrow(point, point + size * normal, color, 0.1 * size);
    }

    /// Draws the edges of a triangle.
    pub fn draw_wire_triangle(&self, v1: RVec3, v2: RVec3, v3: RVec3, color: Color) {
        self.draw_line(v1, v2, color);
        self.draw_line(v2, v3, color);
        self.draw_line(v3, v1, color);
    }

    /// Draws the edges of a polygon as arrows.
    pub fn draw_wire_polygon(&self, transform: RMat44, vertices: &[Vec3], color: Color, arrow_size: f32) {
        for (i, &v) in vertices.iter().enumerate() {
            let next = vertices[(i + 1) % vertices.len()];
            self.draw_arrow(transform * v, transform * next, color, arrow_size);
        }
    }

    /// Draws a sphere of triangle edges. C++ takes `level` 3 by default.
    pub fn draw_wire_sphere(&self, center: RVec3, radius: f32, color: Color, level: i32) {
        self.draw_wire_unit_sphere(RMat44::translation(center) * Mat44::scale_uniform(radius), color, level);
    }

    /// Draws a transformed unit sphere of triangle edges, with `8 * 4^level` triangles.
    pub fn draw_wire_unit_sphere(&self, matrix: RMat44, color: Color, level: i32) {
        let [x, y, z] = axes();
        for z in [z, -z] {
            for directions in [[x, y, z], [-x, y, z], [x, -y, z], [-x, -y, z]] {
                self.wire_sphere(matrix, color, directions, level);
            }
        }
    }

    fn wire_sphere(&self, matrix: RMat44, color: Color, [d1, d2, d3]: [Vec3; 3], level: i32) {
        if level <= 0 {
            self.draw_wire_triangle(matrix * d1, matrix * d2, matrix * d3, color);
        } else {
            let c1 = (d1 + d2).normalized();
            let c2 = (d2 + d3).normalized();
            let c3 = (d3 + d1).normalized();
            for directions in [[d1, c1, c3], [c1, c2, c3], [c1, d2, c2], [c3, c2, d3]] {
                self.wire_sphere(matrix, color, directions, level - 1);
            }
        }
    }

    /// Makes a batch of an indexed mesh, with smooth normals. C++: `CreateTriangleBatch`.
    ///
    /// Panics when an index is not a vertex.
    pub fn create_batch_from_indexed_triangles(
        &self,
        positions: &[Float3],
        triangles: &[IndexedTriangleNoMaterial],
    ) -> Batch {
        let mut vertices: Vec<Vertex> =
            positions.iter().map(|&position| Vertex { position, color: Color::WHITE, ..Default::default() }).collect();
        for triangle in triangles {
            let [a, b, c] = triangle.idx.map(|i| Vec3::from(vertices[i as usize].position));
            let normal = (b - a).cross(c - a).normalized();
            for i in triangle.idx {
                let vertex = &mut vertices[i as usize];
                vertex.normal = (Vec3::from(vertex.normal) + normal).store_float3();
            }
        }
        for vertex in &mut vertices {
            vertex.normal = Vec3::from(vertex.normal).normalized().store_float3();
        }
        let indices: Vec<u32> = triangles.iter().flat_map(|t| t.idx).collect();
        self.create_indexed_batch(&vertices, &indices)
    }

    /// Makes a batch of a convex shape from its support function, and its bounds. Each level makes four times as
    /// many triangles. C++: `CreateTriangleBatchForConvex`.
    pub fn create_triangle_batch_for_convex(&self, support: &dyn Fn(Vec3) -> Vec3, level: u32) -> (Batch, AABox) {
        let [x, y, z] = axes();
        let mut octants = Octants { vertices: Vec::new(), indices: Vec::new(), support };
        let (low, high) = (Float2::new(0.25, 0.25), Float2::new(0.25, 0.75));
        octants.add([x, y, z], low, level);
        octants.add([y, -x, z], high, level);
        octants.add([-y, x, z], high, level);
        octants.add([-x, -y, z], low, level);
        octants.add([y, x, -z], high, level);
        octants.add([-x, y, -z], low, level);
        octants.add([x, -y, -z], low, level);
        octants.add([-y, -x, -z], high, level);
        let bounds = calculate_bounds(&octants.vertices);
        (self.create_indexed_batch(&octants.vertices, &octants.indices), bounds)
    }

    /// Makes a geometry with four levels of detail of a convex shape.
    pub fn create_triangle_geometry_for_convex(&self, support: &dyn Fn(Vec3) -> Vec3) -> GeometryRef {
        let mut lods = Vec::new();
        let mut bounds = None;
        for level in (1..=MAX_LEVEL).rev() {
            let (batch, level_bounds) = self.create_triangle_batch_for_convex(support, level as u32);
            bounds.get_or_insert(level_bounds);
            lods.push(Lod { batch, distance: LOD_DISTANCE_FOR_LEVEL[(MAX_LEVEL - level) as usize] });
        }
        let mut geometry = Geometry::new(bounds.unwrap_or_default());
        geometry.lods = lods;
        GeometryRef::new(geometry)
    }

    fn create_cylinder(&self, top: f32, bottom: f32, top_radius: f32, bottom_radius: f32, level: i32) -> Batch {
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        for q in 0..4 {
            let uv = Float2::new(0.25, if q & 1 == 0 { 0.75 } else { 0.25 });
            let center = vertices.len() as u32;
            let nt = Float3::new(0.0, 1.0, 0.0);
            let nb = Float3::new(0.0, -1.0, 0.0);
            let vertex = |position, normal| Vertex { position, normal, uv, color: Color::WHITE };
            vertices.push(vertex(Float3::new(0.0, top, 0.0), nt));
            vertices.push(vertex(Float3::new(0.0, bottom, 0.0), nb));
            let first = vertices.len() as u32;
            let num_parts = 1 << level;
            for i in 0..=num_parts {
                let (s, c) = circle(q, i, num_parts);
                let vt = Float3::new(top_radius * s, top, top_radius * c);
                let vb = Float3::new(bottom_radius * s, bottom, bottom_radius * c);
                let edge = Vec3::from(vt) - Vec3::from(vb);
                let n = edge.cross(Vec3::new(s, 0.0, c).cross(edge)).normalized().store_float3();
                vertices.extend([vertex(vt, nt), vertex(vb, nb), vertex(vt, n), vertex(vb, n)]);
            }
            for i in 0..num_parts as u32 {
                let start = first + 4 * i;
                indices.extend([center, start, start + 4]);
                indices.extend([center + 1, start + 5, start + 1]);
                indices.extend([start + 2, start + 3, start + 7]);
                indices.extend([start + 2, start + 7, start + 6]);
            }
        }
        self.create_indexed_batch(&vertices, &indices)
    }

    /// The predefined shapes. The order in which the batches are made is that of C++.
    fn shapes(&self) -> &Shapes {
        let cell = &self.base().shapes;
        if let Some(shapes) = cell.get() {
            return shapes;
        }
        // Not in `get_or_init`: code of the renderer runs here, also the drop of batches when it panics. Two threads
        // can both make the shapes at the first use; the shapes that lose are dropped here
        let shapes = self.make_shapes();
        drop(cell.set(shapes));
        cell.get().expect("set above or by another thread")
    }

    fn make_shapes(&self) -> Shapes {
        // Box
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        let v: [Vec3; 8] = [
            [-1.0, 1.0, -1.0],
            [1.0, 1.0, -1.0],
            [1.0, 1.0, 1.0],
            [-1.0, 1.0, 1.0],
            [-1.0, -1.0, -1.0],
            [1.0, -1.0, -1.0],
            [1.0, -1.0, 1.0],
            [-1.0, -1.0, 1.0],
        ]
        .map(|[x, y, z]| Vec3::new(x, y, z));
        // Top, bottom, left, right, front, back
        for quad in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 4, 7, 3], [2, 6, 5, 1], [3, 7, 6, 2], [0, 1, 5, 4]] {
            let [v1, v2, v3, v4] = quad.map(|i| v[i]);
            let start = vertices.len() as u32;
            let normal = (v2 - v1).cross(v3 - v1).normalized().store_float3();
            for (position, uv) in [(v1, (0.0, 0.0)), (v2, (2.0, 0.0)), (v3, (2.0, 2.0)), (v4, (0.0, 2.0))] {
                let uv = Float2::new(uv.0, uv.1);
                vertices.push(Vertex { position: position.store_float3(), normal, uv, color: Color::WHITE });
            }
            indices.extend([0, 1, 2, 0, 2, 3].map(|i| start + i));
        }
        let cube = Geometry::with_batch(self.create_indexed_batch(&vertices, &indices), unit_box(-1.0, 1.0));

        let sphere_support = |direction: Vec3| direction;
        let mut sphere = Geometry::new(unit_box(-1.0, 1.0));
        let mut capsule_bottom = Geometry::new(unit_box(-1.0, 0.0));
        let mut capsule_top = Geometry::new(unit_box(0.0, 1.0));
        let mut capsule_mid = Geometry::new(unit_box(-1.0, 1.0));
        let mut open_cone = Geometry::new(unit_box(0.0, 1.0));
        let mut cylinder = Geometry::new(unit_box(-1.0, 1.0));

        let [x, y, z] = axes();
        let (low, high) = (Float2::new(0.25, 0.25), Float2::new(0.25, 0.75));
        for level in (1..=MAX_LEVEL).rev() {
            let distance = LOD_DISTANCE_FOR_LEVEL[(MAX_LEVEL - level) as usize];
            let lod = |batch| Lod { batch, distance };

            sphere.lods.push(lod(self.create_triangle_batch_for_convex(&sphere_support, level as u32).0));

            let half_sphere = |parts: [([Vec3; 3], Float2); 4]| {
                let mut octants = Octants { vertices: Vec::new(), indices: Vec::new(), support: &sphere_support };
                parts.into_iter().for_each(|(directions, uv)| octants.add(directions, uv, level as u32));
                self.create_indexed_batch(&octants.vertices, &octants.indices)
            };
            capsule_bottom.lods.push(lod(half_sphere([
                ([-x, -y, z], low),
                ([-y, x, z], high),
                ([x, -y, -z], low),
                ([-y, -x, -z], high),
            ])));
            capsule_top.lods.push(lod(half_sphere([
                ([x, y, z], high),
                ([y, -x, z], low),
                ([y, x, -z], low),
                ([-x, y, -z], high),
            ])));

            // Capsule middle part
            let mut vertices = Vec::new();
            let mut indices = Vec::new();
            for q in 0..4 {
                let uv = if q & 1 == 0 { low } else { high };
                let first = vertices.len() as u32;
                let num_parts = 1 << level;
                for i in 0..=num_parts {
                    let (s, c) = circle(q, i, num_parts);
                    let normal = Float3::new(s, 0.0, c);
                    let vertex = |position| Vertex { position, normal, uv, color: Color::WHITE };
                    vertices.extend([vertex(Float3::new(s, 1.0, c)), vertex(Float3::new(s, -1.0, c))]);
                }
                for i in 0..num_parts as u32 {
                    let start = first + 2 * i;
                    indices.extend([0, 1, 3, 0, 3, 2].map(|i| start + i));
                }
            }
            capsule_mid.lods.push(lod(self.create_indexed_batch(&vertices, &indices)));

            // Open cone
            let mut vertices = Vec::new();
            let mut indices = Vec::new();
            for q in 0..4 {
                let uv = if q & 1 == 0 { low } else { high };
                let first = vertices.len() as u32;
                let num_parts = 2 << level;
                for i in 0..=num_parts {
                    let (s, c) = circle(q, i, num_parts);
                    // Normal to the edge from the top to the bottom vertex
                    let normal = Vec3::new(s, -square(s) - square(c), c).normalized().store_float3();
                    let vertex = |position| Vertex { position, normal, uv, color: Color::WHITE };
                    vertices.extend([vertex(Float3::default()), vertex(Float3::new(s, 1.0, c))]);
                }
                for i in 0..num_parts as u32 {
                    let start = first + 2 * i;
                    indices.extend([0, 1, 3].map(|i| start + i));
                }
            }
            open_cone.lods.push(lod(self.create_indexed_batch(&vertices, &indices)));

            cylinder.lods.push(lod(self.create_cylinder(1.0, -1.0, 1.0, 1.0, level)));
        }

        Shapes {
            cube: cube.into(),
            sphere: sphere.into(),
            capsule_top: capsule_top.into(),
            capsule_mid: capsule_mid.into(),
            capsule_bottom: capsule_bottom.into(),
            open_cone: open_cone.into(),
            cylinder: cylinder.into(),
        }
    }

    /// Draws a geometry with the bounds and the LOD scale that follow from the matrix. C++ draws back faces culled,
    /// with shadow and solid by default.
    pub fn draw_geometry(
        &self,
        model_matrix: RMat44,
        model_color: Color,
        geometry: &GeometryRef,
        cull_mode: CullMode,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        let lod_scale_sq = std_max(
            std_max(model_matrix.get_axis_x().length_sq(), model_matrix.get_axis_y().length_sq()),
            model_matrix.get_axis_z().length_sq(),
        );
        let instance = GeometryInstance {
            model_matrix,
            world_space_bounds: geometry.bounds.transformed_r(model_matrix),
            lod_scale_sq,
            model_color,
            cull_mode,
            cast_shadow,
            draw_mode,
        };
        self.draw_geometry_with_bounds(&instance, geometry);
    }

    /// Draws a box.
    pub fn draw_box(&self, b: &AABox, color: Color, cast_shadow: CastShadow, draw_mode: DrawMode) {
        // Prevent a division by zero when an edge has length 0
        let mut m = RMat44::scale(Vec3::max(b.get_extent(), Vec3::replicate(1.0e-6)));
        m.set_translation(to_real(b.get_center()));
        self.draw_geometry(m, color, &self.shapes().cube, CullMode::CullBackFace, cast_shadow, draw_mode);
    }

    /// Draws a box that a matrix transforms. C++: `DrawBox`.
    pub fn draw_box_transformed(
        &self,
        matrix: RMat44,
        b: &AABox,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        let mut m = Mat44::scale(Vec3::max(b.get_extent(), Vec3::replicate(1.0e-6)));
        m.set_translation(b.get_center());
        self.draw_geometry(matrix * m, color, &self.shapes().cube, CullMode::CullBackFace, cast_shadow, draw_mode);
    }

    /// Draws a sphere.
    pub fn draw_sphere(&self, center: RVec3, radius: f32, color: Color, cast_shadow: CastShadow, draw_mode: DrawMode) {
        let matrix = RMat44::translation(center) * Mat44::scale_uniform(radius);
        self.draw_unit_sphere(matrix, color, cast_shadow, draw_mode);
    }

    /// Draws a transformed sphere of radius 1.
    pub fn draw_unit_sphere(&self, matrix: RMat44, color: Color, cast_shadow: CastShadow, draw_mode: DrawMode) {
        self.draw_geometry(matrix, color, &self.shapes().sphere, CullMode::CullBackFace, cast_shadow, draw_mode);
    }

    /// Draws a capsule along the y axis, with the centers of its half spheres at `-half_height_of_cylinder` and
    /// `half_height_of_cylinder`.
    pub fn draw_capsule(
        &self,
        matrix: RMat44,
        half_height_of_cylinder: f32,
        radius: f32,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        let scale_matrix = Mat44::scale_uniform(radius);
        let local_bounds = AABox::new(
            Vec3::new(-radius, -half_height_of_cylinder - radius, -radius),
            Vec3::new(radius, half_height_of_cylinder + radius, radius),
        );
        let world_space_bounds = local_bounds.transformed_r(matrix);
        let half = |y| matrix * Mat44::translation(Vec3::new(0.0, y, 0.0)) * scale_matrix;
        let shapes = self.shapes();
        for (model_matrix, geometry) in [
            (half(-half_height_of_cylinder), &shapes.capsule_bottom),
            (half(half_height_of_cylinder), &shapes.capsule_top),
            (matrix * Mat44::scale(Vec3::new(radius, half_height_of_cylinder, radius)), &shapes.capsule_mid),
        ] {
            let instance = GeometryInstance {
                model_matrix,
                world_space_bounds,
                lod_scale_sq: square(radius),
                model_color: color,
                cull_mode: CullMode::CullBackFace,
                cast_shadow,
                draw_mode,
            };
            self.draw_geometry_with_bounds(&instance, geometry);
        }
    }

    /// Draws a cylinder along the y axis from `-half_height` to `half_height`.
    pub fn draw_cylinder(
        &self,
        matrix: RMat44,
        half_height: f32,
        radius: f32,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        let local_transform = Mat44::new(
            Vec4::new(radius, 0.0, 0.0, 0.0),
            Vec4::new(0.0, half_height, 0.0, 0.0),
            Vec4::new(0.0, 0.0, radius, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0),
        );
        let transform = matrix * local_transform;
        let cylinder = &self.shapes().cylinder;
        let instance = GeometryInstance {
            model_matrix: transform,
            world_space_bounds: cylinder.bounds.transformed_r(transform),
            lod_scale_sq: square(radius),
            model_color: color,
            cull_mode: CullMode::CullBackFace,
            cast_shadow,
            draw_mode,
        };
        self.draw_geometry_with_bounds(&instance, cylinder);
    }

    /// Draws a cone without its base. The base has its center at `top + length * axis`; a negative `half_angle`
    /// turns the cone around. `axis` and `perpendicular` are unit vectors at a right angle.
    pub fn draw_open_cone(
        &self,
        top: RVec3,
        axis: Vec3,
        perpendicular: Vec3,
        half_angle: f32,
        length: f32,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        debug_assert!(axis.is_normalized(1.0e-4));
        debug_assert!(perpendicular.is_normalized(1.0e-4));
        debug_assert!(perpendicular.dot(axis).abs() < 1.0e-4);

        let cone_axis = sign(half_angle) * length * axis;
        let scale = length * tan(half_angle.abs());
        if scale != 0.0 {
            let perp1 = scale * perpendicular;
            let perp2 = scale * axis.cross(perpendicular);
            let transform = RMat44::with_translation(
                Vec4::from_vec3(perp1, 0.0),
                Vec4::from_vec3(cone_axis, 0.0),
                Vec4::from_vec3(perp2, 0.0),
                top,
            );
            self.draw_geometry(transform, color, &self.shapes().open_cone, CullMode::Off, cast_shadow, draw_mode);
        }
    }

    fn create_swing_limit_geometry(&self, directions: &[Vec3; 64]) -> GeometryRef {
        let n = directions.len();
        let mut vertices = Vec::with_capacity(2 * n);
        for (i, &pos) in directions.iter().enumerate() {
            let prev = directions[(i + n - 1) % n];
            let next = directions[(i + 1) % n];
            let normal =
                0.5 * (next.cross(pos).normalized_or(Vec3::zero()) + pos.cross(prev).normalized_or(Vec3::zero()));
            let vertex = |position| Vertex {
                position,
                normal: normal.store_float3(),
                uv: Float2::default(),
                color: Color::WHITE,
            };
            vertices.extend([vertex(Float3::default()), vertex(pos.store_float3())]);
        }
        let indices: Vec<u32> = (0..n as u32).flat_map(|i| [2 * i, (2 * i + 3) % (2 * n as u32), 2 * i + 1]).collect();
        let batch = self.create_indexed_batch(&vertices, &indices);
        Geometry::with_batch(batch, calculate_bounds(&vertices)).into()
    }

    fn draw_limit(
        &self,
        matrix: RMat44,
        geometry: &GeometryRef,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        self.draw_geometry(matrix, color, geometry, CullMode::Off, cast_shadow, draw_mode);
    }

    /// Draws the swing limits of a `SwingTwistConstraintPart` of type cone. The half angles are in `[0, PI]`.
    pub fn draw_swing_cone_limits(
        &self,
        matrix: RMat44,
        swing_y_half_angle: f32,
        swing_z_half_angle: f32,
        edge_length: f32,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        debug_assert!((0.0..=PI).contains(&swing_y_half_angle));
        debug_assert!((0.0..=PI).contains(&swing_z_half_angle));
        debug_assert!(edge_length > 0.0);

        let geometry = self.base().swing_cones.get([swing_y_half_angle, swing_z_half_angle], || {
            // The y and z of the quaternion are limited to an ellipse with radii e1 and e2
            let e1 = sin(0.5 * swing_z_half_angle);
            let e2 = sin(0.5 * swing_y_half_angle);
            // Nothing to draw
            if (e1 <= 0.0 && e2 <= 0.0) || (e2 >= 1.0 && e1 >= 1.0) {
                return None;
            }
            let e1_sq = square(e1);
            let e2_sq = square(e2);
            let directions = std::array::from_fn(|i| {
                let segment = (i % 32) as f32;
                let (mut y, mut z);
                if e2_sq > e1_sq {
                    // Trace y
                    y = e2 - 2.0 * segment * e2 / 32.0;
                    let z_sq = e1_sq - e1_sq / e2_sq * square(y);
                    z = if z_sq <= 0.0 { 0.0 } else { z_sq.sqrt() };
                } else {
                    // Trace z
                    z = -e1 + 2.0 * segment * e1 / 32.0;
                    let y_sq = e2_sq - e2_sq / e1_sq * square(z);
                    y = if y_sq <= 0.0 { 0.0 } else { y_sq.sqrt() };
                }
                // The other side
                if i >= 32 {
                    z = -z;
                    y = -y;
                }
                let w = (1.0 - Vec3::new(0.0, y, z).length_sq()).sqrt();
                Quat::new(0.0, y, z, w).rotate_axis_x()
            });
            Some(self.create_swing_limit_geometry(&directions))
        });
        if let Some(geometry) = geometry {
            self.draw_limit(matrix * Mat44::scale_uniform(edge_length), &geometry, color, cast_shadow, draw_mode);
        }
    }

    /// Draws the swing limits of a `SwingTwistConstraintPart` of type pyramid.
    pub fn draw_swing_pyramid_limits(
        &self,
        matrix: RMat44,
        min_swing_y_angle: f32,
        max_swing_y_angle: f32,
        min_swing_z_angle: f32,
        max_swing_z_angle: f32,
        edge_length: f32,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        debug_assert!(min_swing_y_angle <= max_swing_y_angle && min_swing_z_angle <= max_swing_z_angle);
        debug_assert!(edge_length > 0.0);

        let key = [min_swing_y_angle, max_swing_y_angle, min_swing_z_angle, max_swing_z_angle];
        let geometry = self.base().swing_pyramids.get(key, || {
            let [min_y, max_y, min_z, max_z] = key;
            // q = rotation around z * rotation around y with q.x = 0, as SwingTwistConstraintPart::ClampSwingTwist
            let get_axis = |y: f32, z: f32| {
                let (hy, hz) = (0.5 * y, 0.5 * z);
                let (cos_hy, cos_hz) = (cos(hy), cos(hz));
                Quat::new(0.0, sin(hy) * cos_hz, cos_hy * sin(hz), cos_hy * cos_hz).normalized().rotate_axis_x()
            };
            let directions = std::array::from_fn(|i| {
                let segment = (i % 16) as f32;
                match i / 16 {
                    0 => get_axis(min_y, max_z - (max_z - min_z) * segment / 16.0),
                    1 => get_axis(min_y + (max_y - min_y) * segment / 16.0, min_z),
                    2 => get_axis(max_y, min_z + (max_z - min_z) * segment / 16.0),
                    _ => get_axis(max_y - (max_y - min_y) * segment / 16.0, max_z),
                }
            });
            Some(self.create_swing_limit_geometry(&directions))
        });
        if let Some(geometry) = geometry {
            self.draw_limit(matrix * Mat44::scale_uniform(edge_length), &geometry, color, cast_shadow, draw_mode);
        }
    }

    /// Draws a part of a circle between two angles, measured from `axis` around `normal`. Both are unit vectors at
    /// a right angle. Draws nothing for angles that are not numbers or more than 1000 turns apart: C++ makes the
    /// vertices on the stack and crashes when the angles are much further apart.
    pub fn draw_pie(
        &self,
        center: RVec3,
        radius: f32,
        normal: Vec3,
        axis: Vec3,
        min_angle: f32,
        max_angle: f32,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        if min_angle >= max_angle {
            return;
        }
        debug_assert!(axis.is_normalized(1.0e-4));
        debug_assert!(normal.is_normalized(1.0e-4));
        debug_assert!(normal.dot(axis).abs() < 1.0e-4);

        // The geometry depends only on the difference of the angles
        let delta_angle = max_angle - min_angle;
        let geometry = self.base().pies.get([delta_angle], || {
            let parts = (64.0 * delta_angle / (2.0 * PI)).ceil();
            if parts.is_nan() || parts > 64_000.0 {
                return None;
            }
            let num_parts = parts as u32;
            let vertex = |position| Vertex {
                position,
                normal: Float3::new(0.0, 1.0, 0.0),
                uv: Float2::default(),
                color: Color::WHITE,
            };
            let mut vertices = vec![vertex(Float3::default())];
            vertices.extend((0..=num_parts).map(|i| {
                let angle = i as f32 / num_parts as f32 * delta_angle;
                vertex(Float3::new(cos(angle), 0.0, sin(angle)))
            }));
            let indices: Vec<u32> = (0..num_parts).flat_map(|i| [0, i + 1, i + 2]).collect();
            let batch = self.create_indexed_batch(&vertices, &indices);
            Some(Geometry::with_batch(batch, calculate_bounds(&vertices)).into())
        });
        if let Some(geometry) = geometry {
            let matrix = RMat44::with_translation(
                Vec4::from_vec3(radius * axis, 0.0),
                Vec4::from_vec3(radius * normal, 0.0),
                Vec4::from_vec3(radius * normal.cross(axis), 0.0),
                center,
            ) * Mat44::rotation_y(-min_angle);
            self.draw_limit(matrix, &geometry, color, cast_shadow, draw_mode);
        }
    }

    /// Draws a cylinder along the y axis from `bottom` to `top` with a radius at each end.
    pub fn draw_tapered_cylinder(
        &self,
        matrix: RMat44,
        top: f32,
        bottom: f32,
        top_radius: f32,
        bottom_radius: f32,
        color: Color,
        cast_shadow: CastShadow,
        draw_mode: DrawMode,
    ) {
        let geometry = self.base().tapered_cylinders.get([top, bottom, top_radius, bottom_radius], || {
            let max_radius = std_max(top_radius, bottom_radius);
            let bounds =
                AABox::new(Vec3::new(-max_radius, bottom, -max_radius), Vec3::new(max_radius, top, max_radius));
            let mut geometry = Geometry::new(bounds);
            for level in (1..=MAX_LEVEL).rev() {
                let batch = self.create_cylinder(top, bottom, top_radius, bottom_radius, level);
                geometry.lods.push(Lod { batch, distance: LOD_DISTANCE_FOR_LEVEL[(MAX_LEVEL - level) as usize] });
            }
            Some(geometry.into())
        });
        if let Some(geometry) = geometry {
            self.draw_geometry(matrix, color, &geometry, CullMode::CullBackFace, cast_shadow, draw_mode);
        }
    }
}
