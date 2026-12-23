// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the calls that reach a renderer with those of C++, bit by bit. The module is `oracle/src/DebugRenderer.cpp`.

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_debug::*;
use rustyjolt_geometry::{AABox, IndexedTriangleNoMaterial, OrientedBox};
use rustyjolt_math::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Mutex;

/// The calls as words, as the recorder of the oracle writes them.
#[derive(Default)]
struct Log {
    words: Vec<u32>,
    calls: u32,
    batches: u32,
}

#[derive(Default)]
struct Recorder {
    base: DebugRendererBase,
    log: Mutex<Log>,
}

fn hash(words: &[u32]) -> u64 {
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    hash_bytes(&bytes, HASH_SEED)
}

impl Log {
    fn u32(&mut self, v: u32) {
        self.words.push(v);
    }

    fn u64(&mut self, v: u64) {
        self.words.extend([v as u32, (v >> 32) as u32]);
    }

    fn f32(&mut self, v: f32) {
        self.u32(if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() });
    }

    #[cfg(not(feature = "double-precision"))]
    fn vec3(&mut self, v: Vec3) {
        (0..3).for_each(|i| self.f32(v[i]));
    }

    fn rvec3(&mut self, v: RVec3) {
        #[cfg(not(feature = "double-precision"))]
        self.vec3(v);
        #[cfg(feature = "double-precision")]
        for i in 0..3 {
            self.u64(if v[i].is_nan() { 0x7ff8_0000_0000_0000 } else { v[i].to_bits() });
        }
    }

    fn matrix(&mut self, m: RMat44) {
        for column in 0..3 {
            let c = m.get_column4(column);
            (0..4).for_each(|i| self.f32(c[i]));
        }
        #[cfg(not(feature = "double-precision"))]
        {
            let c = m.get_column4(3);
            (0..4).for_each(|i| self.f32(c[i]));
        }
        #[cfg(feature = "double-precision")]
        self.rvec3(m.get_translation());
    }

    /// Without the sign of zeros: the minimum and maximum of NEON order -0 before 0, those of SSE do not.
    fn aabox(&mut self, b: &AABox) {
        for v in [b.min, b.max] {
            (0..3).for_each(|i| self.f32(v[i] + 0.0));
        }
    }

    fn call(&mut self, kind: u32) {
        self.calls += 1;
        self.u32(kind);
    }

    fn batch(&mut self, kind: u32, num_vertices: usize, num_indices: usize, data: &Log) -> Batch {
        self.call(kind);
        self.u32(num_vertices as u32);
        self.u32(num_indices as u32);
        self.u64(hash(&data.words));
        self.batches += 1;
        Batch::new(self.batches)
    }

    fn vertex(&mut self, v: &Vertex) {
        let (p, n) = (v.position, v.normal);
        [p.x, p.y, p.z, n.x, n.y, n.z, v.uv.x, v.uv.y].into_iter().for_each(|f| self.f32(f));
        self.u32(v.color.get_u32());
    }
}

impl DebugRenderer for Recorder {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        let mut log = self.log.lock().unwrap();
        log.call(1);
        log.rvec3(from);
        log.rvec3(to);
        log.u32(color.get_u32());
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        let mut log = self.log.lock().unwrap();
        log.call(2);
        vertices.into_iter().for_each(|v| log.rvec3(v));
        log.u32(color.get_u32());
        log.u32(cast_shadow as u32);
    }

    fn create_triangle_batch(&self, triangles: &[Triangle]) -> Batch {
        let mut data = Log::default();
        triangles.iter().flat_map(|t| &t.v).for_each(|v| data.vertex(v));
        self.log.lock().unwrap().batch(3, triangles.len(), 0, &data)
    }

    fn create_indexed_batch(&self, vertices: &[Vertex], indices: &[u32]) -> Batch {
        let mut data = Log::default();
        vertices.iter().for_each(|v| data.vertex(v));
        data.words.extend_from_slice(indices);
        self.log.lock().unwrap().batch(4, vertices.len(), indices.len(), &data)
    }

    fn draw_geometry_with_bounds(&self, instance: &GeometryInstance, geometry: &GeometryRef) {
        let mut log = self.log.lock().unwrap();
        log.call(5);
        log.matrix(instance.model_matrix);
        log.aabox(&instance.world_space_bounds);
        log.f32(instance.lod_scale_sq);
        log.u32(instance.model_color.get_u32());
        log.aabox(&geometry.bounds);
        log.u32(geometry.lods.len() as u32);
        for lod in &geometry.lods {
            log.u32(*lod.batch.downcast_ref().expect("a batch of this renderer"));
            log.f32(lod.distance);
        }
        log.u32(instance.cull_mode as u32);
        log.u32(instance.cast_shadow as u32);
        log.u32(instance.draw_mode as u32);
    }

    fn draw_text_3d(&self, _: RVec3, _: &str, _: Color, _: f32) {}
}

impl Recorder {
    /// A renderer whose log starts after the predefined shapes.
    fn fresh() -> Self {
        let recorder = Self::default();
        recorder.dynamic().initialize();
        let mut log = recorder.log.lock().unwrap();
        log.words.clear();
        log.calls = 0;
        drop(log);
        recorder
    }

    fn dynamic(&self) -> &(dyn DebugRenderer + 'static) {
        self
    }

    fn result(&self, o: &mut Out) {
        let log = self.log.lock().unwrap();
        o.u32(log.calls);
        o.u64(hash(&log.words));
    }
}

/// Reads the values that the oracle drew.
trait Read {
    fn v3(&mut self) -> Vec3;
    fn point(&mut self) -> RVec3;
    fn rot(&mut self) -> Quat;
    fn matrix(&mut self) -> RMat44;
    fn color(&mut self) -> Color;
    fn aabox(&mut self) -> AABox;
    fn size(&mut self) -> f32;
    fn shadow(&mut self) -> CastShadow;
    fn mode(&mut self) -> DrawMode;
    fn angle(&mut self) -> f32;
}

impl Read for In<'_> {
    fn v3(&mut self) -> Vec3 {
        let [x, y, z] = self.f32s();
        Vec3::new(x, y, z)
    }

    fn point(&mut self) -> RVec3 {
        let [x, y, z] = self.f64s();
        RVec3::new(x as Real, y as Real, z as Real)
    }

    fn rot(&mut self) -> Quat {
        let [x, y, z, w] = self.f32s();
        Quat::new(x, y, z, w)
    }

    fn matrix(&mut self) -> RMat44 {
        let q = self.rot();
        let scale = self.v3();
        RMat44::rotation_translation(q, self.point()).pre_scaled(scale)
    }

    fn color(&mut self) -> Color {
        let [r, g, b, a] = self.u32().to_le_bytes();
        Color { r, g, b, a }
    }

    fn aabox(&mut self) -> AABox {
        let (a, mut b) = (self.v3(), self.v3());
        if self.i32() == 0 {
            b = Vec3::new(b.get_x(), a.get_y(), b.get_z());
        }
        AABox::new(Vec3::min(a, b), Vec3::max(a, b))
    }

    fn size(&mut self) -> f32 {
        let special = self.i32();
        let value = self.f32();
        match special {
            0 => 0.0,
            1 => -0.0,
            2 => -value,
            _ => value,
        }
    }

    fn shadow(&mut self) -> CastShadow {
        [CastShadow::On, CastShadow::Off][self.u32() as usize]
    }

    fn mode(&mut self) -> DrawMode {
        [DrawMode::Solid, DrawMode::Wireframe][self.u32() as usize]
    }

    fn angle(&mut self) -> f32 {
        const PI: f32 = std::f32::consts::PI;
        let choice = self.i32() as usize;
        let other = self.f32();
        [0.0, -0.0, 0.5, 1.0, 0.5 * PI, PI].get(choice).copied().unwrap_or(other)
    }
}

fn wire_box(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let b = i.aabox();
    r.dynamic().draw_wire_box(&b, i.color());
    let m = i.matrix();
    r.dynamic().draw_wire_box_transformed(m, &b, i.color());
    let q = i.rot();
    let t = i.v3();
    let oriented = OrientedBox::new(Mat44::rotation_translation(q, t), b.get_extent());
    r.dynamic().draw_wire_oriented_box(&oriented, i.color());
    r.result(o);
}

fn lines(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let d = r.dynamic();
    let (a, b, c) = (i.point(), i.point(), i.point());
    let color = i.color();
    let size = i.size();
    d.draw_marker(a, color, size);
    d.draw_arrow(a, b, color, size);
    d.draw_arrow(a, a, color, size);
    d.draw_wire_triangle(a, b, c, color);
    let m = i.matrix();
    d.draw_coordinate_system(m, size);
    let normal = if i.i32() == 0 { Vec3::axis_y() } else { i.v3() };
    d.draw_plane(b, normal, color, size);
    let polygon: Vec<Vec3> = (0..i.i32()).map(|_| i.v3()).collect();
    d.draw_wire_polygon(m, &polygon, color, size);
    r.result(o);
}

fn wire_sphere(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let center = i.point();
    let radius = i.size();
    let color = i.color();
    let level = i.i32();
    r.dynamic().draw_wire_sphere(center, radius, color, level);
    let m = i.matrix();
    r.dynamic().draw_wire_unit_sphere(m, color, i.i32());
    r.result(o);
}

fn shapes(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let d = r.dynamic();
    let b = i.aabox();
    let m = i.matrix();
    let color = i.color();
    let (shadow, mode) = (i.shadow(), i.mode());
    d.draw_box(&b, color, shadow, mode);
    d.draw_box_transformed(m, &b, color, shadow, mode);
    let center = i.point();
    let (radius, half_height) = (i.size(), i.size());
    d.draw_sphere(center, radius, color, shadow, mode);
    d.draw_unit_sphere(m, color, shadow, mode);
    d.draw_capsule(m, half_height, radius, color, shadow, mode);
    d.draw_cylinder(m, half_height, radius, color, shadow, mode);
    r.result(o);
}

fn open_cone(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let top = i.point();
    let axis = i.v3();
    let half_angle = if i.i32() == 0 { 0.0 } else { i.f32() };
    let length = i.size();
    let (color, shadow, mode) = (i.color(), i.shadow(), i.mode());
    let perpendicular = axis.get_normalized_perpendicular();
    r.dynamic().draw_open_cone(top, axis, perpendicular, half_angle, length, color, shadow, mode);
    r.result(o);
}

fn caches(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let d = r.dynamic();
    for _ in 0..24 {
        let kind = i.i32();
        let m = i.matrix();
        let color = i.color();
        let edge = i.f32();
        let (shadow, mode) = (i.shadow(), i.mode());
        match kind {
            0 => {
                let (y, z) = (i.angle(), i.angle());
                d.draw_swing_cone_limits(m, y, z, edge, color, shadow, mode);
            }
            1 => {
                let (a, b, c, e) = (i.angle(), i.angle(), i.angle(), i.angle());
                let (min_y, max_y) = if b < a { (b, a) } else { (a, b) };
                let (min_z, max_z) = if e < c { (e, c) } else { (c, e) };
                d.draw_swing_pyramid_limits(m, min_y, max_y, min_z, max_z, edge, color, shadow, mode);
            }
            2 => {
                let axis = i.v3();
                let normal = axis.get_normalized_perpendicular();
                let min = i.angle();
                let mut delta = i.angle();
                if i.i32() == 0 {
                    delta = -delta;
                }
                if i.i32() == 0 {
                    delta *= 6.0;
                }
                let center = i.point();
                d.draw_pie(center, edge, normal, axis, min, min + delta, color, shadow, mode);
            }
            3 => {
                const VALUES: [f32; 6] = [0.0, -0.0, 0.5, 1.0, -1.0, f32::NAN];
                let [top, bottom, top_radius, bottom_radius] = i.u32s().map(|v| VALUES[v as usize]);
                d.draw_tapered_cylinder(m, top, bottom, top_radius, bottom_radius, color, shadow, mode);
            }
            _ => d.next_frame(),
        }
        r.result(o);
    }
}

fn frames(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let d = r.dynamic();
    let m = i.matrix();
    let axis = i.v3();
    let normal = axis.get_normalized_perpendicular();
    let center = i.point();
    let (red, on, solid) = (Color::RED, CastShadow::On, DrawMode::Solid);
    for _ in 0..32 {
        let (kind, key) = (i.i32(), i.i32());
        let a = if key == 0 { 0.5 } else { 1.0 };
        match kind {
            0 => d.draw_swing_cone_limits(m, a, 0.5, 1.0, red, on, solid),
            1 => d.draw_swing_pyramid_limits(m, -a, a, -0.5, 0.5, 1.0, red, on, solid),
            2 => d.draw_pie(center, 1.0, normal, axis, 0.0, a, red, on, solid),
            3 => d.draw_tapered_cylinder(m, a, -1.0, 0.5, 1.0, red, on, solid),
            _ => d.next_frame(),
        }
        r.result(o);
    }
}

fn geometry(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let d = r.dynamic();
    let (scale, offset) = (i.v3(), i.v3());
    let support = move |d: Vec3| {
        offset + scale * d + 4.0 * Vec3::new(d.get_y() * d.get_z(), d.get_z() * d.get_x(), d.get_x() * d.get_y())
    };
    let level = i.u32();
    let (_batch, bounds) = d.create_triangle_batch_for_convex(&support, level);
    r.log.lock().unwrap().aabox(&bounds);
    let geometry = d.create_triangle_geometry_for_convex(&support);
    let m = i.matrix();
    let color = i.color();
    let cull = [CullMode::CullBackFace, CullMode::CullFrontFace, CullMode::Off][i.u32() as usize];
    d.draw_geometry(m, color, &geometry, cull, i.shadow(), i.mode());
    let camera = i.v3();
    let world = i.aabox();
    let scale_sq = i.f32();
    let distance = geometry.get_lod(camera, &world, scale_sq).expect("four levels").distance;
    r.log.lock().unwrap().f32(distance);
    for x in [5.0, 10.0, 40.0, 41.0] {
        let point = AABox::new(Vec3::zero(), Vec3::zero());
        let lod = geometry.get_lod(Vec3::new(x, 0.0, 0.0), &point, 1.0).expect("four levels");
        r.log.lock().unwrap().f32(lod.distance);
    }
    r.result(o);
}

fn batches(i: &mut In, o: &mut Out) {
    let r = Recorder::fresh();
    let positions: Vec<Float3> = (0..i.i32()).map(|_| i.v3().store_float3()).collect();
    let triangles: Vec<IndexedTriangleNoMaterial> = (0..i.i32())
        .map(|_| {
            let [a, b, c] = i.u32s();
            IndexedTriangleNoMaterial::new(a, b, c)
        })
        .collect();
    r.dynamic().create_batch_from_indexed_triangles(&positions, &triangles);

    let (v1, v2) = (i.v3(), i.v3());
    let v3 = if i.i32() == 0 { v1 } else { i.v3() };
    let color = i.color();
    let (origin, direction) = (i.v3(), i.v3());
    let t = [Triangle::new(v1, v2, v3, color), Triangle::with_uv(v1, v2, v3, color, origin, direction)];
    r.create_triangle_batch(&t);
    r.result(o);
}

#[test]
fn debug_renderer() {
    let golden = Golden::load("debug.renderer");
    golden.check("initialize", |_, o| {
        let r = Recorder::default();
        r.dynamic().initialize();
        r.result(o);
    });
    golden.check("wire_box", wire_box);
    golden.check("lines", lines);
    golden.check("wire_sphere", wire_sphere);
    golden.check("shapes", shapes);
    golden.check("open_cone", open_cone);
    golden.check("caches", caches);
    golden.check("frames", frames);
    golden.check("geometry", geometry);
    golden.check("batches", batches);
}
