// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The values that `oracle/src/Jor.cpp` draws, read in the same order, and the calls that it makes with them.

use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_testkit::In;

pub fn color(i: &mut In) -> Color {
    let [r, g, b, a] = i.u32().to_le_bytes();
    Color { r, g, b, a }
}

pub fn v3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

pub fn point(i: &mut In) -> RVec3 {
    let [x, y, z] = i.f64s();
    RVec3::new(x as Real, y as Real, z as Real)
}

pub fn matrix(i: &mut In) -> RMat44 {
    let [x, y, z, w] = i.f32s();
    let scale = v3(i);
    RMat44::rotation_translation(Quat::new(x, y, z, w), point(i)).pre_scaled(scale)
}

fn vertex(i: &mut In) -> Vertex {
    Vertex {
        position: v3(i).store_float3(),
        normal: v3(i).store_float3(),
        uv: Float2::new(i.f32(), i.f32()),
        color: color(i),
    }
}

fn triangle_batch(i: &mut In, r: &dyn DebugRenderer) -> Batch {
    let triangles: Vec<_> = (0..i.i32()).map(|_| Triangle { v: [vertex(i), vertex(i), vertex(i)] }).collect();
    r.create_triangle_batch(&triangles)
}

fn indexed_batch(i: &mut In, r: &dyn DebugRenderer) -> Batch {
    let vertices: Vec<_> = (0..i.i32()).map(|_| vertex(i)).collect();
    let indices: Vec<_> = (0..i.i32()).map(|_| i.u32()).collect();
    r.create_indexed_batch(&vertices, &indices)
}

fn geometry(i: &mut In, batches: &[Batch]) -> GeometryRef {
    let (a, b) = (v3(i), v3(i));
    let mut geometry = Geometry::new(AABox::new(Vec3::min(a, b), Vec3::max(a, b)));
    let mut distance = 0.0;
    for _ in 0..i.i32() {
        let batch = batches[i.i32() as usize].clone();
        distance += i.f32();
        geometry.lods.push(Lod { batch, distance });
    }
    GeometryRef::new(geometry)
}

fn draw_geometry(i: &mut In, r: &dyn DebugRenderer, geometry: &GeometryRef) {
    let matrix = matrix(i);
    let color = color(i);
    let cull = [CullMode::CullBackFace, CullMode::CullFrontFace, CullMode::Off][i.i32() as usize];
    let shadow = [CastShadow::On, CastShadow::Off][i.i32() as usize];
    let mode = [DrawMode::Solid, DrawMode::Wireframe][i.i32() as usize];
    r.draw_geometry(matrix, color, geometry, cull, shadow, mode);
}

/// Random calls and frame ends.
pub fn scenario(i: &mut In, recorder: &DebugRendererRecorder) {
    let r: &dyn DebugRenderer = recorder;
    let mut batches = vec![indexed_batch(i, r)];
    let mut geometries = Vec::new();
    for _ in 0..i.i32() {
        match i.i32() {
            0 => {
                let (from, to) = (point(i), point(i));
                r.draw_line(from, to, color(i));
            }
            1 => {
                let vertices = [point(i), point(i), point(i)];
                let color = color(i);
                r.draw_triangle(vertices, color, [CastShadow::On, CastShadow::Off][i.i32() as usize]);
            }
            2 => {
                let position = point(i);
                let text: String = (0..i.i32()).map(|_| char::from(i.i32() as u8)).collect();
                let color = color(i);
                r.draw_text_3d(position, &text, color, i.f32());
            }
            3 => batches.push(triangle_batch(i, r)),
            4 => batches.push(indexed_batch(i, r)),
            5 => {
                geometries.push(geometry(i, &batches));
                draw_geometry(i, r, &geometries[geometries.len() - 1]);
            }
            6 => {
                if !geometries.is_empty() {
                    let g = i.i32() as usize;
                    draw_geometry(i, r, &geometries[g]);
                }
            }
            _ => recorder.end_frame(),
        }
    }
    recorder.end_frame();
}

/// The geometries of the `simple` function of the oracle.
pub fn simple_scenario(i: &mut In, r: &dyn DebugRenderer) {
    let batches = [indexed_batch(i, r), triangle_batch(i, r), indexed_batch(i, r)];
    for _ in 0..i.i32() {
        let geometry = geometry(i, &batches);
        draw_geometry(i, r, &geometry);
    }
}
