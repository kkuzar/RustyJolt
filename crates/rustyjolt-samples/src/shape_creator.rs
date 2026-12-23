// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shapes that several samples use. C++: `Samples/Utils/ShapeCreator`.

use rustyjolt_geometry::IndexedTriangle;
use rustyjolt_math::{JPH_PI, Mat44, Vec3, cos, sin};
use rustyjolt_physics::{MeshShapeSettings, ShapeResult, ShapeSettings};

/// A torus around the y axis. C++ has 16 segments for both by default.
pub fn create_torus_mesh(torus_radius: f32, tube_radius: f32, torus_segments: u32, tube_segments: u32) -> ShapeResult {
    let num_vertices = torus_segments * tube_segments;
    let mut mesh = MeshShapeSettings::default();
    for torus_segment in 0..torus_segments {
        let angle = torus_segment as f32 * 2.0 * JPH_PI / torus_segments as f32;
        let rotation = Mat44::rotation_axis_angle(Vec3::axis_y(), angle);
        for tube_segment in 0..tube_segments {
            let tube_angle = tube_segment as f32 * 2.0 * JPH_PI / tube_segments as f32;
            let position = Vec3::new(torus_radius + tube_radius * sin(tube_angle), tube_radius * cos(tube_angle), 0.0);
            mesh.triangle_vertices.push((rotation * position).store_float3());

            let start = torus_segment * tube_segments + tube_segment;
            let vertex = |offset: u32| (start + offset) % num_vertices;
            let mut add = |a, b, c| mesh.indexed_triangles.push(IndexedTriangle::new(a, b, c, 0, 0));
            add(start, vertex(1), vertex(tube_segments));
            add(vertex(1), vertex(tube_segments + 1), vertex(tube_segments));
        }
    }
    mesh.create()
}
