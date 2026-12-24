// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `HeightFieldShape::Draw`.

use super::HeightFieldShape;
use super::walk::{HeightFieldVisitor, Walk};
use crate::shape::draw::cull_mode;
use crate::*;
use rustyjolt_debug::{CastShadow, DebugRenderer, Geometry, GeometryRef, Triangle, Vertex};
use rustyjolt_geometry::{AABox4, ChildrenToVisit};
use rustyjolt_math::{Color, Float2, RMat44, Vec3, Vec4};
use std::sync::Arc;

/// The edges of all triangles, the active ones as green arrows.
struct Outlines<'a> {
    shape: &'a HeightFieldShape,
    renderer: &'a dyn DebugRenderer,
    transform: RMat44,
}

impl HeightFieldVisitor for Outlines<'_> {
    fn should_abort(&self) -> bool {
        false
    }

    fn visit_ranges(&mut self, bounds: &AABox4, _: usize) -> ChildrenToVisit {
        ChildrenToVisit::from_hits(Vec4::less_or_equal(bounds.min[1], bounds.max[1]))
    }

    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        let active_edges = self.shape.edge_flags(x, y, triangle);
        let vertices = [v0, v1, v2];
        for edge in 0..3 {
            let v1 = self.transform * vertices[edge];
            let v2 = self.transform * vertices[(edge + 1) % 3];
            if active_edges & (1 << edge) != 0 {
                self.renderer.draw_arrow(v1, v2, Color::GREEN, 0.01);
            } else {
                self.renderer.draw_line(v1, v2, Color::GREY);
            }
        }
    }
}

impl HeightFieldShape {
    pub(in crate::shape) fn draw(
        &self,
        renderer: &dyn DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
        settings: &ShapeDrawSettings,
    ) {
        // Nothing to draw without collision
        if self.data.is_empty() {
            return;
        }
        let key = settings.use_material_colors;
        let geometries = self.draw_cache.get(renderer, key, || self.make_geometries(renderer, key));
        // As in C++ a field without any triangle is made again each time
        if geometries.is_empty() {
            self.draw_cache.clear();
        }
        let transform = center_of_mass_transform.pre_scaled(scale);
        for geometry in geometries.iter() {
            renderer.draw_geometry(
                transform,
                settings.color,
                geometry,
                cull_mode(scale),
                CastShadow::On,
                settings.draw_mode(),
            );
        }
        if settings.switches.height_field_triangle_outlines {
            Walk::default().run(self, &mut Outlines { shape: self, renderer, transform });
        }
    }

    /// One geometry for each block of at most 64 x 64 squares, so that a renderer can cull them.
    fn make_geometries(&self, renderer: &dyn DebugRenderer, use_material_colors: bool) -> Arc<[GeometryRef]> {
        let count = self.sample_count;
        let block_size = count.min(64);
        let mut geometries = Vec::new();
        for by in (0..count).step_by(block_size as usize) {
            for bx in (0..count).step_by(block_size as usize) {
                let mut triangles = Vec::new();
                for y in by..(by + block_size).min(count - 1) {
                    for x in bx..(bx + block_size).min(count - 1) {
                        self.square(x, y, use_material_colors, &mut triangles);
                    }
                }
                if !triangles.is_empty() {
                    let bounds = Triangle::calculate_bounds(&triangles);
                    let batch = renderer.create_triangle_batch(&triangles);
                    geometries.push(GeometryRef::new(Geometry::with_batch(batch, bounds)));
                }
            }
        }
        geometries.into()
    }

    /// The triangles of the square at `x`, `y` that collide.
    fn square(&self, x: u32, y: u32, use_material_colors: bool, triangles: &mut Vec<Triangle>) {
        if self.is_no_collision(x, y) || self.is_no_collision(x + 1, y + 1) {
            return;
        }
        let x1y1 = self.get_position(x, y);
        let x2y2 = self.get_position(x + 1, y + 1);
        let color = if use_material_colors { self.get_material_at(x, y).get_debug_color() } else { Color::WHITE };
        let mut push = |positions: [Vec3; 3], normal: Vec3| {
            let normal = normal.store_float3();
            let v = positions.map(|p| Vertex { position: p.store_float3(), normal, uv: Float2::default(), color });
            triangles.push(Triangle { v });
        };
        if !self.is_no_collision(x, y + 1) {
            let x1y2 = self.get_position(x, y + 1);
            push([x1y1, x1y2, x2y2], (x2y2 - x1y2).cross(x1y1 - x1y2).normalized());
        }
        if !self.is_no_collision(x + 1, y) {
            let x2y1 = self.get_position(x + 1, y);
            push([x1y1, x2y2, x2y1], (x1y1 - x2y1).cross(x2y2 - x2y1).normalized());
        }
    }
}
