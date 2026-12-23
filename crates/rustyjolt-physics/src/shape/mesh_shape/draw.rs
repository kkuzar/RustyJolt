// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `MeshShape::Draw`.

use super::{FLAGS_MATERIAL_BITS, FLAGS_MATERIAL_MASK, MeshShape};
use crate::shape::draw::cull_mode;
use crate::*;
use rustyjolt_debug::{CastShadow, DebugRenderer, Geometry, GeometryRef, Triangle};
use rustyjolt_geometry::{AABox4, ChildrenToVisit, TreeVisitor, TriangleBlock};
use rustyjolt_math::{Color, Mat44, RMat44, UVec4, Vec3, Vec4};

/// Visits all nodes that are not empty.
fn all_nodes(bounds: &AABox4) -> ChildrenToVisit {
    let [min_x, min_y, min_z] = bounds.min;
    let [max_x, max_y, max_z] = bounds.max;
    let x_or_y = UVec4::or(Vec4::less(min_x, max_x), Vec4::less(min_y, max_y));
    ChildrenToVisit::from_hits(UVec4::or(x_or_y, Vec4::less(min_z, max_z)))
}

/// The triangles for the batch.
struct Collect<'a> {
    shape: &'a MeshShape,
    triangles: Vec<Triangle>,
    use_material_colors: bool,
    draw_triangle_groups: bool,
    color_index: usize,
}

impl TreeVisitor for Collect<'_> {
    fn should_abort(&self) -> bool {
        false
    }

    fn should_visit_node(&self, _: usize) -> bool {
        true
    }

    fn visit_nodes(&mut self, bounds: &AABox4, _: usize) -> ChildrenToVisit {
        all_nodes(bounds)
    }

    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, _: u32) {
        let one_color = if self.draw_triangle_groups || !self.use_material_colors || self.shape.materials.is_empty() {
            Some(if self.draw_triangle_groups {
                self.color_index += 1;
                Color::get_distinct_color(self.color_index - 1)
            } else if self.use_material_colors {
                default_physics_material().get_debug_color()
            } else {
                Color::WHITE
            })
        } else {
            None
        };
        block.for_each(num_triangles, |_, &[v0, v1, v2], flags| {
            let color = one_color
                .unwrap_or_else(|| self.shape.get_material_of_flags(flags & FLAGS_MATERIAL_MASK).get_debug_color());
            self.triangles.push(Triangle::new(v0, v1, v2, color));
            true
        });
    }
}

/// The edges of all triangles, the active ones as green arrows.
struct Outlines<'a> {
    renderer: &'a dyn DebugRenderer,
    transform: RMat44,
}

impl TreeVisitor for Outlines<'_> {
    fn should_abort(&self) -> bool {
        false
    }

    fn should_visit_node(&self, _: usize) -> bool {
        true
    }

    fn visit_nodes(&mut self, bounds: &AABox4, _: usize) -> ChildrenToVisit {
        all_nodes(bounds)
    }

    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, _: u32) {
        block.for_each(num_triangles, |_, vertices: &[Vec3; 3], flags| {
            for edge in 0..3 {
                let v1 = self.transform * vertices[edge];
                let v2 = self.transform * vertices[(edge + 1) % 3];
                if flags & (1 << (edge as u32 + FLAGS_MATERIAL_BITS)) != 0 {
                    self.renderer.draw_arrow(v1, v2, Color::GREEN, 0.01);
                } else {
                    self.renderer.draw_line(v1, v2, Color::GREY);
                }
            }
            true
        });
    }
}

impl MeshShape {
    pub(in crate::shape) fn draw(
        &self,
        renderer: &dyn DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
        settings: &ShapeDrawSettings,
    ) {
        // Made again when the coloring changes
        let key = (settings.switches.mesh_triangle_groups, settings.use_material_colors);
        let geometry: GeometryRef = self.draw_cache.get(renderer, key, || {
            let mut visitor = Collect {
                shape: self,
                triangles: Vec::new(),
                draw_triangle_groups: key.0,
                use_material_colors: key.1,
                color_index: 0,
            };
            self.walk_tree(&mut visitor);
            let batch = renderer.create_triangle_batch(&visitor.triangles);
            GeometryRef::new(Geometry::with_batch(batch, self.get_local_bounds()))
        });
        renderer.draw_geometry(
            center_of_mass_transform * Mat44::scale(scale),
            settings.color,
            &geometry,
            cull_mode(scale),
            CastShadow::On,
            settings.draw_mode(),
        );
        if settings.switches.mesh_triangle_outlines {
            self.walk_tree(&mut Outlines { renderer, transform: center_of_mass_transform.pre_scaled(scale) });
        }
    }
}
