// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The `Draw...` functions of `SoftBodyMotionProperties`.

use super::SoftBodyMotionProperties;
use super::shared_settings::UpdateGroup;
use rustyjolt_debug::{CastShadow, DebugRenderer};
use rustyjolt_math::{Color, Mat44, RMat44, RVec3, Real};

/// How [`SoftBodyMotionProperties`] colors its constraints.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ESoftBodyConstraintColor {
    /// A color for each type of constraint.
    #[default]
    ConstraintType,
    /// A color for each group of constraints that are solved on one thread. The last group, which is not solved in
    /// parallel, is red.
    ConstraintGroup,
    /// As `ConstraintGroup`, darker for the constraints that are solved earlier.
    ConstraintOrder,
}

type Renderer = dyn DebugRenderer + 'static;

impl SoftBodyMotionProperties {
    /// A marker at each vertex, red for those that cannot move.
    pub fn draw_vertices(&self, renderer: &Renderer, com: RMat44) {
        for v in &self.vertices {
            let color = if v.inv_mass > 0.0 { Color::GREEN } else { Color::RED };
            renderer.draw_marker(com * v.position, color, 0.05);
        }
    }

    /// The velocity of each vertex.
    pub fn draw_vertex_velocities(&self, renderer: &Renderer, com: RMat44) {
        for v in &self.vertices {
            renderer.draw_arrow(com * v.position, com * (v.position + v.velocity), Color::YELLOW, 0.01);
        }
    }

    /// Calls `draw` for the constraints of one type, group by group, with their colors.
    fn draw_groups(
        &self,
        constraint_color: ESoftBodyConstraintColor,
        end_index: impl Fn(&UpdateGroup) -> u32,
        base_color: Color,
        mut draw: impl FnMut(usize, Color),
    ) {
        let groups = &self.settings.update_groups;
        let mut start = 0;
        for (i, group) in groups.iter().enumerate() {
            let end = end_index(group);
            let base_color = if constraint_color == ESoftBodyConstraintColor::ConstraintType {
                base_color
            } else {
                // Color 0 is always that of the last group
                Color::get_distinct_color(groups.len() - i - 1)
            };
            for idx in start..end {
                let color = if constraint_color == ESoftBodyConstraintColor::ConstraintOrder {
                    base_color * ((idx - start) as f32 / (end - start) as f32)
                } else {
                    base_color
                };
                draw(idx as usize, color);
            }
            start = end;
        }
    }

    /// The place of a vertex.
    fn place(&self, com: RMat44, vertex: u32) -> RVec3 {
        com * self.vertices[vertex as usize].position
    }

    /// The edge constraints.
    pub fn draw_edge_constraints(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.edge_end_index,
            Color::WHITE,
            |index, color| {
                let [a, b] = self.settings.edge_constraints[index].vertex;
                renderer.draw_line(self.place(com, a), self.place(com, b), color);
            },
        );
    }

    /// The rods.
    pub fn draw_rods(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.rod_stretch_shear_end_index,
            Color::WHITE,
            |index, color| {
                let [a, b] = self.settings.rod_stretch_shear_constraints[index].vertex;
                renderer.draw_line(self.place(com, a), self.place(com, b), color);
            },
        );
    }

    /// The angular velocity and the orientation of each rod.
    pub fn draw_rod_states(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.rod_stretch_shear_end_index,
            Color::ORANGE,
            |index, color| {
                let state = &self.rod_states[index];
                let rod = &self.settings.rod_stretch_shear_constraints[index];
                let [x0, x1] = rod.vertex.map(|v| self.place(com, v));
                let half: Real = 0.5;
                let mut center = com;
                center.set_translation((x0 + x1) * half);
                let from = center.get_translation();
                renderer.draw_arrow(from, from + state.angular_velocity, color, 0.01 * rod.length);
                renderer.draw_coordinate_system(center * Mat44::rotation(state.rotation), 0.3 * rod.length);
            },
        );
    }

    /// The constraints between two rods.
    pub fn draw_rod_bend_twist_constraints(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.rod_bend_twist_end_index,
            Color::GREEN,
            |index, color| {
                let [rod1, rod2] = self.settings.rod_bend_twist_constraints[index]
                    .rod
                    .map(|r| self.settings.rod_stretch_shear_constraints[r as usize].vertex);
                let [a, b] = rod1.map(|v| self.vertices[v as usize].position);
                let [c, d] = rod2.map(|v| self.vertices[v as usize].position);
                renderer.draw_line(com * (0.4 * a + 0.6 * b), com * (0.6 * c + 0.4 * d), color);
            },
        );
    }

    /// The dihedral bend constraints.
    pub fn draw_bend_constraints(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.dihedral_bend_end_index,
            Color::GREEN,
            |index, color| {
                let [x0, x1, x2, x3] =
                    self.settings.dihedral_bend_constraints[index].vertex.map(|v| self.place(com, v));
                let (half, tenth, rest, three): (Real, Real, Real, Real) = (0.5, 0.1, 0.9, 3.0);
                let c_edge = (x0 + x1) * half;
                let c0 = (x0 + x1 + x2) / three;
                let c1 = (x0 + x1 + x3) / three;
                renderer.draw_arrow(x0 * rest + x1 * tenth, x0 * tenth + x1 * rest, color, 0.01);
                renderer.draw_line(c_edge, c_edge * tenth + c0 * rest, color);
                renderer.draw_line(c_edge, c_edge * tenth + c1 * rest, color);
            },
        );
    }

    /// The volume constraints, as tetrahedra.
    pub fn draw_volume_constraints(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.volume_end_index,
            Color::YELLOW,
            |index, color| {
                let [x1, x2, x3, x4] = self.settings.volume_constraints[index].vertex.map(|v| self.place(com, v));
                for triangle in [[x1, x3, x2], [x2, x3, x4], [x1, x4, x3], [x1, x2, x4]] {
                    renderer.draw_triangle(triangle, color, CastShadow::On);
                }
            },
        );
    }

    /// The skinned positions and normals, with a line to the vertex.
    pub fn draw_skin_constraints(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.skinned_end_index,
            Color::ORANGE,
            |index, color| {
                let vertex = self.settings.skinned_constraints[index].vertex;
                let skin = &self.skin_state[vertex as usize];
                let from = self.skin_state_transform * skin.position;
                let to = self.skin_state_transform * (skin.position + 0.1 * skin.normal);
                renderer.draw_arrow(from, to, color, 0.01);
                renderer.draw_line(from, self.place(com, vertex), Color::BLUE);
            },
        );
    }

    /// The long range attachment constraints.
    pub fn draw_lra_constraints(&self, renderer: &Renderer, com: RMat44, color: ESoftBodyConstraintColor) {
        self.draw_groups(
            color,
            |g| g.lra_end_index,
            Color::GREY,
            |index, color| {
                let [a, b] = self.settings.lra_constraints[index].vertex;
                renderer.draw_line(self.place(com, a), self.place(com, b), color);
            },
        );
    }

    /// The bounds that the vertices are expected to reach in the step.
    pub fn draw_predicted_bounds(&self, renderer: &Renderer, com: RMat44) {
        renderer.draw_wire_box_transformed(com, &self.local_predicted_bounds, Color::RED);
    }
}
