// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `Hair::Draw`

use crate::hair::{GradientSampler, Hair, HairSettings, RStrand};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, Float3, Mat44, Quat, RMat44, RVec3, Real, UVec4, Vec3, Vec4};
use std::ops::Range;

/// The color of the render strands. C++: `Hair::ERenderStrandColor`
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ERenderStrandColor {
    /// Another color for each render strand.
    PerRenderStrand,
    /// A color for each simulation strand.
    #[default]
    PerSimulatedStrand,
    /// The gravity factor, from green to red. So are the ones below.
    GravityFactor,
    /// The influence of the world transform.
    WorldTransformInfluence,
    /// The grid velocity factor.
    GridVelocityFactor,
    /// The pull to the modeled pose.
    GlobalPose,
    /// The pull to the skinned pose.
    SkinGlobalPose,
}

/// What [`Hair::draw`] draws. C++: `Hair::DrawSettings`
#[derive(Clone, Copy, Debug)]
pub struct HairDrawSettings {
    /// The first simulation strand to draw. Of the render strands, those that follow these strands are drawn.
    pub simulation_strand_begin: u32,
    /// The end of the range of simulation strands.
    pub simulation_strand_end: u32,
    /// Draw the simulated rods.
    pub draw_rods: bool,
    /// Draw the rods in their pose without the influence of gravity.
    pub draw_unloaded_rods: bool,
    /// Draw the velocity of each simulated vertex.
    pub draw_vertex_velocity: bool,
    /// Draw the angular velocity of each simulated vertex.
    pub draw_angular_velocity: bool,
    /// Draw the orientation of each simulated vertex.
    pub draw_orientations: bool,
    /// Draw the density of the grid in the neutral pose.
    pub draw_neutral_density: bool,
    /// Draw the current density of the grid.
    pub draw_grid_density: bool,
    /// Draw the velocity of each grid cell.
    pub draw_grid_velocity: bool,
    /// Draw the skinning points on the scalp.
    pub draw_skin_points: bool,
    /// Draw the render strands. This is slow.
    pub draw_render_strands: bool,
    /// Draw the initial gravity.
    pub draw_initial_gravity: bool,
    /// The color of the render strands.
    pub render_strand_color: ERenderStrandColor,
}

impl Default for HairDrawSettings {
    fn default() -> Self {
        Self {
            simulation_strand_begin: 0,
            simulation_strand_end: u32::MAX,
            draw_rods: true,
            draw_unloaded_rods: false,
            draw_vertex_velocity: false,
            draw_angular_velocity: false,
            draw_orientations: false,
            draw_neutral_density: false,
            draw_grid_density: false,
            draw_grid_velocity: false,
            draw_skin_points: false,
            draw_render_strands: false,
            draw_initial_gravity: true,
            render_strand_color: ERenderStrandColor::PerSimulatedStrand,
        }
    }
}

/// C++: `Color(uint32(Hash<uint32>()(value)) | 0xff000000)`
fn hash_color(value: u32) -> Color {
    let [r, g, b, _] = (hash_bytes(&value.to_le_bytes(), HASH_SEED) as u32).to_le_bytes();
    Color::new(r, g, b)
}

/// The cells of the grid in the order of C++, which swaps the sizes in x and z: with more cells in x than in z it reads
/// outside the grid. Those cells are left out here.
fn cells(settings: &HairSettings) -> impl Iterator<Item = (u32, u32, u32, usize)> {
    let size = settings.grid_size;
    let (x_size, y_size, z_size) = (size.get_x(), size.get_y(), size.get_z());
    let count = x_size as usize * y_size as usize * z_size as usize;
    (0..x_size)
        .flat_map(move |z| (0..y_size).flat_map(move |y| (0..z_size).map(move |x| (x, y, z))))
        .map(move |(x, y, z)| (x, y, z, (x + y * x_size + z * x_size * y_size) as usize))
        .filter(move |&(.., index)| index < count)
}

impl Hair {
    /// Draws the hair as [`read_back_gpu_state`](Self::read_back_gpu_state) left it. Draws nothing before that, and
    /// nothing of a state that was read back before the first update.
    pub fn draw(&self, settings: &HairDrawSettings, renderer: &(dyn DebugRenderer + 'static)) {
        let hair = &*self.groom.settings;
        let positions = self.get_positions();
        // The copies are empty before the first read-back. Before the first update the rotations are zero, on which C++
        // asserts
        if self.get_grid_velocity_and_density().len() != hair.neutral_density.len()
            || self.get_rotations().contains(&Quat::zero())
        {
            return;
        }
        let com = self.get_world_transform();
        let at = |p: Float3| com * Vec3::from(p);
        let size = hair.simulation_bounds.max - hair.simulation_bounds.min;
        let arrow_size = 0.01 * size.reduce_min();
        let range = settings.simulation_strand_begin..settings.simulation_strand_end;

        if settings.draw_render_strands {
            self.draw_render_strands(settings.render_strand_color, &range, com, renderer);
        }

        // The strands of the range, and their simulated vertices
        let strands = || (0..).zip(&hair.sim_strands).filter(|(i, _)| range.contains(i)).map(|(_, s)| s);
        let vertices = || strands().flat_map(|s| s.start_vtx as usize..s.end_vtx as usize);

        if settings.draw_rods {
            let mut color = Color::RED;
            for strand in strands() {
                let mut x0 = at(positions[strand.start_vtx as usize]);
                for v in strand.start_vtx + 1..strand.end_vtx {
                    let x1 = at(positions[v as usize]);
                    renderer.draw_line(x0, x1, color);
                    x0 = x1;
                }
                color = hash_color(color.get_u32());
            }
        }

        if settings.draw_unloaded_rods {
            let mut color = Color::YELLOW;
            for strand in strands() {
                let start = strand.start_vtx as usize;
                let mut x0 = at(positions[start]);
                let mut rotation = self.rotation * self.get_rotations()[start];
                for v in start + 1..strand.end_vtx as usize {
                    let x1 = x0 + rotation.rotate_axis_z() * hair.sim_vertices[v - 1].length;
                    renderer.draw_line(x0, x1, color);
                    rotation = (rotation * Quat::from(hair.sim_vertices[v].omega0)).normalized();
                    x0 = x1;
                }
                color = hash_color(color.get_u32());
            }
        }

        if settings.draw_vertex_velocity {
            for v in vertices() {
                let velocity = Vec3::from(self.get_velocities()[v].velocity);
                if velocity.length_sq() > 1.0e-6 {
                    let pos = Vec3::from(positions[v]);
                    renderer.draw_arrow(com * pos, com * (pos + velocity), Color::GREEN, arrow_size);
                }
            }
        }

        if settings.draw_angular_velocity {
            for v in vertices() {
                let angular_velocity = Vec3::from(self.get_velocities()[v].angular_velocity);
                if angular_velocity.length_sq() > 1.0e-6 {
                    let pos = Vec3::from(positions[v]);
                    let to = com * (pos + 0.1 * angular_velocity);
                    renderer.draw_arrow(com * pos, to, Color::ORANGE, arrow_size);
                }
            }
        }

        if settings.draw_orientations {
            for v in vertices() {
                let transform = Mat44::rotation_translation(self.get_rotations()[v], Vec3::from(positions[v]));
                renderer.draw_coordinate_system(com * transform, arrow_size);
            }
        }

        if settings.draw_neutral_density || settings.draw_grid_density || settings.draw_grid_velocity {
            renderer.draw_wire_box_transformed(com, &hair.simulation_bounds, Color::GREY);
        }
        let offset = hair.simulation_bounds.min;
        let grid = hair.grid_size.to_float();
        let scale = size / Vec3::new(grid.get_x(), grid.get_y(), grid.get_z());
        let marker_size = 0.5 * scale.reduce_min();
        let cell = |x, y, z| {
            let v = UVec4::new(x, y, z, 0).to_float();
            offset + Vec3::new(v.get_x(), v.get_y(), v.get_z()) * scale
        };

        if settings.draw_neutral_density {
            for (x, y, z, index) in cells(hair) {
                // C++ calls GetNeutralDensity, which asserts the ranges
                let density = hair.neutral_density[index];
                if density > 0.0 {
                    let color = Color::green_red_gradient(density * hair.density_scale);
                    renderer.draw_marker(com * cell(x, y, z), color, marker_size);
                }
            }
        }

        if settings.draw_grid_density || settings.draw_grid_velocity {
            for (x, y, z, index) in cells(hair) {
                let value = self.get_grid_velocity_and_density()[index];
                let (velocity, density) = (Vec3::new(value.x, value.y, value.z), value.w);
                if density > 0.0 {
                    let pos = com * cell(x, y, z);
                    if settings.draw_grid_density {
                        let color = Color::green_red_gradient(density * hair.density_scale);
                        renderer.draw_marker(pos, color, marker_size);
                    }
                    if settings.draw_grid_velocity && velocity.length_sq() > 1.0e-6 {
                        renderer.draw_arrow(pos, pos + com.multiply_3x3(velocity), Color::YELLOW, arrow_size);
                    }
                }
            }
        }

        let scalp = self.get_scalp_vertices();
        if settings.draw_skin_points && !scalp.is_empty() {
            for (_, sp) in (0..).zip(&hair.skin_points).filter(|(i, _)| range.contains(i)) {
                let [v0, v1, v2] = hair.scalp_triangles[sp.triangle_index as usize].idx.map(|i| at(scalp[i as usize]));
                renderer.draw_wire_triangle(v0, v1, v2, Color::YELLOW);

                let w = 1.0 - sp.u - sp.v;
                let point: RVec3 = v0 * Real::from(sp.u) + v1 * Real::from(sp.v) + v2 * Real::from(w);
                // To floats, which only double precision needs
                #[allow(clippy::useless_conversion)]
                let (a, b) = (Vec3::from(v1 - v0), Vec3::from(v2 - v0));
                let tangent = a.normalized();
                let normal = tangent.cross(b).normalized();
                let binormal = tangent.cross(normal);
                let rotation = Mat44::new(
                    Vec4::from_vec3(normal, 0.0),
                    Vec4::from_vec3(binormal, 0.0),
                    Vec4::from_vec3(tangent, 0.0),
                    Vec4::new(0.0, 0.0, 0.0, 1.0),
                );
                #[allow(clippy::useless_conversion)] // Only in single precision
                let mut basis = RMat44::from(rotation);
                basis.set_translation(point);
                renderer.draw_coordinate_system(basis, 0.01);
            }
        }

        if settings.draw_initial_gravity {
            let size = 0.05 * hair.initial_gravity.length();
            renderer.draw_arrow(com.get_translation(), com * hair.initial_gravity, Color::BLUE, size);
        }
    }

    fn draw_render_strands(
        &self,
        strand_color: ERenderStrandColor,
        range: &Range<u32>,
        com: RMat44,
        renderer: &(dyn DebugRenderer + 'static),
    ) {
        let hair = &*self.groom.settings;
        let positions = self.get_render_positions();

        let mut sim_vertex_to_strand = vec![0; hair.sim_vertices.len()];
        for (i, strand) in (0..).zip(&hair.sim_strands) {
            sim_vertex_to_strand[strand.start_vtx as usize..strand.end_vtx as usize].fill(i);
        }
        // `None` without an influence, where C++ reads outside the map
        let strand_of = |v: u32| {
            let vertex = hair.render_vertices[v as usize].influences[0].vertex_index;
            sim_vertex_to_strand.get(vertex as usize).copied()
        };
        let draw = |strand: &RStrand, color: &dyn Fn(u32) -> Color| {
            let mut x0 = com * Vec3::from(positions[strand.start_vtx as usize]);
            for v in strand.start_vtx + 1..strand.end_vtx {
                let x1 = com * Vec3::from(positions[v as usize]);
                renderer.draw_line(x0, x1, color(v));
                x0 = x1;
            }
        };

        let mut next = Color::GREEN;
        for strand in &hair.render_strands {
            let Some(strand_idx) = strand_of(strand.start_vtx).filter(|i| range.contains(i)) else {
                continue;
            };
            let material = || &hair.materials[hair.sim_strands[strand_idx as usize].material_index as usize];
            let gradient = match strand_color {
                ERenderStrandColor::PerRenderStrand => {
                    draw(strand, &|_| next);
                    next = hash_color(next.get_u32());
                    continue;
                }
                ERenderStrandColor::PerSimulatedStrand => {
                    let color = hash_color(strand_idx);
                    draw(strand, &|_| color);
                    continue;
                }
                ERenderStrandColor::GravityFactor => &material().gravity_factor,
                ERenderStrandColor::WorldTransformInfluence => &material().world_transform_influence,
                ERenderStrandColor::GridVelocityFactor => &material().grid_velocity_factor,
                ERenderStrandColor::GlobalPose => &material().global_pose,
                ERenderStrandColor::SkinGlobalPose => &material().skin_global_pose,
            };
            let sampler = GradientSampler::new(gradient);
            draw(strand, &|v| {
                // As C++, the fraction of the vertex that the end of the segment follows
                let vertex = hair.render_vertices[v as usize].influences[0].vertex_index;
                let fraction = hair.sim_vertices.get(vertex as usize).map_or(0.0, |v| v.strand_fraction);
                Color::green_red_gradient(sampler.sample(fraction))
            });
        }
    }
}
