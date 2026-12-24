// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What a [`CharacterVirtual`] draws while it moves.

use super::{CharacterConstraint, CharacterContact};
use crate::*;
use rustyjolt_debug::{DebugRenderer, DrawSwitches};
use rustyjolt_math::{Color, RVec3, Vec3};
use std::sync::Arc;

/// The renderer and the switches, which are static variables in C++.
#[derive(Default)]
pub(super) struct CharacterDrawing {
    renderer: Option<Arc<dyn DebugRenderer>>,
    switches: DrawSwitches,
    /// If `solve_constraints` draws. C++ passes it as an argument.
    pub(super) solver: bool,
}

impl CharacterVirtual {
    /// Sets where the character draws while it moves, and what. C++: `DebugRenderer::sInstance`, `sDrawConstraints`,
    /// `sDrawWalkStairs`, `sDrawStickToFloor` and `sDrawSupportingVolume`.
    pub fn set_debug_renderer(&mut self, renderer: Option<Arc<dyn DebugRenderer>>, switches: DrawSwitches) {
        self.drawing = CharacterDrawing { renderer, switches, solver: false };
    }

    /// The renderer when this is switched on.
    fn renderer(&self, is_on: impl Fn(&DrawSwitches) -> bool) -> Option<&dyn DebugRenderer> {
        self.drawing.renderer.as_deref().filter(|_| is_on(&self.drawing.switches))
    }

    /// The supporting volume before the movement.
    pub(super) fn draw_supporting_volume(&self) {
        if let Some(renderer) = self.renderer(|s| s.supporting_volume) {
            let volume = self.base.get_supporting_volume();
            let point = self.position - volume.get_constant() * volume.get_normal();
            renderer.draw_plane(point, volume.get_normal(), Color::BLUE, 1.0);
        }
    }

    /// The planes around the character. Returns if it draws.
    pub(super) fn draw_constraints(&self, contacts: &[CharacterContact], constraints: &[CharacterConstraint]) -> bool {
        let Some(renderer) = self.renderer(|s| s.character_constraints) else { return false };
        for c in constraints {
            // Draw contact point
            let contact = &contacts[c.contact];
            renderer.draw_marker(contact.position, Color::YELLOW, 0.05);
            let dist_to_plane = -c.plane.get_constant() * c.plane.get_normal();

            // Draw arrow towards surface that we're hitting
            renderer.draw_arrow(contact.position, contact.position - dist_to_plane, Color::YELLOW, 0.05);

            // Draw plane around the player position indicating the space that we can move
            let point = self.position + dist_to_plane;
            renderer.draw_plane(point, c.plane.get_normal(), Color::CYAN, 1.0);
            renderer.draw_arrow(point, point + contact.surface_normal, Color::RED, 0.05);
        }
        true
    }

    /// One iteration of the solver, beside the character.
    pub(super) fn draw_solver(
        &self,
        iteration: u32,
        constraint: &CharacterConstraint,
        other: Option<&CharacterConstraint>,
        velocity: Vec3,
        new_velocity: Vec3,
    ) {
        let Some(renderer) = self.renderer(|_| self.drawing.solver) else { return };

        // Calculate where to draw
        let offset = self.position + Vec3::new(0.0, 0.0, 2.5 * (iteration + 1) as f32);

        // Draw constraint planes
        renderer.draw_plane(offset, constraint.plane.get_normal(), Color::CYAN, 1.0);
        if let Some(other) = other {
            renderer.draw_plane(offset, other.plane.get_normal(), Color::BLUE, 1.0);
        }

        // Draw starting and resulting velocity
        renderer.draw_arrow(offset, offset + velocity, Color::GREEN, 0.05);
        renderer.draw_arrow(offset, offset + new_velocity, Color::RED, 0.05);
    }

    /// A sweep of the stair walk.
    pub(super) fn draw_stairs_sweep(&self, from: RVec3, to: RVec3, color: Color) {
        if let Some(renderer) = self.renderer(|s| s.walk_stairs) {
            renderer.draw_arrow(from, to, color, 0.01);
        }
    }

    /// The sweep down of the stair walk with the floor that it found, red when that is too steep.
    pub(super) fn draw_stairs_down(&self, from: RVec3, to: RVec3, contact: &CharacterContact, color: Color) {
        if let Some(renderer) = self.renderer(|s| s.walk_stairs) {
            let color = if self.is_slope_too_steep(contact.surface_normal) { Color::RED } else { color };
            renderer.draw_arrow(from, to, color, 0.01);
            renderer.draw_arrow(contact.position, contact.position + contact.surface_normal, color, 0.01);
            self.draw_shape(renderer, to, color);
        }
    }

    /// The sweep down to the floor.
    pub(super) fn draw_stick_to_floor(&self, to: RVec3) {
        if let Some(renderer) = self.renderer(|s| s.stick_to_floor) {
            renderer.draw_arrow(self.position, to, Color::ORANGE, 0.01);
            self.draw_shape(renderer, to, Color::ORANGE);
        }
    }

    /// The shape as wireframe at another position.
    fn draw_shape(&self, renderer: &dyn DebugRenderer, position: RVec3, color: Color) {
        let shape = &self.base.shape;
        let transform = self.get_center_of_mass_transform_at(position, self.rotation, shape);
        let switches = self.drawing.switches;
        let settings = ShapeDrawSettings { color, use_material_colors: false, wireframe: true, switches };
        shape.draw(renderer, transform, Vec3::one(), &settings);
    }
}
