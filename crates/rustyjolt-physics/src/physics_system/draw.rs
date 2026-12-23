// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `PhysicsSystem::DrawBodies`, `DrawConstraints`, `DrawConstraintLimits` and `DrawConstraintReferenceFrame`.

use crate::*;
use rustyjolt_debug::DebugRenderer;

impl PhysicsSystem {
    /// Draws the bodies. All bodies are locked while the renderer and the filter run.
    pub fn draw_bodies(
        &self,
        settings: &BodyDrawSettings,
        renderer: &(dyn DebugRenderer + 'static),
        filter: Option<&dyn BodyDrawFilter>,
    ) {
        self.shared.bodies.draw(settings, &self.get_physics_settings(), renderer, filter);
    }

    /// Draws the constraints. Bodies and constraints are locked while the renderer runs.
    pub fn draw_constraints(&self, renderer: &(dyn DebugRenderer + 'static)) {
        self.for_each_constraint(|constraint, bodies| constraint.draw_constraint(renderer, bodies));
    }

    /// Draws the limits of the constraints.
    pub fn draw_constraint_limits(&self, renderer: &(dyn DebugRenderer + 'static)) {
        self.for_each_constraint(|constraint, bodies| constraint.draw_constraint_limits(renderer, bodies));
    }

    /// Draws the spaces of the constraints on their bodies.
    pub fn draw_constraint_reference_frame(&self, renderer: &(dyn DebugRenderer + 'static)) {
        self.for_each_constraint(|constraint, bodies| constraint.draw_constraint_reference_frame(renderer, bodies));
    }

    fn for_each_constraint(&self, mut f: impl FnMut(&dyn Constraint, Bodies)) {
        let bodies = self.shared.bodies.lock_all_bodies();
        let constraints = self.shared.constraints.lock_all();
        for index in 0..constraints.len() {
            f(&*constraints.lock(index), bodies.bodies());
        }
    }
}
