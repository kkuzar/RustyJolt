// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The drawing of the submerged volumes. C++: `Shape::sDrawSubmergedVolumes` with `DebugRenderer::sInstance`.

use rustyjolt_debug::{CastShadow, DebugRenderer};
use rustyjolt_math::{Color, RVec3, Vec3};
use std::cell::RefCell;
use std::sync::Arc;

type Target = (Arc<dyn DebugRenderer>, RVec3);

thread_local! {
    static TARGET: RefCell<Option<Target>> = const { RefCell::new(None) };
}

/// Sets the old target again, also after a panic.
struct Restore(Option<Target>);

impl Drop for Restore {
    fn drop(&mut self) {
        TARGET.set(self.0.take());
    }
}

/// While `f` runs, the volume calculations and the buoyancy impulses **of this thread** draw what is under the water: the
/// cut through each shape, the centers of buoyancy and the volumes. `base_offset` is added to the points of a direct call
/// to [`Shape::get_submerged_volume`](crate::Shape::get_submerged_volume); a body uses its center of mass. For the
/// bodies of a system on all threads see [`set_debug_renderer`](crate::PhysicsSystem::set_debug_renderer).
///
/// C++: `Shape::sDrawSubmergedVolumes`, which is a switch for the whole program.
pub fn draw_submerged_volumes<R>(renderer: Arc<dyn DebugRenderer>, base_offset: RVec3, f: impl FnOnce() -> R) -> R {
    let _restore = Restore(TARGET.replace(Some((renderer, base_offset))));
    f()
}

/// Runs `draw` with the renderer and the base offset, if the drawing is on.
pub(crate) fn submerged(draw: impl FnOnce(&(dyn DebugRenderer + 'static), RVec3)) {
    // Without the borrow a renderer can calculate a volume itself
    if let Some((renderer, base_offset)) = TARGET.with_borrow(Clone::clone) {
        draw(&*renderer, base_offset);
    }
}

/// Runs `f` of a body: the renderer of its system, else the one of this thread, draws at its center of mass. As C++,
/// which gives the center of mass to `GetSubmergedVolume` as the base offset.
pub(crate) fn submerged_of_body<R>(
    system: Option<Arc<dyn DebugRenderer>>,
    center_of_mass: RVec3,
    f: impl FnOnce() -> R,
) -> R {
    let renderer = system.or_else(|| TARGET.with_borrow(|target| target.as_ref().map(|t| t.0.clone())));
    match renderer {
        Some(renderer) => draw_submerged_volumes(renderer, center_of_mass, f),
        None => f(),
    }
}

/// The cut of the surface through a tetrahedron, as one or two triangles.
pub(crate) fn submerged_cut(triangles: &[[Vec3; 3]]) {
    submerged(|renderer, base_offset| {
        for triangle in triangles {
            renderer.draw_triangle(triangle.map(|v| base_offset + v), Color::GREEN, CastShadow::Off);
        }
        for triangle in triangles {
            let [v1, v2, v3] = triangle.map(|v| base_offset + v);
            renderer.draw_wire_triangle(v1, v2, v3, Color::WHITE);
        }
    });
}

/// The center of buoyancy of a shape.
pub(crate) fn submerged_center(center: Vec3) {
    submerged(|renderer, base_offset| renderer.draw_wire_sphere(base_offset + center, 0.05, Color::RED, 1));
}
