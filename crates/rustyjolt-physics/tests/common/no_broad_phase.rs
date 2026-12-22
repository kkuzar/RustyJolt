// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_geometry::*;
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;

/// For a [`StepContext`] whose user makes no queries.
pub struct NoBroadPhase;

type Bplf<'a> = &'a dyn BroadPhaseLayerFilter;
type Olf<'a> = &'a dyn ObjectLayerFilter;

impl BroadPhaseQuery for NoBroadPhase {
    fn cast_ray(&self, _: &RayCast, _: &mut RayCastBodyCollector, _: Bplf, _: Olf) {}
    fn collide_aabox(&self, _: &AABox, _: &mut CollideShapeBodyCollector, _: Bplf, _: Olf) {}
    fn collide_sphere(&self, _: Vec3, _: f32, _: &mut CollideShapeBodyCollector, _: Bplf, _: Olf) {}
    fn collide_point(&self, _: Vec3, _: &mut CollideShapeBodyCollector, _: Bplf, _: Olf) {}
    fn collide_oriented_box(&self, _: &OrientedBox, _: &mut CollideShapeBodyCollector, _: Bplf, _: Olf) {}
    fn cast_aabox(&self, _: &AABoxCast, _: &mut CastShapeBodyCollector, _: Bplf, _: Olf) {}
    fn get_bounds(&self) -> AABox {
        AABox::default()
    }
}
