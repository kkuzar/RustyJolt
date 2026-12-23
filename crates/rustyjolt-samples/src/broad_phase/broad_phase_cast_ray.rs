// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::broad_phase_test::BroadPhaseTest;
use crate::random::Random;
use crate::{Error, PreUpdateParams, Sample, SampleContext};
use rustyjolt_math::{Color, RVec3, Vec3};
use rustyjolt_physics::*;

/// Casts a ray through the boxes of the broad phase.
#[derive(Default)]
pub struct BroadPhaseCastRayTest(Option<BroadPhaseTest>);

/// The ray of the two samples of the broad phase.
pub fn ray() -> RayCast {
    let mut random = Random::default();
    let from = 1000.0 * Vec3::random(|| random.bits());
    RayCast { origin: from, direction: -2.0 * from }
}

/// Casts the ray, for all hits.
pub fn cast(broad_phase: &BroadPhaseQuadTree, ray: &RayCast) -> Vec<BroadPhaseCastResult> {
    let mut collector = AllHitCollisionCollector::<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>::default();
    broad_phase.cast_ray(ray, &mut collector, &(), &());
    collector.hits
}

/// Draws the hits of a ray.
#[allow(clippy::useless_conversion)]
pub fn draw_hits(context: &SampleContext, ray: &RayCast, hits: &[BroadPhaseCastResult]) {
    for hit in hits {
        context.renderer.draw_marker(RVec3::from(ray.get_point_on_ray(hit.fraction)), Color::GREEN, 10.0);
    }
}

/// Draws the ray.
#[allow(clippy::useless_conversion)]
pub fn draw_ray(context: &SampleContext, ray: &RayCast) {
    let (from, to) = (RVec3::from(ray.origin), RVec3::from(ray.origin + ray.direction));
    context.renderer.draw_line(from, to, Color::RED);
}

impl Sample for BroadPhaseCastRayTest {
    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        // Create random boxes
        let (base, mut bodies_to_add) = BroadPhaseTest::new()?;

        // Add all bodies to the broadphase
        let failed = |_| "out of nodes";
        let add_state = base.broad_phase.add_bodies_prepare(&mut bodies_to_add).map_err(failed)?;
        base.broad_phase.add_bodies_finalize(&mut bodies_to_add, add_state).map_err(failed)?;

        // Optimize the broadphase
        base.broad_phase.optimize().map_err(failed)?;
        self.0 = Some(base);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let Some(base) = &self.0 else { return };

        // Raycast before update
        let ray = ray();
        let hits = cast(&base.broad_phase, &ray);

        // Draw results
        draw_hits(context, &ray, &hits);
        draw_ray(context, &ray);
    }

    fn post_physics_update(&mut self, context: &mut SampleContext, _delta_time: f32) {
        if let Some(base) = &self.0 {
            base.draw(context);
        }
    }
}
