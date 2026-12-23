// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the samples of only the broad phase have in common. C++: `BroadPhaseTest`.

use crate::layers::{self, Layers};
use crate::random::{Random, pow};
use crate::{Error, SampleContext};
use rustyjolt_debug::{CastShadow, DrawMode};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Mat44, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

const NUM_BODIES: u32 = 10000;

/// A body manager and a broad phase without a physics system.
pub struct BroadPhaseTest {
    pub broad_phase: BroadPhaseQuadTree,
    pub manager: BodyManager,
}

impl BroadPhaseTest {
    /// Creates bodies according to method outlined in "FAST SOFTWARE FOR BOX INTERSECTIONS by AFRA ZOMORODIAN" section
    /// "The balanced distribution"
    /// <http://pub.ist.ac.at/~edels/Papers/2002-J-01-FastBoxIntersection.pdf>
    pub fn new() -> Result<(Self, Vec<BodyID>), Error> {
        let manager = BodyManager::new(NUM_BODIES, 0, Arc::new(Layers));
        let broad_phase = BroadPhaseQuadTree::new(&manager);

        const ENVIRONMENT_SIZE: f32 = 512.0;
        let mut random = Random::new(0x1ee7_c0de);
        let n = NUM_BODIES as f32;
        let max_box_start = Vec3::replicate(ENVIRONMENT_SIZE * (1.0 - pow(n, -1.0 / 3.0)));
        let min_box_size = Vec3::replicate(1.0 / ENVIRONMENT_SIZE);
        let max_box_size = Vec3::replicate(ENVIRONMENT_SIZE * pow(n, -1.0 / 3.0)) - min_box_size;
        let mut ids = Vec::new();
        for _ in 0..NUM_BODIES {
            let mut zero_to_one = || random.range(0.0, 1.0);
            let mut random_vec3 = || Vec3::new(zero_to_one(), zero_to_one(), zero_to_one());
            let min = max_box_start * random_vec3() - Vec3::replicate(0.5 * ENVIRONMENT_SIZE);
            let max = min + min_box_size + max_box_size * random_vec3();
            let b = AABox::new(min, max);

            let layer = if random.bits().is_multiple_of(10) { layers::MOVING } else { layers::NON_MOVING };
            let shape = BoxShape::new(b.get_extent(), 0.0, None)?;
            #[allow(clippy::useless_conversion)]
            let position = RVec3::from(b.get_center());
            let settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, layer);
            let body = Body::new(&settings, &Layers)?;
            ids.push(manager.add_body(body).map_err(|_| "no free body")?);
        }
        Ok((Self { broad_phase, manager }, ids))
    }

    /// C++: `BodyManager::Draw` with its default settings, for these bodies.
    pub fn draw(&self, context: &SampleContext) {
        for id in self.manager.get_body_ids() {
            let Some(lock) = self.manager.body_lock_interface().read(id) else { continue };
            let body = lock.body();
            if body.is_in_broad_phase() {
                let color = Color::get_distinct_color(id.get_index() as usize);
                let transform = body.get_center_of_mass_transform() * Mat44::scale(Vec3::one());
                let bounds = body.get_shape().get_local_bounds();
                context.renderer.draw_box_transformed(transform, &bounds, color, CastShadow::On, DrawMode::Solid);
            }
        }
    }
}
