// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::perlin_noise3;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Scaled height fields.
#[derive(Default)]
pub struct ScaledHeightFieldShapeTest;

impl Sample for ScaledHeightFieldShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add_static = |shape: Shape, x| {
            let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
            let settings = BodyCreationSettings::new(shape, RVec3::new(x, 10.0, 0.0), rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)
        };

        // Create height samples
        const N: usize = 64;
        const CELL_SIZE: f32 = 0.25;
        const MAX_HEIGHT: f32 = 4.0;
        let position = |i: usize| i as f32 * 2.0 / N as f32;
        let mut heights: Vec<f32> = (0..N * N)
            .map(|i| MAX_HEIGHT * perlin_noise3(position(i % N), 0.0, position(i / N), 256, 256, 256))
            .collect();
        for x in 0..N {
            heights[x] += 2.0;
            heights[x + N * (N - 1)] += 2.0;
        }
        for y in 1..N - 1 {
            heights[N * y] += 2.0;
            heights[N - 1 + N * y] += 2.0;
        }

        let offset = Vec3::new(-0.5 * CELL_SIZE * N as f32, 0.0, -0.5 * CELL_SIZE * N as f32);
        let scale = Vec3::new(CELL_SIZE, 1.0, CELL_SIZE);
        let shape = HeightFieldShapeSettings::new(heights, offset, scale, N as u32, Vec::new(), Vec::new()).create()?;
        add_static(shape.clone(), -60.0)?;
        for (scale, x) in [
            (Vec3::replicate(0.5), -40.0),
            (Vec3::replicate(1.5), -20.0),
            (Vec3::new(0.5, 1.0, 1.5), 0.0),
            (Vec3::new(-0.5, 1.0, -1.5), 20.0),
            (Vec3::new(-0.5, 1.0, 1.5), 40.0),
            (Vec3::new(0.5, -1.0, 1.5), 60.0),
        ] {
            add_static(ScaledShape::new(shape.clone(), scale)?.into(), x)?;
        }

        let sphere_shape = Shape::from(SphereShape::new(0.2, None)?);
        let box_shape = Shape::from(BoxShape::new(Vec3::new(0.2, 0.2, 0.4), 0.01, None)?);
        for i in 0..7 {
            for j in 0..5 {
                let shape = if (j & 1) != 0 { &box_shape } else { &sphere_shape };
                let (x, y) = (-60.0 + 20.0 * i as f32, 10.0 + MAX_HEIGHT + 0.5 * j as f32);
                let position = RVec3::new(Real::from(x), Real::from(y), 0.0);
                let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(shape.clone(), position, rotation, motion, layer);
                context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
            }
        }
        Ok(())
    }
}
