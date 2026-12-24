// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::perlin_noise3;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Scaled meshes.
#[derive(Default)]
pub struct ScaledMeshShapeTest;

impl Sample for ScaledMeshShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add_static = |shape: Shape, x| {
            let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
            let settings = BodyCreationSettings::new(shape, RVec3::new(x, 10.0, 0.0), rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)
        };

        // Create height samples
        const N: usize = 10;
        const CELL_SIZE: f32 = 2.0;
        const MAX_HEIGHT: f32 = 4.0;
        let mut heights = [[0.0; N + 1]; N + 1];
        for (x, row) in heights.iter_mut().enumerate() {
            for (z, height) in row.iter_mut().enumerate() {
                let noise = perlin_noise3(x as f32 / N as f32, 0.0, z as f32 / N as f32, 256, 256, 256);
                *height = MAX_HEIGHT * noise;
            }
        }
        for row in &mut heights {
            row[0] += 2.0;
            row[N] += 2.0;
        }
        for y in 1..N {
            heights[0][y] += 2.0;
            heights[N][y] += 2.0;
        }

        // Create regular grid of triangles
        let mut triangles = Vec::new();
        for x in 0..N {
            for z in 0..N {
                let center = N as f32 * CELL_SIZE / 2.0;
                let x1 = CELL_SIZE * x as f32 - center;
                let z1 = CELL_SIZE * z as f32 - center;
                let x2 = x1 + CELL_SIZE;
                let z2 = z1 + CELL_SIZE;

                let v1 = Vec3::new(x1, heights[x][z], z1);
                let v2 = Vec3::new(x2, heights[x + 1][z], z1);
                let v3 = Vec3::new(x1, heights[x][z + 1], z2);
                let v4 = Vec3::new(x2, heights[x + 1][z + 1], z2);

                triangles.push(Triangle::new(v1, v3, v4, 0, 0));
                triangles.push(Triangle::new(v1, v4, v2, 0, 0));
            }
        }
        let shape = MeshShapeSettings::new(&triangles, Vec::new()).create()?;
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
