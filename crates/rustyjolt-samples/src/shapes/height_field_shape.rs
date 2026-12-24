// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::assets::read_asset;
use crate::{CameraState, Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers, perlin_noise3};
use rustyjolt_math::{Color, JPH_PI, Quat, RVec3, Vec3, sse_min};
use rustyjolt_physics::*;
use std::sync::Arc;

const TERRAIN_TYPES: [&str; 7] = [
    "Procedural Terrain 2^N",
    "Procedural Terrain 2^N + 1",
    "Heightfield 1",
    "Flat 2^N",
    "Flat 2^N + 1",
    "No Collision 2^N",
    "No Collision 2^N + 1",
];

/// A height field with holes and materials, and a box on top of it.
pub struct HeightFieldShapeTest {
    terrain_type: usize,
    block_size: i32,
    bits_per_sample: i32,
    show_original_terrain: bool,
    /// Original (uncompressed) terrain
    terrain: Vec<f32>,
    terrain_size: u32,
    terrain_offset: Vec3,
    terrain_scale: Vec3,
    height_field: Option<Arc<HeightFieldShape>>,
    hit_pos: RVec3,
}

impl Default for HeightFieldShapeTest {
    fn default() -> Self {
        Self {
            terrain_type: 0,
            block_size: 2,
            bits_per_sample: 8,
            show_original_terrain: false,
            terrain: Vec::new(),
            terrain_size: 0,
            terrain_offset: Vec3::zero(),
            terrain_scale: Vec3::zero(),
            height_field: None,
            hit_pos: RVec3::zero(),
        }
    }
}

impl Sample for HeightFieldShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let mut materials: Vec<Option<PhysicsMaterialRef>> = Vec::new();
        let mut material_indices = Vec::new();
        let cell_size = if self.terrain_type == 2 { 0.5 } else { 1.0 };
        let (n, offset_y, scale_y) = match self.terrain_type {
            0 | 1 => {
                let n = if self.terrain_type == 0 { 128 } else { 129 };
                let max_height = 5.0;

                // Create height samples
                let terrain = &mut self.terrain;
                terrain.clear();
                for y in 0..n {
                    for x in 0..n {
                        let position = |i: usize| i as f32 * 8.0 / n as f32;
                        terrain.push(max_height * perlin_noise3(position(x), 0.0, position(y), 256, 256, 256));
                    }
                }

                // Make some holes
                terrain[2 * n + 2] = HeightFieldShape::NO_COLLISION_VALUE;
                for y in 4..33 {
                    for x in 4..33 {
                        terrain[y * n + x] = HeightFieldShape::NO_COLLISION_VALUE;
                    }
                }

                // Make material indices
                let mut max_material_index = 0;
                for y in 0..n - 1 {
                    for x in 0..n - 1 {
                        let position = Vec3::new(x as f32 * cell_size, 0.0, y as f32 * cell_size);
                        let center = Vec3::new(n as f32 * cell_size / 2.0, 0.0, n as f32 * cell_size / 2.0);
                        let material_index = ((position - center).length() / 10.0).round() as u8;
                        max_material_index = max_material_index.max(material_index);
                        material_indices.push(material_index);
                    }
                }

                // Mark the corners to validate that materials and heights match
                terrain[0] = 0.0;
                terrain[n - 1] = 10.0;
                terrain[(n - 1) * n] = 20.0;
                terrain[n * n - 1] = 30.0;
                material_indices[0] = 0;
                material_indices[n - 2] = 1;
                material_indices[(n - 2) * (n - 1)] = 2;
                material_indices[(n - 1) * (n - 1) - 1] = 3;

                // Create materials
                for i in 0..=max_material_index {
                    let debug_name = format!("Material {i}");
                    let debug_color = Color::get_distinct_color(i.into());
                    materials.push(Some(Arc::new(PhysicsMaterialSimple { debug_name, debug_color })));
                }

                // Determine scale and offset (deliberately apply extra offset and scale in Y direction)
                (n, -2.0, 1.5)
            }
            2 => {
                let n = 1024;

                // Get height samples
                let data = read_asset("heightfield1.bin")?;
                if data.len() != 4 * n * n {
                    return Err("Invalid file size".into());
                }
                self.terrain =
                    data.as_chunks::<4>().0.iter().map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
                (n, 0.0, 1.0)
            }
            terrain_type => {
                // C++ tests for type 4 in the branch of types 5 and 6, so both have 129 samples
                let n = if terrain_type == 3 { 128 } else { 129 };
                // Mark the entire terrain as single height or as no collision
                let height = if terrain_type < 5 { JPH_PI } else { HeightFieldShape::NO_COLLISION_VALUE };
                self.terrain = vec![height; n * n];
                (n, 0.0, 1.0)
            }
        };
        self.terrain_size = n as u32;
        self.terrain_offset = Vec3::new(-0.5 * cell_size * n as f32, offset_y, -0.5 * cell_size * n as f32);
        self.terrain_scale = Vec3::new(cell_size, scale_y, cell_size);

        // Create height field
        let (offset, scale, size) = (self.terrain_offset, self.terrain_scale, self.terrain_size);
        let mut settings =
            HeightFieldShapeSettings::new(self.terrain.clone(), offset, scale, size, material_indices, materials);
        settings.block_size = self.block_size as u32;
        settings.bits_per_sample = self.bits_per_sample as u32;
        let height_field = Arc::new(HeightFieldShape::from_settings(&settings)?);
        self.height_field = Some(height_field.clone());
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let settings = BodyCreationSettings::new(height_field, RVec3::zero(), rotation, motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // C++ compares the compressed shape with the samples here and stops on an error. It only checks the engine, which
        // the ported tests of the height field do.

        // Determine terrain height
        let ray = RRayCast { origin: RVec3::new(0.0, 1000.0, 0.0), direction: Vec3::new(0.0, -2000.0, 0.0) };
        let broad_phase_filter = SpecifiedBroadPhaseLayerFilter(layers::broad_phase_layers::NON_MOVING);
        let object_filter = SpecifiedObjectLayerFilter(layers::NON_MOVING);
        let query = context.system.get_narrow_phase_query();
        let result = query.cast_ray(&ray, 1.0 + f32::EPSILON, &broad_phase_filter, &object_filter, &());
        self.hit_pos = result.map_or(RVec3::zero(), |result| ray.get_point_on_ray(result.fraction));

        // Dynamic body
        let box_shape = BoxShape::new(Vec3::new(0.5, 1.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?;
        let position = self.hit_pos + Vec3::new(0.0, 10.0, 0.0);
        let settings = BodyCreationSettings::new(box_shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let Some(height_field) = &self.height_field else { return };
        let renderer = &*context.renderer;

        // Test the 'GetHeight' function and draw a marker on the surface
        let test_pos = Vec3::from(params.camera.pos) + 10.0 * params.camera.forward;
        if let Some((surface_pos, sub_shape_id)) = height_field.project_onto_surface(test_pos) {
            let surface_normal = height_field.get_surface_normal(sub_shape_id, surface_pos);
            renderer.draw_marker(RVec3::from(surface_pos), Color::WHITE, 1.0);
            let to = RVec3::from(surface_pos + surface_normal);
            renderer.draw_arrow(RVec3::from(surface_pos), to, Color::RED, 0.1);
        }

        // Draw the original uncompressed terrain
        if self.show_original_terrain {
            for y in 0..self.terrain_size {
                for x in 0..self.terrain_size {
                    // Get original height
                    let h = self.terrain[(y * self.terrain_size + x) as usize];
                    if h == HeightFieldShape::NO_COLLISION_VALUE {
                        continue;
                    }

                    // Get original position
                    let original = self.terrain_offset + self.terrain_scale * Vec3::new(x as f32, h, y as f32);

                    // Get compressed position
                    let compressed = height_field.get_position(x, y);

                    // Draw marker that is red when error is too big and green when not
                    const MAX_ERROR: f32 = 0.1;
                    let error = (original - compressed).length();
                    let c = (255.0 * sse_min(error / MAX_ERROR, 1.0)).round() as u8;
                    renderer.draw_marker(RVec3::from(original), Color::new(c, 255 - c, 0), 0.1);
                }
            }
        }
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        // Correct camera pos for hit position
        camera.pos += self.hit_pos;
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let terrain = Value::Choice { value: &mut self.terrain_type, names: &TERRAIN_TYPES };
        let block_size = Value::Int { value: &mut self.block_size, min: 2, max: 8 };
        let bits = Value::Int { value: &mut self.bits_per_sample, min: 1, max: 16 };
        let show = Value::Bool(&mut self.show_original_terrain);
        vec![
            Setting { name: "Select Terrain".into(), value: terrain, restart: true },
            Setting { name: "BlockSize".into(), value: block_size, restart: true },
            Setting { name: "Bits Per Sample".into(), value: bits, restart: true },
            Setting { name: "Show Original Terrain".into(), value: show, restart: false },
        ]
    }
}
