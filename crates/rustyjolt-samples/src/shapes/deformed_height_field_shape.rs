// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::exp;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers, perlin_noise3};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{JPH_PI, Quat, RMat44, RVec3, Vec3, cos, sin, square, std_min};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Size of the terrain
const SAMPLE_COUNT: usize = 128;

/// Size of a block in the terrain
const BLOCK_SIZE: u32 = 4;

/// Bits to mask out index within a block
const BLOCK_MASK: i32 = BLOCK_SIZE as i32 - 1;

/// Shows how to deform a height field shape after it has been created.
#[derive(Default)]
pub struct DeformedHeightFieldShapeTest {
    /// The list of original height samples, we keep this to avoid precision loss of repeatedly decompressing and
    /// recompressing height samples
    height_samples: Vec<f32>,
    height_field: Option<Arc<HeightFieldShape>>,
    height_field_id: BodyID,
    time: f32,
}

/// The center of the path at time `time`, this follows a path that resembles the Jolt logo
fn get_path_center(time: f32) -> Vec3 {
    const OFFSET: f32 = 5.0;
    const RADIUS_X: f32 = 60.0;
    const RADIUS_Y: f32 = 25.0;
    const FALL_OFF: f32 = 0.1;
    const ANGULAR_SPEED: f32 = 2.0;
    const DISPLACEMENT_SPEED: f32 = 10.0;
    let fall_off = exp(-FALL_OFF * time);
    let angle = ANGULAR_SPEED * time;
    let z = OFFSET + DISPLACEMENT_SPEED * time + RADIUS_Y * sin(angle) * fall_off;
    Vec3::new(RADIUS_X * cos(angle) * fall_off + 64.0, 0.0, z)
}

impl Sample for DeformedHeightFieldShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const CELL_SIZE: f32 = 1.0;
        const MAX_HEIGHT: f32 = 2.5;
        const SPHERE_RADIUS: f32 = 2.0;

        // Create height samples
        let position = |i: usize| i as f32 * 8.0 / SAMPLE_COUNT as f32;
        for y in 0..SAMPLE_COUNT {
            for x in 0..SAMPLE_COUNT {
                let noise = perlin_noise3(position(x), 0.0, position(y), 256, 256, 256);
                self.height_samples.push(MAX_HEIGHT * noise);
            }
        }

        // Determine scale and offset of the terrain
        let half = -0.5 * CELL_SIZE * SAMPLE_COUNT as f32;
        let offset = Vec3::new(half, 0.0, half);
        let scale = Vec3::new(CELL_SIZE, 1.0, CELL_SIZE);

        // Create height field
        let (samples, count) = (self.height_samples.clone(), SAMPLE_COUNT as u32);
        let mut settings = HeightFieldShapeSettings::new(samples, offset, scale, count, Vec::new(), Vec::new());
        settings.block_size = BLOCK_SIZE;
        settings.bits_per_sample = 8;
        settings.min_height_value = -15.0;
        let height_field = Arc::new(HeightFieldShape::from_settings(&settings)?);
        self.height_field = Some(height_field.clone());
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let settings = BodyCreationSettings::new(height_field, RVec3::zero(), rotation, motion, layer);
        self.height_field_id = context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // Spheres on top of the terrain
        let sphere_shape = Shape::from(SphereShape::new(SPHERE_RADIUS, None)?);
        let mut t = 0.2_f32;
        while t < 12.4 {
            // Get the center of the path
            let center = offset + get_path_center(t);

            // Cast a ray onto the terrain
            let start = RMat44::translation(RVec3::new(0.0, 10.0, 0.0) + center);
            let shape_cast = RShapeCast::new(&sphere_shape, Vec3::one(), start, Vec3::new(0.0, -20.0, 0.0));
            let mut collector = ClosestHitCollisionCollector::<_, CollisionCollectorTraitsCastShape>::default();
            context.system.get_narrow_phase_query().cast_shape(
                &shape_cast,
                &ShapeCastSettings::default(),
                RVec3::zero(),
                &mut collector,
                &(),
                &(),
                &(),
                ShapeFilterArg::default(),
            );
            if let Some(hit) = collector.hit
                && hit.base.body_id2 == self.height_field_id
            {
                // Create sphere on terrain
                let position = shape_cast.get_point_on_ray(hit.fraction);
                let shape = sphere_shape.clone();
                let bcs = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
                context.body_interface().create_and_add_body(&bcs, EActivation::DontActivate)?;
            }
            t += 0.1;
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        const PIT_RADIUS: f32 = 6.0;
        const PIT_HEIGHT: f32 = 1.0;
        const SPEED_SCALE: f32 = 2.0;
        let Some(height_field) = &self.height_field else { return };

        // Calculate center of pit
        let center = get_path_center(SPEED_SCALE * self.time);
        self.time += params.delta_time;

        // Calculate affected area
        let start = |c: f32| (((c - PIT_RADIUS).floor() as i32) & !BLOCK_MASK).max(0);
        let (start_x, start_y) = (start(center.get_x()), start(center.get_z()));
        let count = |c: f32, start: i32| {
            ((((c + PIT_RADIUS).ceil() as i32) + BLOCK_MASK) & !BLOCK_MASK).min(SAMPLE_COUNT as i32) - start
        };
        let (count_x, count_y) = (count(center.get_x(), start_x), count(center.get_z(), start_y));

        if count_x > 0 && count_y > 0 {
            // Remember COM before we change the height field
            let old_com = height_field.get_center_of_mass();

            // A function to calculate the delta height at a certain distance from the center of the pit
            const HALF_PI: f32 = 0.5 * JPH_PI;
            let pit_shape = |distance_x: f32, distance_y: f32| {
                let distance = (square(distance_x) + square(distance_y)).sqrt();
                cos(std_min(distance * HALF_PI / PIT_RADIUS, HALF_PI))
            };

            let mut affected_area = AABox::default();
            for y in 0..count_y {
                for x in 0..count_x {
                    // Update the height field
                    let delta = pit_shape(
                        start_x as f32 + x as f32 - center.get_x(),
                        start_y as f32 + y as f32 - center.get_z(),
                    ) * PIT_HEIGHT;
                    self.height_samples[(start_y + y) as usize * SAMPLE_COUNT + (start_x + x) as usize] -= delta;

                    // Keep track of affected area to wake up bodies
                    affected_area.encapsulate(height_field.get_position((start_x + x) as u32, (start_y + y) as u32));
                }
            }
            let first = start_y as usize * SAMPLE_COUNT + start_x as usize;
            let (x, y, size_x, size_y) = (start_x as u32, start_y as u32, count_x as u32, count_y as u32);
            let (heights, stride) = (&self.height_samples[first..], SAMPLE_COUNT as isize);
            height_field.set_heights(x, y, size_x, size_y, heights, stride, 0.996_195).unwrap();

            // Notify the shape that it has changed its bounding box
            let bodies = context.body_interface();
            bodies.notify_shape_changed(self.height_field_id, old_com, false, EActivation::DontActivate).unwrap();

            // Activate bodies in the affected area (a change in the height field doesn't wake up bodies)
            affected_area.expand_by(Vec3::replicate(0.1));
            let broadphase_layer_filter = context.system.get_default_broad_phase_layer_filter(layers::MOVING);
            let object_layer_filter = context.system.get_default_layer_filter(layers::MOVING);
            bodies.activate_bodies_in_aabox(&affected_area, &broadphase_layer_filter, &object_layer_filter);
        }
    }

    fn is_deterministic(&self) -> bool {
        // Test will never be deterministic since we're modifying the height field shape and not saving it
        false
    }
}
