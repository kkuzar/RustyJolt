// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Quat, RVec3, Vec3, cos, degrees_to_radians};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Boxes that slide over ramps and must not hit the edges inside them.
#[derive(Default)]
pub struct ActiveEdgesTest;

impl Sample for ActiveEdgesTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const WIDTH: f32 = 5.0;
        const LENGTH: f32 = 10.0;

        // Settings for a frictionless box
        let box_shape = BoxShape::new(Vec3::new(1.0, 1.0, 1.0), DEFAULT_CONVEX_RADIUS, None)?;
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut box_settings = BodyCreationSettings::new(box_shape, RVec3::zero(), Quat::identity(), motion, layer);
        box_settings.friction = 0.0;
        box_settings.linear_damping = 0.0;
        box_settings.allow_sleeping = false;

        // Create various triangle strips
        let mut triangles = Vec::new();
        let mut triangle = |v1, v2, v3| triangles.push(Triangle::new(v1, v2, v3, 0, 0));
        for angle in -90..=90_i32 {
            // Under which normal we want to place the block
            let desired_normal =
                if angle < 0 { Vec3::new(0.0, 1.0, -1.0).normalized() } else { Vec3::new(0.0, 1.0, 0.0) };
            let mut best_dot = -f32::MAX;

            // Place segments
            let x = WIDTH * angle as f32;
            let mut v1 = Vec3::new(x, 0.0, -0.5 * LENGTH);
            let mut v2 = Vec3::new(x + WIDTH, 0.0, -0.5 * LENGTH);
            let (mut total_angle, mut segment) = (0_i32, 0);
            while total_angle.abs() <= 90 && segment < 90 {
                // Determine positions of end of this segment
                let total_angle_rad = degrees_to_radians(total_angle as f32);
                let rotation = Quat::rotation(Vec3::axis_x(), total_angle_rad);
                let delta = LENGTH * rotation.rotate_axis_z();
                let v3 = v1 + delta;
                let v4 = v2 + delta;

                // Check if this segment is the best segment to place the dynamic block on
                let normal = (v3 - v1).cross(v2 - v1).normalized();
                let dot = normal.dot(desired_normal);
                if dot > best_dot {
                    best_dot = dot;
                    box_settings.position = RVec3::from((v1 + v2 + v3 + v4) / 4.0 + normal);
                    box_settings.rotation = rotation;
                }

                // Add segment
                triangle(v1, v3, v4);
                triangle(v1, v4, v2);

                // Add segment mirrored in Z axis
                if segment != 0 {
                    let flip = Vec3::new(1.0, 1.0, -1.0);
                    triangle(flip * v1, flip * v4, flip * v3);
                    triangle(flip * v1, flip * v2, flip * v4);
                }

                // The end of the segment will be the start for the next iteration
                v1 = v3;
                v2 = v4;
                total_angle += angle;
                segment += 1;
            }

            // Place box on best segment
            let id = context.body_interface().create_and_add_body(&box_settings, EActivation::Activate)?;

            // For convex segments give the block a push
            if angle >= 0 {
                context.body_interface().set_linear_velocity(id, Vec3::new(0.0, 0.0, 2.0));
            }
        }

        // Mesh shape
        let mut mesh_settings = MeshShapeSettings::new(&triangles, Vec::new());
        mesh_settings.active_edge_cos_threshold_angle = cos(degrees_to_radians(50.0));

        // Mesh
        let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
        let mut settings = BodyCreationSettings::with_shape_settings(
            Arc::new(mesh_settings),
            RVec3::zero(),
            Quat::identity(),
            motion,
            layer,
        );
        // Instead of setting active_edge_cos_threshold_angle you can also set: enhanced_internal_edge_removal = true
        settings.friction = 0.0;
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;
        Ok(())
    }
}
