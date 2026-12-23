// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext};
use rustyjolt_debug::{CastShadow, DrawMode};
use rustyjolt_geometry::{AABox, EPAPenetrationDepth, Sphere, TransformedConvexObject};
use rustyjolt_math::*;

/// Compares the penetration depth of EPA with the analytical one, for a box and a sphere.
#[derive(Default)]
pub struct EPATest;

impl Sample for EPATest {
    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let b = AABox::new(Vec3::new(1.0, 1.0, -2.0), Vec3::new(2.0, 2.0, 2.0));
        let sphere = Sphere::new(Vec3::new(4.0, 4.0, 0.0), 8.0_f32.sqrt() + 0.01);
        let rotation = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.25 * JPH_PI);
        let matrix = Mat44::rotation_translation(rotation, Vec3::new(1.0, 2.0, 3.0));
        let intersecting = collide_box_sphere(context, matrix, &b, &sphere);
        debug_assert!(intersecting);
    }
}

fn collide_box_sphere(context: &SampleContext, matrix: Mat44, b: &AABox, sphere: &Sphere) -> bool {
    let renderer = &*context.renderer;
    let marker = |position: Vec3, color| renderer.draw_marker(RVec3::from(position), color, 1.0);

    // Draw the box and sphere
    let (grey, on, solid) = (Color::GREY, CastShadow::On, DrawMode::Solid);
    renderer.draw_box_transformed(RMat44::from(matrix), b, grey, on, solid);
    renderer.draw_sphere(RVec3::from(matrix * sphere.get_center()), sphere.get_radius(), grey, on, solid);

    // Transform the box and sphere
    let transformed_box = TransformedConvexObject { transform: matrix, object: *b };
    let transformed_sphere = TransformedConvexObject { transform: matrix, object: *sphere };

    // Run the EPA algorithm
    let mut v1 = Vec3::axis_x();
    let result1 = EPAPenetrationDepth::default().get_penetration_depth(
        &transformed_box,
        &transformed_box,
        0.0,
        &transformed_sphere,
        &transformed_sphere,
        0.0,
        1.0e-2,
        f32::EPSILON,
        &mut v1,
    );

    // Draw iterative solution
    if let Some((pa1, pb1)) = result1 {
        marker(pa1, Color::RED);
        marker(pb1, Color::GREEN);
        let from = pb1 + Vec3::new(0.0, 1.0, 0.0);
        renderer.draw_arrow(RVec3::from(from), RVec3::from(from + v1), Color::YELLOW, 0.1);
    }

    // Calculate analytical solution
    let pa2 = b.get_closest_point(sphere.get_center());
    let v2 = sphere.get_center() - pa2;
    let intersect2 = v2.length_sq() <= square(sphere.get_radius());

    debug_assert_eq!(result1.is_some(), intersect2);
    if let Some((pa1, pb1)) = result1.filter(|_| intersect2) {
        let pb2 = sphere.get_center() - sphere.get_radius() * v2.normalized_or(Vec3::zero());

        // Transform analytical solution
        let v2 = matrix.multiply_3x3(v2);
        let (pa2, pb2) = (matrix * pa2, matrix * pb2);

        // Draw analytical solution
        marker(pa2, Color::ORANGE);
        marker(pb2, Color::YELLOW);

        // Check the angle between v1 and v2, and the contact points. C++ prints them too
        let angle = radians_to_degrees(acos(v1.dot(v2) / (v1.length() * v2.length())));
        debug_assert!(angle < 0.1);
        debug_assert!((pa2 - pa1).is_near_zero(square(8.0e-4)));
        debug_assert!((pb2 - pb1).is_near_zero(square(8.0e-4)));
    }
    result1.is_some()
}
