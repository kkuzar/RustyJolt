// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::{Error, PreUpdateParams, Sample, SampleContext};
use rustyjolt_debug::{CastShadow, DebugRenderer, DrawMode};
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_physics::*;

/// Casts random rays with GJK against shapes and compares the result with the functions for these shapes.
#[derive(Default)]
pub struct RandomRayTest;

/// Tests the `cast_ray` function. C++ also counts the hits and the mismatches, and prints them.
fn test_ray(
    renderer: &dyn DebugRenderer,
    render_offset: RVec3,
    object: &impl Support,
    compare: impl Fn(Vec3, Vec3) -> f32,
) {
    let mut random = Random::new(12345);
    let mut gjk = GJKClosestPoint::default();

    // C++ casts 1000 rays in a debug build
    for _ in 0..10000 {
        let mut point = || Vec3::new(random.range(-2.0, 2.0), random.range(-2.0, 2.0), random.range(-2.0, 2.0));
        let (from, to) = (point(), point());
        let direction = to - from;

        // Use GJK to cast a ray
        let fraction1 = gjk.cast_ray(from, direction, 1.0e-4, object, 1.0 + f32::EPSILON).unwrap_or(f32::MAX);

        // Use the comparison function. It works with infinite rays, so a fraction > 1 means a miss
        let mut fraction2 = compare(from, direction);
        if fraction2 > 1.0 {
            fraction2 = f32::MAX;
        }

        // The offset is added first, as in C++
        let start = render_offset + from;
        let marker = |fraction: f32, color, size| {
            renderer.draw_marker(start + fraction * direction, color, size);
        };
        if (fraction1 - fraction2).abs() > 0.005 {
            let color = if fraction2 == f32::MAX {
                marker(fraction1, Color::RED, 0.1);
                Color::RED
            } else if fraction1 == f32::MAX {
                marker(fraction2, Color::BLUE, 0.1);
                Color::BLUE
            } else {
                marker(fraction1, Color::CYAN, 0.1);
                marker(fraction2, Color::GREEN, 0.1);
                Color::GREEN
            };
            renderer.draw_arrow(start, render_offset + to, color, 0.1);
        } else if fraction1 != f32::MAX {
            marker(fraction1, Color::YELLOW, 0.02);
        }
    }
}

/// Draws a shape, and tests its support function against `compare`.
fn test_shape(renderer: &dyn DebugRenderer, render_offset: RVec3, shape: &Shape, compare: impl Fn(Vec3, Vec3) -> f32) {
    let settings = ShapeDrawSettings {
        color: Color::YELLOW,
        use_material_colors: false,
        wireframe: false,
        switches: Default::default(),
    };
    shape.draw(renderer, RMat44::translation(render_offset), Vec3::one(), &settings);
    let mut buffer = SupportBuffer::default();
    let support = shape.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one());
    test_ray(renderer, render_offset, &support.expect("a convex shape"), compare);
}

fn ray_box(origin: Vec3, direction: Vec3, bounds: &AABox) -> f32 {
    std_max(ray_aabox(origin, &RayInvDirection::new(direction), bounds), 0.0)
}

impl Sample for RandomRayTest {
    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let renderer = &*context.renderer;
        let offset = |x: f32| RVec3::from(Vec3::new(x, 0.0, 0.0));
        let (yellow, on, solid) = (Color::YELLOW, CastShadow::On, DrawMode::Solid);

        // Errors of the shapes are errors of the program
        let result = (|| -> Result<(), Error> {
            // Sphere
            let sphere = Sphere::new(Vec3::new(0.1, 0.2, 0.3), 1.1);
            let center = offset(0.0) + sphere.get_center();
            renderer.draw_sphere(center, sphere.get_radius(), yellow, on, solid);
            test_ray(renderer, offset(0.0), &sphere, |origin, direction| {
                ray_sphere(origin, direction, sphere.get_center(), sphere.get_radius())
            });

            // Sphere shape
            let radius = 1.1;
            test_shape(renderer, offset(5.0), &SphereShape::new(radius, None)?.into(), |origin, direction| {
                ray_sphere(origin, direction, Vec3::zero(), radius)
            });

            // Box
            let bounds = AABox::new(Vec3::new(-0.9, -1.0, -1.1), Vec3::new(0.8, 0.9, 1.0));
            let translation = Mat44::translation(Vec3::from(offset(10.0)));
            renderer.draw_box(&bounds.transformed(translation), yellow, on, solid);
            test_ray(renderer, offset(10.0), &bounds, |origin, direction| ray_box(origin, direction, &bounds));

            // Box shape
            let half_extent = Vec3::new(0.9, 1.0, 1.1);
            let bounds = AABox::new(-half_extent, half_extent);
            let shape = BoxShape::new(half_extent, 0.0, None)?;
            test_shape(renderer, offset(15.0), &shape.into(), |origin, direction| ray_box(origin, direction, &bounds));

            // Capsule shape
            let (half_height, radius) = (1.1, 0.6);
            let shape = CapsuleShape::new(half_height, radius, None)?;
            test_shape(renderer, offset(20.0), &shape.into(), |origin, direction| {
                ray_capsule(origin, direction, half_height, radius)
            });

            // Cylinder shape
            let (half_height, radius) = (1.5, 0.6);
            let shape = CylinderShape::new(half_height, radius, 0.0, None)?;
            test_shape(renderer, offset(25.0), &shape.into(), |origin, direction| {
                ray_cylinder(origin, direction, half_height, radius)
            });

            // Triangle
            let [v1, v2, v3] = [Vec3::new(0.1, 0.9, 0.3), Vec3::new(-0.9, -0.5, 0.2), Vec3::new(0.7, -0.3, -0.1)];
            let render_offset = offset(30.0);
            let vertices = [render_offset + v1, render_offset + v2, render_offset + v3];
            renderer.draw_triangle(vertices, yellow, CastShadow::Off);
            test_ray(renderer, render_offset, &TriangleConvexSupport([v1, v2, v3]), |origin, direction| {
                ray_triangle(origin, direction, v1, v2, v3)
            });
            Ok(())
        })();
        debug_assert!(result.is_ok());
    }
}
