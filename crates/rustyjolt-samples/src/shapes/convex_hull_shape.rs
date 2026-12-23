// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Mat44, Quat, RVec3, Real, Vec3, cos, sin};
use rustyjolt_physics::*;

/// Convex hulls: simple ones, ones with many points, random ones and flat ones.
#[derive(Default)]
pub struct ConvexHullShapeTest;

impl Sample for ConvexHullShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let body = |points: Vec<Vec3>, max_convex_radius, x: f32, z| {
            let settings = ConvexHullShapeSettings::new(points, max_convex_radius, None);
            let position = RVec3::new(Real::from(x), 10.0, z);
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            BodyCreationSettings::with_shape_settings(
                std::sync::Arc::new(settings),
                position,
                Quat::identity(),
                motion,
                layer,
            )
        };
        let add_at = |points: Vec<Vec3>, x, z| {
            let settings = body(points, DEFAULT_CONVEX_RADIUS, x, z);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };
        let add = |points, x| add_at(points, x, 0.0);

        // Create tetrahedron
        let tetrahedron = [
            Vec3::new(-5.0, 0.0, -5.0),
            Vec3::new(0.0, 0.0, 5.0),
            Vec3::new(5.0, 0.0, -5.0),
            Vec3::new(0.0, -5.0, 0.0),
        ];
        add(tetrahedron.to_vec(), 0.0)?;

        // Create box
        let box_ = [
            Vec3::new(5.0, 5.0, 5.0),
            Vec3::new(-5.0, 5.0, 5.0),
            Vec3::new(5.0, -5.0, 5.0),
            Vec3::new(-5.0, -5.0, 5.0),
            Vec3::new(5.0, 5.0, -5.0),
            Vec3::new(-5.0, 5.0, -5.0),
            Vec3::new(5.0, -5.0, -5.0),
            Vec3::new(-5.0, -5.0, -5.0),
        ];
        add(box_.to_vec(), 20.0)?;

        // Add a sphere of many points
        let mut sphere = Vec::new();
        let mut theta = 0.0;
        while theta <= JPH_PI {
            let mut phi = 0.0;
            while phi <= 2.0 * JPH_PI {
                sphere.push(5.0 * Vec3::unit_spherical(theta, phi));
                phi += 2.0 * JPH_PI / 20.0;
            }
            theta += JPH_PI / 20.0;
        }
        add(sphere, 40.0)?;

        // Add a tapered cylinder of many points
        let mut tapered_cylinder = Vec::new();
        let mut theta = 0.0;
        while theta <= 2.0 * JPH_PI {
            tapered_cylinder.push(4.0 * Vec3::new(-0.1, sin(theta), cos(theta)));
            tapered_cylinder.push(4.5 * Vec3::new(0.1, sin(theta), cos(theta)));
            theta += JPH_PI / 128.0;
        }
        add(tapered_cylinder, 60.0)?;

        // Create convex hull with on one side nearly coplanar faces
        let coplanar = [
            Vec3::new(1.04298747, 4.68531752, 0.858853102),
            Vec3::new(-1.00753999, 4.63935566, -0.959064901),
            Vec3::new(-1.01861656, 4.72096348, 0.84612155),
            Vec3::new(-2.37996006, 1.26311386, -1.10994697),
            Vec3::new(0.21316497, 0.0198628306, -1.70677519),
            Vec3::new(-2.27295995, -0.899001241, -0.472913086),
            Vec3::new(-1.85078228, -1.2520479, 2.42339849),
            Vec3::new(1.91183412, -1.2520479, 2.42339849),
            Vec3::new(-2.75279832, 3.25019693, 1.67055058),
            Vec3::new(-0.0697868019, -2.78841114, -0.422013819),
            Vec3::new(2.26410985, -0.918261647, -0.49392271),
            Vec3::new(0.765828013, -2.82050991, 1.9110055),
            Vec3::new(2.33326006, 1.26643038, -1.18808103),
            Vec3::new(-0.591650009, 2.27845216, -1.87628603),
            Vec3::new(-2.22145009, 3.0435915, 0.234738767),
            Vec3::new(-1.00753999, 4.39097166, -1.27783847),
            Vec3::new(0.995577991, 4.39734173, -1.27900386),
            Vec3::new(0.995577991, 4.64572525, -0.960230291),
            Vec3::new(2.74527335, 3.06491613, 1.77647924),
            Vec3::new(-1.53122997, -2.18120861, 2.31516361),
        ];
        add(coplanar.to_vec(), 80.0)?;

        // Bodies with random convex shapes
        let mut random = Random::default();
        for i in 0..10 {
            // Create random points
            let points = (0..20).map(|_| random.range(0.1, 10.0) * Vec3::random(|| random.bits())).collect();
            add_at(points, -90.0 + i as f32 * 18.0, 20.0)?;
        }

        // Bodies with random convex polygons (this is not something you should be doing, but this tests the 2D convex hull
        // shape generation and allows you to test the probe against them)
        for i in 0..10 {
            // Create random points
            let points = (0..20).map(|_| {
                let mut v = random.range(0.1, 10.0) * Vec3::random(|| random.bits());
                v.set_z(0.0);
                v
            });

            // Convex hull needs to be created with convex radius of 0 because the shape has no volume, so we cannot move
            // the planes backwards to make space for the convex radius
            let mut settings = body(points.collect(), 0.0, -90.0 + i as f32 * 18.0, 40.0);

            // The polygon has no volume, so we need to provide a dummy mass and inertia for this shape
            settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
            settings.mass_properties_override.mass = 1.0;
            settings.mass_properties_override.inertia = Mat44::identity();
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
        Ok(())
    }
}
