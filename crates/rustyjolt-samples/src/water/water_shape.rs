// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Applies buoyancy to all kinds of shapes.
#[derive(Default)]
pub struct WaterShapeTest;

impl Sample for WaterShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;

        let bodies = context.body_interface();
        let add = |shape: Shape, x: Real| {
            let (position, rotation) = (RVec3::new(x, 20.0, 0.0), Quat::identity());
            let settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
            bodies.create_and_add_body(&settings, EActivation::Activate)
        };
        let half_extent = Vec3::new(1.0, 2.0, 2.5);
        let new_box = |half_extent| BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None);
        let sphere = |radius| SphereShape::new(radius, None);

        // Create scaled box
        add(ScaledShape::new(new_box(half_extent)?.into(), Vec3::new(0.5, 0.6, -0.7))?.into(), -10.0)?;

        // Create box
        add(new_box(half_extent)?.into(), -7.0)?;

        // Create sphere
        add(sphere(2.0)?.into(), -3.0)?;

        // Create static compound
        let mut static_compound = StaticCompoundShapeSettings::default();
        static_compound.base.add_shape(Vec3::new(2.0, 0.0, 0.0), Quat::identity(), Shape::from(sphere(2.0)?), 0);
        static_compound.base.add_shape(Vec3::new(-1.0, 0.0, 0.0), Quat::identity(), Shape::from(sphere(1.0)?), 0);
        add(static_compound.create()?, 3.0)?;

        // Create tetrahedron
        let tetrahedron = vec![
            Vec3::new(-2.0, 0.0, -2.0),
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(2.0, 0.0, -2.0),
            Vec3::new(0.0, -2.0, 0.0),
        ];
        let tetrahedron_shape = ConvexHullShapeSettings::new(tetrahedron, DEFAULT_CONVEX_RADIUS, None).create()?;
        add(tetrahedron_shape.clone(), 10.0)?;

        // Non-uniform scaled tetrahedron
        let scale = Vec3::new(1.0, -1.5, 2.0);
        add(ScaledShape::new(tetrahedron_shape, scale)?.into(), 15.0)?;

        // Create convex hull box
        let points = [(1.0, 0.5), (1.0, -0.5)]
            .into_iter()
            .flat_map(|(y, z)| [(1.5, y, z), (-1.5, y, z), (1.5, -y, z), (-1.5, -y, z)])
            .map(|(x, y, z)| Vec3::new(x, y, z))
            .collect();
        add(ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create()?, 18.0)?;

        // Create random convex shape
        let mut random = Random::default();
        let points = (0..20).map(|_| random.range(0.1, 1.9) * Vec3::random(|| random.bits())).collect();
        add(ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create()?, 21.0)?;

        // Create mutable compound
        let mut mutable_compound = MutableCompoundShapeSettings::default();
        let part = Shape::from(new_box(Vec3::new(0.5, 0.75, 1.0))?);
        mutable_compound.base.add_shape(Vec3::new(1.0, 0.0, 0.0), Quat::identity(), part, 0);
        mutable_compound.base.add_shape(Vec3::new(-1.0, 0.0, 0.0), Quat::identity(), Shape::from(sphere(1.0)?), 0);
        add(mutable_compound.create()?, 25.0)?;

        // Create box with center of mass offset
        let inner = BoxShapeSettings::new(Vec3::new(2.0, 0.25, 0.25), DEFAULT_CONVEX_RADIUS, None);
        add(OffsetCenterOfMassShapeSettings::new(Vec3::new(-1.0, 0.0, 0.0), inner).create()?, 30.0)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Draw the water surface 5mm below actual surface to avoid z fighting with intersection shapes
        let surface_point = RVec3::new(0.0, 10.0, 0.0);
        for i in -20..=20 {
            let d = 5.0 * i as f32;
            for (from, to) in [
                (Vec3::new(d, 0.0, -100.0), Vec3::new(d, 0.0, 100.0)),
                (Vec3::new(-100.0, 0.0, d), Vec3::new(100.0, 0.0, d)),
            ] {
                context.renderer.draw_line(surface_point + from, surface_point + to, Color::BLUE);
            }
        }

        // Apply buoyancy to all bodies that intersect with the water
        let mut water_box = AABox::new(-Vec3::new(100.0, 100.0, 100.0), Vec3::new(100.0, 0.0, 100.0));
        #[allow(clippy::useless_conversion)]
        water_box.translate(Vec3::from(surface_point));
        // Broadphase results, will apply buoyancy to any body that intersects with the water volume
        let mut collector = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
        context.system.get_broad_phase_query().collide_aabox(
            &water_box,
            &mut collector,
            &SpecifiedBroadPhaseLayerFilter(layers::broad_phase_layers::MOVING),
            &SpecifiedObjectLayerFilter(layers::MOVING),
        );
        // C++ applies the impulse in the collector, during the query
        let gravity = context.system.get_gravity();
        for &id in &collector.hits {
            let Some(mut lock) = context.system.get_body_lock_interface().write(id) else { continue };
            let body = lock.body();
            let body = body.as_step();
            if body.is_active() {
                body.apply_buoyancy_impulse(
                    surface_point,
                    Vec3::axis_y(),
                    1.1,
                    0.3,
                    0.05,
                    Vec3::zero(),
                    gravity,
                    params.delta_time,
                );
            }
        }
    }
}
