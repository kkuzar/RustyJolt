// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{JPH_PI, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;

fn cast(c: &PhysicsTestContext, cast: &RShapeCast, settings: &ShapeCastSettings, collector: &mut CastShapeCollector) {
    let query = c.system.get_narrow_phase_query();
    query.cast_shape(cast, settings, RVec3::zero(), collector, &(), &(), &(), ShapeFilterArg::default());
}

fn cast_all(c: &PhysicsTestContext, shape_cast: &RShapeCast, settings: &ShapeCastSettings) -> Vec<ShapeCastResult> {
    let mut collector = AllHitCollisionCollector::default();
    cast(c, shape_cast, settings, &mut collector);
    collector.sort();
    collector.hits
}

fn static_body(c: &PhysicsTestContext, shape: impl Into<Shape>, position: RVec3, rotation: Quat) -> BodyID {
    c.create_body_with_shape(
        shape,
        position,
        rotation,
        EMotionType::Static,
        EMotionQuality::Discrete,
        layers::NON_MOVING,
        EActivation::DontActivate,
    )
}

/// A box that is scaled by 10 along X and then turned so that X is up, its center at y = 1.
fn upright_box(c: &PhysicsTestContext) -> BodyID {
    let cube = BoxShapeSettings::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).create().unwrap();
    let scaled = ScaledShapeSettings::new(cube, Vec3::new(10.0, 1.0, 1.0)).create().unwrap();
    static_body(c, scaled, RVec3::new(0.0, 1.0, 0.0), Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI))
}

fn back_faces() -> ShapeCastSettings {
    let mut settings = ShapeCastSettings { return_deepest_point: true, ..Default::default() };
    settings.back_face_mode_triangles = EBackFaceMode::CollideWithBackFaces;
    settings.back_face_mode_convex = EBackFaceMode::CollideWithBackFaces;
    settings
}

/// A sphere of radius 0.1 that is scaled to 0.5.
fn scaled_sphere() -> Shape {
    let sphere = SphereShape::new(0.1, None).unwrap().into();
    ScaledShape::new(sphere, Vec3::replicate(5.0)).unwrap().into()
}

// CPP: CastShapeTests::TestCastShapeSphereVsBox
#[test]
fn cast_shape_sphere_vs_box() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let body = upright_box(&c);
    let settings = back_faces();

    // A sphere of radius 1, then the same with scaling at all levels
    let sphere: Shape = SphereShape::new(1.0, None).unwrap().into();
    for (shape, scale) in [(sphere, Vec3::one()), (scaled_sphere(), Vec3::replicate(2.0))] {
        let start = RMat44::translation(RVec3::new(0.0, 11.0, 0.0));
        let shape_cast = RShapeCast::new(&shape, scale, start, Vec3::new(0.0, 1.0, 0.0));

        // The shape intersects at the start
        let hits = cast_all(&c, &shape_cast, &settings);
        let [result] = &hits[..] else { panic!("{} hits", hits.len()) };
        assert_eq!(result.base.body_id2, body);
        assert_approx!(result.fraction, 0.0);
        assert_approx!(result.base.penetration_axis.normalized(), Vec3::new(0.0, -1.0, 0.0), 1.0e-3);
        assert_approx!(result.base.penetration_depth, 1.0, 1.0e-5);
        assert_approx!(result.base.contact_point_on1, Vec3::new(0.0, 10.0, 0.0), 1.0e-3);
        assert_approx!(result.base.contact_point_on2, Vec3::new(0.0, 11.0, 0.0), 1.0e-3);
        assert!(!result.is_back_face_hit);
    }
}

// CPP: CastShapeTests::TestCastShapeCylinderVsCapsule
#[test]
fn cast_shape_cylinder_vs_capsule() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let capsule = CapsuleShape::new(2.03114343, 7.19732189, None).unwrap();
    static_body(&c, capsule, RVec3::zero(), Quat::identity());

    let mut settings = ShapeCastSettings::default();
    settings.use_shrunken_shape_and_convex_radius = true;

    let cylinder = CylinderShape::new(0.3, 0.4975, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let start = RMat44::translation(RVec3::new(-0.951660156, -2.09155273, -7.63574218));
    let direction = Vec3::new(0.00244140625, -0.0068359375, 0.0029296875);
    let shape_cast = RShapeCast::new(&cylinder, Vec3::one(), start, direction);

    let hits = cast_all(&c, &shape_cast, &settings);
    let [result] = &hits[..] else { panic!("{} hits", hits.len()) };
    assert_eq!(result.fraction, 0.0);
    assert!(result.base.penetration_depth < 1.0e-4);
}

/// Counts its hits and stops after the first.
struct FirstHit {
    num_hits: u32,
    early_out_fraction: f32,
}

impl CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> for FirstHit {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, _: &ShapeCastResult) {
        self.num_hits += 1;
        self.force_early_out();
    }
}

// CPP: CastShapeTests::TestDeepestPenetrationAtFraction0
#[test]
fn deepest_penetration_at_fraction_0() {
    // An n x n grid of triangles
    const N: usize = 10;
    const S: f32 = 0.1;
    let mut triangles = Vec::new();
    for z in 0..N {
        for x in 0..N {
            let [x, z] = [x, z].map(|v| S * v as f32 - S * N as f32 / 2.0);
            let v = Vec3::new(x, 0.0, z);
            let (v_z, v_xz) = (Vec3::new(x, 0.0, z + S), Vec3::new(x + S, 0.0, z + S));
            triangles.push(Triangle::new(v, v_z, v_xz, 0, 0));
            triangles.push(Triangle::new(v, v_xz, Vec3::new(x + S, 0.0, z), 0, 0));
        }
    }
    let mesh = MeshShapeSettings::new(&triangles, Vec::new()).create().unwrap();

    // A compound with two copies of the mesh. The lower one is not the deepest penetration.
    let mut settings = StaticCompoundShapeSettings::default();
    settings.base.add_shape(Vec3::zero(), Quat::identity(), mesh.clone(), 0);
    settings.base.add_shape(Vec3::new(0.0, -0.01, 0.0), Quat::identity(), mesh, 0);
    let compound = settings.create().unwrap();

    // Add it, and the same a bit lower
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    static_body(&c, compound.clone(), RVec3::zero(), Quat::identity());
    static_body(&c, compound, RVec3::from(Vec3::new(0.0, -0.1, 0.0)), Quat::identity());

    // We want the deepest hit
    let settings = ShapeCastSettings { return_deepest_point: true, ..Default::default() };

    let (half_height, radius, offset) = (2.0, 1.0, 0.1);
    let capsule = CapsuleShape::new(half_height, radius, None).unwrap().into();

    // The cast starts inside the mesh and is long, so that the box test in the mesh returns a low negative fraction. This
    // used to be confused with the penetration depth, which gave an early out and the wrong result.
    let start = RMat44::translation(RVec3::from(Vec3::new(0.0, half_height + offset, 0.0)));
    let shape_cast = RShapeCast::new(&capsule, Vec3::one(), start, Vec3::new(0.0, -100.0, 0.0));

    // The closest hit collector finds a hit at fraction 0 with the deepest penetration of all triangles
    let mut collector = ClosestHitCollisionCollector::default();
    cast(&c, &shape_cast, &settings, &mut collector);
    let hit = collector.hit.unwrap();
    assert_eq!(hit.fraction, 0.0);
    assert_approx!(hit.base.penetration_depth, radius - offset, 1.0e-4);
    assert_approx!(hit.base.penetration_axis.normalized(), Vec3::new(0.0, -1.0, 0.0));
    assert_approx!(hit.base.contact_point_on2, Vec3::zero());

    // A forced early out stops after the first hit
    let mut first =
        FirstHit { num_hits: 0, early_out_fraction: CollisionCollectorTraitsCastShape::INITIAL_EARLY_OUT_FRACTION };
    cast(&c, &shape_cast, &settings, &mut first);
    assert_eq!(first.num_hits, 1);
}

/// A [`ClosestHitPerBodyCollisionCollector`] that counts the calls of `add_hit`.
#[derive(Default)]
struct CountingPerBody {
    inner: ClosestHitPerBodyCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>,
    num_calls: u32,
}

impl CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> for CountingPerBody {
    fn get_early_out_fraction(&self) -> f32 {
        self.inner.get_early_out_fraction()
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.inner.reset_early_out_fraction(fraction);
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.inner.set_context(context);
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.inner.get_context()
    }

    fn on_body(&mut self, body: BodyRef) {
        self.inner.on_body(body);
    }

    fn on_body_end(&mut self) {
        self.inner.on_body_end();
    }

    fn add_hit(&mut self, result: &ShapeCastResult) {
        self.inner.add_hit(result);
        self.num_calls += 1;
    }
}

// CPP: CastShapeTests::TestClosestHitPerBodyCollisionCollector
#[test]
fn closest_hit_per_body_collision_collector() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);

    // A box of 1 x 1 x 1 that consists of 10 slabs
    let mut settings = StaticCompoundShapeSettings::default();
    for i in 0..10 {
        let slab = BoxShape::new(Vec3::new(0.05, 0.5, 0.5), DEFAULT_CONVEX_RADIUS, None).unwrap();
        settings.base.add_shape(Vec3::new(0.1 * i as f32 - 0.45, 0.0, 0.0), Quat::identity(), Shape::from(slab), 0);
    }
    let compound = settings.create().unwrap();

    // 2 instances
    let body1 = static_body(&c, compound.clone(), RVec3::zero(), Quat::identity());
    let body2 = static_body(&c, compound, RVec3::new(1.0, 0.0, 0.0), Quat::identity());

    let settings = ShapeCastSettings::default();
    let sphere = SphereShape::new(0.1, None).unwrap().into();
    let x = |x: f32| Vec3::new(x, 0.0, 0.0);

    // Forward, then in the reverse direction: the start, the direction, and the first contact and its step for each body
    for (start, direction, first, step, bodies) in
        [(-1.0, 3.0, [-0.5, 0.5], 0.1, [body1, body2]), (2.0, -3.0, [1.5, 0.5], -0.1, [body2, body1])]
    {
        let start = RMat44::translation(RVec3::from(x(start)));
        let shape_cast = RShapeCast::new(&sphere, Vec3::one(), start, x(direction));

        // The all hit collector finds 20 hits (2 x 10 slabs)
        let all = cast_all(&c, &shape_cast, &settings);
        assert_eq!(all.len(), 20);
        for (i, hit) in all.iter().enumerate() {
            assert_eq!(hit.base.body_id2, bodies[i / 10]);
            assert_approx!(hit.base.contact_point_on1, x(first[i / 10] + step * (i % 10) as f32));
        }

        // The closest hit per body collector finds only 2
        let mut closest = CountingPerBody::default();
        cast(&c, &shape_cast, &settings, &mut closest);
        // The order of the broad phase and the compound, and the early out value, give only 2 calls of add_hit
        assert_eq!(closest.num_calls, 2);
        closest.inner.sort();
        assert_eq!(closest.inner.hits.len(), 2);
        for i in 0..2 {
            assert_eq!(closest.inner.hits[i].base.body_id2, bodies[i]);
            assert_approx!(closest.inner.hits[i].base.contact_point_on1, x(first[i]));
        }
    }
}

// CPP: CastShapeTests::TestCastShapeExtraConvexRadius
#[test]
fn cast_shape_extra_convex_radius() {
    let mut settings = back_faces();
    settings.extra_convex_radius = 0.5;

    // A sphere of radius 0.5, scaled during the cast to radius 2. The object to hit is at y = 11, the cast starts at y = 14
    // so it hits after it moved 0.5. The cast is so short that it only hits when the box of the swept shape is larger by
    // the extra 0.5.
    let sphere = scaled_sphere();
    let start = RMat44::translation(RVec3::new(0.0, 14.0, 0.0));
    let shape_cast = RShapeCast::new(&sphere, Vec3::replicate(4.0), start, Vec3::new(0.0, -0.8, 0.0));

    for is_triangle in [false, true] {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        let body = if is_triangle {
            let [v1, v2, v3] = [Vec3::new(50.0, 10.0, 0.0), Vec3::new(-50.0, 10.0, 0.0), Vec3::new(0.0, 10.0, 50.0)];
            let triangle = TriangleShapeSettings::new(v1, v2, v3, 0.0, None).create().unwrap();
            static_body(&c, triangle, RVec3::new(0.0, 1.0, 0.0), Quat::identity())
        } else {
            // Its top is at y = 11
            upright_box(&c)
        };

        let hits = cast_all(&c, &shape_cast, &settings);
        let [result] = &hits[..] else { panic!("{} hits", hits.len()) };
        assert_eq!(result.base.body_id2, body);
        assert_approx!(result.fraction, 0.5 / 0.8);
        assert_approx!(result.base.penetration_axis.normalized(), Vec3::new(0.0, -1.0, 0.0));
        assert_eq!(result.base.penetration_depth, 0.0);
        assert_approx!(result.base.contact_point_on1, Vec3::new(0.0, 11.0, 0.0));
        assert_approx!(result.base.contact_point_on2, Vec3::new(0.0, 11.0, 0.0));
        assert!(!result.is_back_face_hit);
    }
}
