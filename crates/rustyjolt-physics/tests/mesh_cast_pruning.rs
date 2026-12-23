// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A cast against a mesh skips the triangles that are beside the path of the shape, and those that are behind the best
//! hit. No other test sees it when this is lost: the hits are the same, only slower.

use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;
use std::cell::Cell;

/// The closest hit, and the number of times the cast asked how far it must look: at least once for each triangle.
#[derive(Default)]
struct Counting {
    inner: ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>,
    asked: Cell<u32>,
}

impl CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> for Counting {
    fn get_early_out_fraction(&self) -> f32 {
        self.asked.set(self.asked.get() + 1);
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

    fn add_hit(&mut self, result: &ShapeCastResult) {
        self.inner.add_hit(result);
    }
}

#[test]
fn cast_against_mesh_skips_triangles() {
    // 8 layers of 32 x 32 squares below each other: 16384 triangles
    const N: i32 = 32;
    let mut triangles = Vec::new();
    for layer in 0..8 {
        for z in -N / 2..N / 2 {
            for x in -N / 2..N / 2 {
                let v = Vec3::new(x as f32, -2.0 * layer as f32, z as f32);
                let (x1, z1) = (Vec3::axis_x(), Vec3::axis_z());
                triangles.push(Triangle::new(v, v + z1, v + x1 + z1, 0, 0));
                triangles.push(Triangle::new(v, v + x1 + z1, v + x1, 0, 0));
            }
        }
    }
    let mesh = MeshShapeSettings::new(&triangles, Vec::new()).create().unwrap();

    let sphere: Shape = SphereShape::new(0.25, None).unwrap().into();
    let cube: Shape = BoxShape::new(Vec3::replicate(0.25), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    // The sphere has its own cast, the box has the one of all convex shapes
    for shape in [sphere, cube] {
        let start = Mat44::translation(Vec3::new(0.25, 1.0, 0.5));
        let cast = ShapeCast::new(&shape, Vec3::one(), start, Vec3::new(0.0, -20.0, 0.0));
        let mut collector = Counting::default();
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &cast,
            &ShapeCastSettings::default(),
            &mesh,
            Vec3::one(),
            ShapeFilterArg::default(),
            &Mat44::identity(),
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &mut collector,
        );
        assert!((collector.inner.hit.unwrap().fraction - 0.75 / 20.0).abs() < 1.0e-4);
        assert!(collector.asked.get() < 200, "{} times", collector.asked.get());
    }
}
