// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use rustyjolt_math::{JPH_PI, Quat};

// CPP: ShapeTests::TestRotatedTranslatedShapeCollideSoftBodyVertices
#[test]
fn rotated_translated_shape_collide_soft_body_vertices() {
    const COLLIDING_SHAPE_INDEX: i32 = 7;

    // Box rotated 90 degrees around Y, scaled non-uniformly so that it is 4 units wide along X
    let cube = BoxShape::new(Vec3::one(), 0.0, None).unwrap().into();
    let rotation = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI);
    let shape = Shape::from(RotatedTranslatedShape::new(Vec3::zero(), rotation, cube).unwrap());
    let scale = Vec3::new(2.0, 1.0, 1.0);
    let bounds = shape.get_world_space_bounds(Mat44::identity(), scale);
    assert_approx!(bounds.min, Vec3::new(-2.0, -1.0, -1.0));
    assert_approx!(bounds.max, Vec3::new(2.0, 1.0, 1.0));

    // Vertex inside the scaled shape, 0.5 from the +X face
    let mut v = [CollideSoftBodyVertex {
        position: Vec3::new(1.5, 0.0, 0.0),
        inv_mass: 1.0,
        collision_plane: Plane::default(),
        largest_penetration: -f32::MAX,
        colliding_shape_index: -1,
    }];
    shape.collide_soft_body_vertices(Mat44::identity(), scale, &mut v, COLLIDING_SHAPE_INDEX);
    assert_eq!(v[0].colliding_shape_index, COLLIDING_SHAPE_INDEX);
    assert_approx!(v[0].largest_penetration, 0.5);
    assert_approx!(v[0].collision_plane.get_normal(), Vec3::axis_x());
}
