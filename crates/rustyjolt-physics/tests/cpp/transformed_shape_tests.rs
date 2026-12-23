// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `f32` to `Real`

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

// CPP: TransformedShapeTests::TestTransformedShape
#[test]
fn transformed_shape() {
    let half_extents = Vec3::new(0.5, 1.0, 1.5);
    let scale = Vec3::new(-2.0, 3.0, 4.0);
    let rtshape_translation = Vec3::new(1.0, 3.0, 5.0);
    let rtshape_rotation = Quat::rotation(Vec3::new(1.0, 2.0, 3.0).normalized(), 0.25 * JPH_PI);
    let translation = RVec3::new(13.0, 9.0, 7.0);
    // A rotation of 90 degrees so that the shape does not shear
    let rotation = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI);

    let material: PhysicsMaterialRef =
        Arc::new(PhysicsMaterialSimple { debug_name: "Test Material".into(), debug_color: Color::RED });

    // A scaled, rotated and translated box
    let box_shape = BoxShapeSettings::new(half_extents, 0.0, Some(material.clone())).create().unwrap();
    let scaled = ScaledShapeSettings::new(box_shape.clone(), scale);
    let rtshape = RotatedTranslatedShapeSettings::new(rtshape_translation, rtshape_rotation, scaled);
    let rtshape = rtshape.create().unwrap();

    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let settings = BodyCreationSettings::new(rtshape, translation, rotation, EMotionType::Static, ObjectLayer(0));
    let body = c.create_body(&settings, EActivation::DontActivate);

    // Collect the transform of the leaf shape
    let mut collector = AllHitCollisionCollector::default();
    c.system.get_narrow_phase_query().collect_transformed_shapes(
        &AABox::biggest(),
        &mut collector,
        &(),
        &(),
        &(),
        ShapeFilterArg::default(),
    );

    // There is exactly 1 shape, the box
    assert_eq!(collector.hits.len(), 1);
    let mut ts = collector.hits.remove(0);
    assert!(ts.shape.as_ref().unwrap().ptr_eq(&box_shape));

    // Its transform is the one that we gave
    let calc_transform = RMat44::rotation_translation(rotation, translation)
        * Mat44::rotation_translation(rtshape_rotation, rtshape_translation)
        * RMat44::scale(scale);
    let close = |a: RMat44, b: RMat44| assert!(a.is_close(b, 1.0e-12), "{a:?} is not close to {b:?}");
    close(calc_transform, ts.get_world_transform());

    // All corner points are in the bounding box, points twice as far are not
    let aabox = ts.get_world_space_bounds();
    for i in 0..8 {
        let [x, y, z] = [1, 2, 4].map(|bit| if i & bit != 0 { 0.99 } else { -0.99 });
        let corner = Vec3::new(x, y, z) * half_extents;
        assert!(aabox.contains(calc_transform * corner));
        assert!(!aabox.contains(calc_transform * (2.0 * corner)));
    }

    // A point on the box near the edge in local space, and a ray that hits it
    let point_on_box = Vec3::new(half_extents.get_x() - 0.01, half_extents.get_y() - 0.01, half_extents.get_z());
    let normal_on_box = Vec3::new(0.0, 0.0, 1.0);
    let ray_direction_local = Vec3::new(1.0, 1.0, -1.0);

    // Transform to world space and cast the ray
    let start = calc_transform * (point_on_box - ray_direction_local);
    let end = calc_transform * (point_on_box + ray_direction_local);
    let ray = RRayCast { origin: start, direction: Vec3::from(end - start) };
    let mut hit = RayCastResult::default();
    ts.cast_ray(&ray, &mut hit);

    assert_approx!(hit.fraction, 0.5);
    assert_eq!(hit.body_id, body);
    assert!(Arc::ptr_eq(&ts.get_material(hit.sub_shape_id2), &material));
    let normal = ts.get_world_space_surface_normal(hit.sub_shape_id2, ray.get_point_on_ray(hit.fraction));
    let expected_normal = (calc_transform.get_direction_preserving_matrix() * normal_on_box).normalized();
    assert_approx!(normal, expected_normal);

    // Reset the transform to identity
    ts.set_world_transform_matrix(RMat44::identity());
    close(ts.get_world_transform(), RMat44::identity());

    // Getting and setting a transform is symmetric
    ts.set_world_transform_matrix(calc_transform);
    close(calc_transform, ts.get_world_transform());
}
