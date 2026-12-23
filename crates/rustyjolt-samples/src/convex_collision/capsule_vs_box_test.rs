// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext};
use rustyjolt_math::*;
use rustyjolt_physics::*;

/// Collides a long capsule with a box.
#[derive(Default)]
pub struct CapsuleVsBoxTest;

impl Sample for CapsuleVsBoxTest {
    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let result = collide(context);
        debug_assert!(result.is_ok());
    }
}

fn collide(context: &SampleContext) -> Result<(), Error> {
    // Create box
    let box_min = Vec3::new(-1.0, -2.0, 0.5);
    let box_max = Vec3::new(2.0, -0.5, 3.0);
    let inner = BoxShapeSettings::new(0.5 * (box_max - box_min), DEFAULT_CONVEX_RADIUS, None);
    let box_shape = RotatedTranslatedShapeSettings::new(0.5 * (box_min + box_max), Quat::identity(), inner).create()?;
    let box_transform = Mat44::new(
        Vec4::new(0.516170502, -0.803887904, -0.295520246, 0.0),
        Vec4::new(0.815010250, 0.354940295, 0.458012700, 0.0),
        Vec4::new(-0.263298869, -0.477264702, 0.838386655, 0.0),
        Vec4::new(-10.2214508, -18.6808319, 40.7468987, 1.0),
    );

    // Create capsule
    let (capsule_half_height, capsule_radius) = (75.0, 1.5);
    let rotation = Quat::new(0.499999970, -0.499999970, -0.499999970, 0.499999970);
    let inner = CapsuleShapeSettings::new(capsule_half_height, capsule_radius, None);
    let capsule_shape = RotatedTranslatedShapeSettings::new(Vec3::new(0.0, 0.0, 75.0), rotation, inner).create()?;
    let capsule_transform = Mat44::translation(Vec3::new(-9.68538570, -18.0328083, 41.3212280));

    // Collision settings
    let mut settings = CollideShapeSettings::default();
    settings.base.active_edge_mode = EActiveEdgeMode::CollideWithAll;
    settings.back_face_mode = EBackFaceMode::CollideWithBackFaces;
    settings.base.collect_faces_mode = ECollectFacesMode::NoFaces;

    // Collide the two shapes
    let mut collector = AllHitCollisionCollector::default();
    CollisionDispatch::collide_shape_vs_shape(
        &capsule_shape,
        &box_shape,
        Vec3::one(),
        Vec3::one(),
        &capsule_transform,
        &box_transform,
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &settings,
        &mut collector,
        Default::default(),
    );

    // Draw the shapes
    let renderer = &*context.renderer;
    let draw = |shape: &Shape, transform: Mat44, color| {
        let settings =
            ShapeDrawSettings { color, use_material_colors: false, wireframe: false, switches: Default::default() };
        shape.draw(renderer, RMat44::from(transform), Vec3::one(), &settings);
    };
    draw(&box_shape, box_transform, Color::WHITE);
    draw(&capsule_shape, capsule_transform, Color::WHITE);

    // Draw contact points
    let hit: &CollideShapeResult = collector.hits.first().ok_or("no hit")?;
    let (point1, point2) = (hit.contact_point_on1, hit.contact_point_on2);
    renderer.draw_marker(RVec3::from(point1), Color::RED, 1.0);
    renderer.draw_marker(RVec3::from(point2), Color::GREEN, 1.0);

    // Draw penetration axis with length of the penetration
    let mut penetration_axis = hit.penetration_axis;
    let length = penetration_axis.length();
    if length > 0.0 {
        penetration_axis *= hit.penetration_depth / length;
        let (from, to) = (RVec3::from(point2), RVec3::from(point2 + penetration_axis));
        renderer.draw_arrow(from, to, Color::YELLOW, 0.01);
        draw(&box_shape, box_transform.post_translated(penetration_axis), Color::GREEN);
    }
    Ok(())
}
