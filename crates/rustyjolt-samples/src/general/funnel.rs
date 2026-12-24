// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::{CameraState, Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, std_max};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Many shapes that fall into a funnel.
#[derive(Default)]
pub struct FunnelTest;

impl Sample for FunnelTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let box_shape = Shape::from(BoxShape::new(Vec3::new(50.0, 1.0, 50.0), 0.0, None)?);

        // Funnel
        for i in 0..4 {
            let rotation = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI * i as f32);
            let position = RVec3::from(rotation * Vec3::new(25.0, 25.0, 0.0));
            let rotation = rotation * Quat::rotation(Vec3::axis_z(), 0.25 * JPH_PI);
            let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
            let settings = BodyCreationSettings::new(box_shape.clone(), position, rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;
        }

        let mut random = Random::default();
        let feature_size = |random: &mut Random| random.range(0.1, 2.0);
        let position_variation = |random: &mut Random| random.range(-40.0, 40.0);
        let scale_variation = |random: &mut Random| random.range(-1.5, 1.5);

        // Random scale
        let mut scale =
            Vec3::new(scale_variation(&mut random), scale_variation(&mut random), scale_variation(&mut random));

        // Make it minimally -0.5 or 0.5 depending on the sign
        scale += Vec3::select(Vec3::replicate(-0.5), Vec3::replicate(0.5), Vec3::greater_or_equal(scale, Vec3::zero()));

        let uniform = |v: Vec3| Vec3::replicate(v.get_x()); // Only uniform scale supported
        let same_x_z = |v: Vec3| Vec3::new(v.get_x(), v.get_y(), v.get_x()); // Scale X must be same as Z
        for _ in 0..1000 {
            let mut shape = match random.bits() % 10 {
                0 => {
                    scale = uniform(scale);
                    Shape::from(SphereShape::new(feature_size(&mut random), None)?)
                }
                1 => {
                    let size =
                        Vec3::new(feature_size(&mut random), feature_size(&mut random), feature_size(&mut random));
                    Shape::from(BoxShape::new(size, DEFAULT_CONVEX_RADIUS, None)?)
                }
                2 => {
                    // Create random points
                    let points = (0..20)
                        .map(|_| {
                            let size = feature_size(&mut random);
                            size * Vec3::random(|| random.bits())
                        })
                        .collect();
                    ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create()?
                }
                3 => {
                    scale = uniform(scale);
                    let half_height = 0.5 * feature_size(&mut random);
                    Shape::from(CapsuleShape::new(half_height, feature_size(&mut random), None)?)
                }
                4 => {
                    let top = feature_size(&mut random);
                    let bottom = feature_size(&mut random);
                    let half_height = std_max(0.5 * feature_size(&mut random), 0.5 * (top - bottom).abs() + 0.001);
                    scale = uniform(scale);
                    TaperedCapsuleShapeSettings::new(half_height, top, bottom, None).create()?
                }
                5 => {
                    scale = same_x_z(scale);
                    let half_height = 0.5 * feature_size(&mut random);
                    let radius = feature_size(&mut random);
                    Shape::from(CylinderShape::new(half_height, radius, DEFAULT_CONVEX_RADIUS, None)?)
                }
                6 => {
                    scale = same_x_z(scale);
                    let half_height = 0.5 * feature_size(&mut random);
                    let top = feature_size(&mut random);
                    let bottom = feature_size(&mut random);
                    TaperedCylinderShapeSettings::new(half_height, top, bottom, DEFAULT_CONVEX_RADIUS, None).create()?
                }
                7 => {
                    scale = same_x_z(scale);
                    let half_height = 0.5 * feature_size(&mut random);
                    let bottom = feature_size(&mut random);
                    TaperedCylinderShapeSettings::new(half_height, 0.0, bottom, 0.0, None).create()?
                }
                8 => {
                    // Simple compound
                    let mut compound = StaticCompoundShapeSettings::default();
                    let capsule = Shape::from(CapsuleShape::new(1.0, 0.1, None)?);
                    compound.base.add_shape(Vec3::zero(), Quat::identity(), capsule, 0);
                    for y in [-1.0, 1.0] {
                        let sphere = Shape::from(SphereShape::new(0.5, None)?);
                        compound.base.add_shape(Vec3::new(0.0, y, 0.0), Quat::identity(), sphere, 0);
                    }
                    scale = uniform(scale);
                    compound.create()?
                }
                _ => {
                    // Compound with sub compound and rotation
                    let mut sub_compound = StaticCompoundShapeSettings::default();
                    let about_z = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
                    let size = Vec3::new(0.75, 0.25, 0.2);
                    let part = Shape::from(BoxShape::new(size, DEFAULT_CONVEX_RADIUS, None)?);
                    sub_compound.base.add_shape(Vec3::new(0.0, 0.75, 0.0), about_z, part, 0);
                    let part = Shape::from(CylinderShape::new(0.75, 0.2, DEFAULT_CONVEX_RADIUS, None)?);
                    sub_compound.base.add_shape(Vec3::new(0.75, 0.0, 0.0), about_z, part, 0);
                    let about_x = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
                    let part: Arc<dyn ShapeSettings> =
                        Arc::new(TaperedCapsuleShapeSettings::new(0.75, 0.25, 0.2, None));
                    sub_compound.base.add_shape(Vec3::new(0.0, 0.0, 0.75), about_x, part, 0);
                    let sub_compound: Arc<dyn ShapeSettings> = Arc::new(sub_compound);

                    let mut compound = StaticCompoundShapeSettings::default();
                    for (y, x, z) in [(0.0, -0.25, 0.25), (-0.1, 0.25, -0.75)] {
                        let rotation =
                            Quat::rotation(Vec3::axis_x(), x * JPH_PI) * Quat::rotation(Vec3::axis_z(), z * JPH_PI);
                        compound.base.add_shape(Vec3::new(0.0, y, 0.0), rotation, sub_compound.clone(), 0);
                    }
                    scale = uniform(scale);
                    compound.create()?
                }
            };

            // Scale the shape
            if random.bits() % 3 == 0 {
                shape = Shape::from(ScaledShape::new(shape, scale)?);
            }

            let x = position_variation(&mut random);
            let y = 100.0 + position_variation(&mut random);
            let z = position_variation(&mut random);
            let position = RVec3::new(Real::from(x), Real::from(y), Real::from(z));
            let rotation = Quat::random(|| random.bits());
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
        Ok(())
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        let target = RVec3::new(0.0, 50.0, 0.0);
        camera.pos = RVec3::new(50.0, 100.0, 50.0);
        camera.forward = Vec3::from(target - camera.pos).normalized();
    }
}
