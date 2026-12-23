// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Compounds of a few and of many shapes, and of compounds.
#[derive(Default)]
pub struct StaticCompoundShapeTest;

impl Sample for StaticCompoundShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Simple compound
        let mut compound_shape1 = StaticCompoundShapeSettings::default();
        let mut add = |position, shape: Shape| compound_shape1.base.add_shape(position, Quat::identity(), shape, 0);
        add(Vec3::zero(), CapsuleShape::new(5.0, 1.0, None)?.into());
        add(Vec3::new(0.0, -5.0, 0.0), SphereShape::new(2.0, None)?.into());
        add(Vec3::new(0.0, 5.0, 0.0), SphereShape::new(2.0, None)?.into());

        // Compound with sub compound and rotation
        let mut sub_compound = StaticCompoundShapeSettings::default();
        let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        let box_shape = BoxShape::new(Vec3::new(1.5, 0.25, 0.2), DEFAULT_CONVEX_RADIUS, None)?;
        sub_compound.base.add_shape(Vec3::new(0.0, 1.5, 0.0), rotation, Shape::from(box_shape), 0);
        let cylinder = CylinderShape::new(1.5, 0.2, DEFAULT_CONVEX_RADIUS, None)?;
        sub_compound.base.add_shape(Vec3::new(1.5, 0.0, 0.0), rotation, Shape::from(cylinder), 0);
        let rotation = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        let capsule = TaperedCapsuleShapeSettings::new(1.5, 0.25, 0.2, None);
        sub_compound.base.add_shape(Vec3::new(0.0, 0.0, 1.5), rotation, capsule, 0);
        let sub_compound = sub_compound.create()?;

        let turn = |x, z| Quat::rotation(Vec3::axis_x(), x) * Quat::rotation(Vec3::axis_z(), z);
        let mut compound_shape2 = StaticCompoundShapeSettings::default();
        let rotation = turn(-0.25 * JPH_PI, 0.25 * JPH_PI);
        compound_shape2.base.add_shape(Vec3::zero(), rotation, sub_compound.clone(), 0);
        let rotation = turn(0.25 * JPH_PI, -0.75 * JPH_PI);
        compound_shape2.base.add_shape(Vec3::new(0.0, -0.1, 0.0), rotation, sub_compound, 0);

        // Compound with large amount of sub shapes
        let mut compound_shape3 = StaticCompoundShapeSettings::default();
        for y in -2..=2 {
            for x in -2..=2 {
                for z in -2..=2 {
                    let position = Vec3::new(0.5 * x as f32, 0.5 * y as f32, 0.5 * z as f32);
                    let box_shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
                    let rotation = turn(-0.25 * JPH_PI, 0.25 * JPH_PI);
                    compound_shape3.base.add_shape(position, rotation, Shape::from(box_shape), 0);
                }
            }
        }

        let shapes = [compound_shape1.create()?, compound_shape2.create()?, compound_shape3.create()?];
        for i in 0..10 {
            for (j, shape) in shapes.iter().enumerate() {
                let axis = if (i & 1) == 0 { Vec3::axis_x() } else { Vec3::axis_z() };
                let rotation = Quat::rotation(axis, 0.5 * JPH_PI);
                let y = Real::from(10.0 + 4.0 * i as f32);
                let position = RVec3::new(0.0, y, Real::from(j as f32 * 20.0));
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(shape.clone(), position, rotation, motion, layer);
                context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
            }
        }
        Ok(())
    }
}
