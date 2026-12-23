// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// All combinations of allowed degrees of freedom.
#[derive(Default)]
pub struct AllowedDOFsTest;

impl Sample for AllowedDOFsTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let box_size = Vec3::new(0.5, 1.0, 2.0);
        let box_shape = Shape::from(BoxShape::new(box_size, DEFAULT_CONVEX_RADIUS, None)?);

        for allowed_dofs in 1..=0b11_1111_u8 {
            let x = -35.0 + 10.0 * f32::from(allowed_dofs & 0b111);
            let z = -35.0 + 10.0 * f32::from((allowed_dofs >> 3) & 0b111);

            let position = RVec3::new(Real::from(x), 10.0, Real::from(z));
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let mut bcs = BodyCreationSettings::new(box_shape.clone(), position, Quat::identity(), motion, layer);
            bcs.allowed_dofs = EAllowedDOFs(allowed_dofs);
            let id = context.body_interface().create_and_add_body(&bcs, EActivation::Activate)?;

            let dcs = DistanceConstraintSettings {
                point1: bcs.position + Vec3::new(5.0, 5.0, 5.0),
                point2: bcs.position + box_size,
                min_distance: 0.0,
                max_distance: 3.0_f32.sqrt() * 5.0 + 1.0,
                ..Default::default()
            };
            let constraint = context.body_interface().create_constraint(&dcs, BodyID::default(), id).unwrap();
            context.system.add_constraint(constraint);

            let names = ["X ", "Y ", "Z ", "RX ", "RY ", "RZ "];
            let label: String = (0..6).filter(|i| allowed_dofs & (1 << i) != 0).map(|i| names[i]).collect();
            context.set_body_label(id, label);
        }
        Ok(())
    }
}
