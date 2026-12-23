// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Heavy boxes on light boxes.
#[derive(Default)]
pub struct HeavyOnLightTest;

fn new_box(density: f32) -> Result<Shape, Error> {
    let mut settings = BoxShapeSettings::new(Vec3::replicate(5.0), DEFAULT_CONVEX_RADIUS, None);
    settings.base.density = density;
    Ok(settings.create()?)
}

/// `%g` of C for a mass of a million or more.
fn mass_label(shape: &Shape) -> String {
    let text = format!("{:.5e}", shape.get_mass_properties().mass);
    let (mantissa, exponent) = text.split_once('e').unwrap();
    format!("Mass: {}e+{exponent:0>2}", mantissa.trim_end_matches('0').trim_end_matches('.'))
}

impl Sample for HeavyOnLightTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let light = new_box(1000.0)?;

        for i in 1..=10 {
            for (shape, y) in [(light.clone(), 10.0), (new_box(5000.0 * i as f32)?, 30.0)] {
                let position = RVec3::new(Real::from(-75.0 + i as f32 * 15.0), y, 0.0);
                let label = mass_label(&shape);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
                let id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
                context.set_body_label(id, label);
            }
        }
        Ok(())
    }
}
