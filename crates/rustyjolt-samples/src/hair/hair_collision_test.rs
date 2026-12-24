// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::Simulation;
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Float3, JPH_PI, Mat44, Quat, RVec3, Vec3};
use rustyjolt_physics::hair::{Gradient, HairDrawSettings, HairSettings, Material, SStrand, SVertex};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A box that moves through one strand. C++: `HairCollisionTest`
#[derive(Default)]
pub(super) struct HairCollisionTest {
    rotating: bool,
    simulation: Option<Simulation>,
    frame: u32,
    moving_body: BodyID,
}

impl Sample for HairCollisionTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Create a single strand
        let material = Material {
            // Override radius to 0 so we can see it touch the moving body
            hair_radius: Gradient::new(0.0, 0.0),
            ..Material::default()
        };
        let mut settings = HairSettings {
            materials: vec![material],
            simulation_bounds_padding: Vec3::replicate(1.0),
            ..HairSettings::default()
        };
        let vertices = [SVertex::new(Float3::new(0.0, 2.0, 0.0), 0.0), SVertex::new(Float3::new(0.0, 0.0, 0.0), 1.0)];
        settings.init_render_and_simulation_strands(&vertices, &[SStrand::new(0, 2, 0)])?;
        settings.init()?;

        // Ensure hair is rotated
        let rotation = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI);
        let mut simulation = Simulation::new(settings, RVec3::zero(), rotation, layers::MOVING)?;
        simulation.update(0.0, Mat44::identity(), None, &context.system)?;
        self.simulation = Some(simulation);

        // Create moving body that moves through the strand
        let hull = |length: f32| {
            const WIDTH: f32 = 0.01;
            const HEIGHT: f32 = 0.5;
            let points = [1.0, -1.0].into_iter().flat_map(|z: f32| {
                [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)]
                    .map(|(x, y): (f32, f32)| Vec3::new(x * WIDTH, y * HEIGHT, z * length))
            });
            ConvexHullShapeSettings::new(points.collect(), 0.0, None)
        };
        const LENGTH_1: f32 = 0.6;
        const LENGTH_2: f32 = 0.5;
        // Use a compound to test center of mass differences between body and shape
        let mut compound = StaticCompoundShapeSettings::default();
        compound.base.add_shape(Vec3::new(0.0, 0.0, -LENGTH_2), Quat::identity(), hull(LENGTH_1), 0);
        compound.base.add_shape(Vec3::new(0.0, 0.0, LENGTH_1), Quat::identity(), hull(LENGTH_2), 0);
        let moving_body = BodyCreationSettings::with_shape_settings(
            Arc::new(compound),
            RVec3::new(-1.0, 0.0, 0.0),
            Quat::identity(),
            EMotionType::Kinematic,
            layers::MOVING,
        );
        self.moving_body = context.body_interface().create_and_add_body(&moving_body, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        if let Some(simulation) = &self.simulation {
            let settings = HairDrawSettings { draw_orientations: true, ..Default::default() };
            simulation.draw(&settings, context);
        }

        // Set moving body velocity
        self.frame += 1;
        let (linear, angular) = if self.rotating {
            (Vec3::zero(), Vec3::new(0.0, 1.0, 0.0))
        } else if self.frame % 240 < 120 {
            (Vec3::new(1.0, 0.0, 0.0), Vec3::zero())
        } else {
            (Vec3::new(-1.0, 0.0, 0.0), Vec3::zero())
        };
        context.body_interface().set_linear_and_angular_velocity(self.moving_body, linear, angular);

        // Update the hair
        if let Some(simulation) = &mut self.simulation {
            simulation.step(params.delta_time, Mat44::identity(), None, &context.system);
        }
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        rustyjolt_stream::BinaryState::save_binary_state(&self.frame, stream)
    }

    fn restore_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        let mut data = [0; 4];
        std::io::Read::read_exact(stream, &mut data)?;
        self.frame = u32::from_le_bytes(data);
        Ok(())
    }

    fn record_state(&self, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.simulation.as_ref().map_or(Ok(()), |simulation| simulation.record(stream))
    }

    fn get_world_scale(&self) -> f32 {
        0.01
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        vec![Setting { name: "Rotating".into(), value: Value::Bool(&mut self.rotating), restart: false }]
    }

    fn get_status_string(&self) -> String {
        self.simulation.as_ref().map_or_else(String::new, Simulation::status)
    }
}
