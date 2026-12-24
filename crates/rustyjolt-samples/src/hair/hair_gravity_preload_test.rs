// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::Simulation;
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Float3, Float4, JPH_PI, Mat44, Quat, RVec3, Vec3, cos, sin};
use rustyjolt_physics::hair::{Gradient, HairDrawSettings, HairSettings, Material, SStrand, SVertex};

/// C++: `sScenes`
const SCENES: [&str; 3] = ["Zig Zag", "Helix", "Horizontal Bar"];

/// Hanging strands with and without gravity preloading. C++: `HairGravityPreloadTest`
#[derive(Default)]
pub(super) struct HairGravityPreloadTest {
    scene: usize,
    simulation: Option<Simulation>,
}

/// Two hanging strands of `shape(left, fraction, index)`, which gives x and z.
fn hanging(shape: impl Fn(f32, f32, u32) -> (f32, f32)) -> (Vec<SVertex>, [SStrand; 2]) {
    const NUM_VERTICES: u32 = 128;
    const HEIGHT: f32 = 0.5;
    let mut vertices = Vec::new();
    for j in 0..2 {
        for i in 0..NUM_VERTICES {
            let fraction = i as f32 / (NUM_VERTICES - 1) as f32;
            let (x, z) = shape(if j == 0 { -0.1 } else { 0.1 }, fraction, i);
            let inv_mass = if i == 0 { 0.0 } else { 1.0 };
            vertices.push(SVertex::new(Float3::new(x, (1.0 - fraction) * HEIGHT, z), inv_mass));
        }
    }
    (vertices, [SStrand::new(0, NUM_VERTICES, 0), SStrand::new(NUM_VERTICES, 2 * NUM_VERTICES, 1)])
}

fn scene(scene: usize) -> (Vec<SVertex>, [SStrand; 2]) {
    match SCENES.get(scene) {
        // Create a hanging zig zag
        Some(&"Zig Zag") => {
            const HORIZONTAL: f32 = 0.05;
            hanging(|side, _, i| (side + if i & 1 != 0 { HORIZONTAL } else { -HORIZONTAL }, 0.0))
        }
        // Create a hanging helix
        Some(&"Helix") => {
            const RADIUS: f32 = 0.05;
            const NUM_CYCLES: f32 = 10.0;
            hanging(|side, fraction, _| {
                let alpha = NUM_CYCLES * 2.0 * JPH_PI * fraction;
                (side + RADIUS * sin(alpha), RADIUS * cos(alpha))
            })
        }
        // Create horizontal bar
        _ => {
            const NUM_VERTICES: u32 = 10;
            let mut vertices = Vec::new();
            for j in 0..2 {
                for i in 0..NUM_VERTICES {
                    let position = Float3::new(if j == 0 { -0.1 } else { 0.1 }, 0.0, 1.0 * i as f32);
                    vertices.push(SVertex::new(position, if i == 0 { 0.0 } else { 1.0 }));
                }
            }
            let strands = [SStrand::new(0, NUM_VERTICES, 0), SStrand::new(NUM_VERTICES, 2 * NUM_VERTICES, 0)];
            (vertices, strands)
        }
    }
}

impl Sample for HairGravityPreloadTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let (vertices, strands) = scene(self.scene);
        let material = Material {
            global_pose: Gradient::new(0.0, 0.0),
            // We're testing gravity preloading, so disable LRA to avoid hitting the stretch limits
            enable_lra: false,
            bend_compliance: 1e-8,
            stretch_compliance: 1e-10,
            bend_compliance_multiplier: Float4::new(1.0, 100.0, 100.0, 1.0), // Non uniform
            grid_velocity_factor: Gradient::new(0.0, 0.0),                   // Don't let the grid affect the simulation
            gravity_preload_factor: 0.0,
            gravity_factor: Gradient::with_fractions(1.0, 0.5, 0.2, 0.8), // Non uniform
            simulation_strands_fraction: 1.0,
            ..Material::default()
        };
        let preloaded = Material { gravity_preload_factor: 1.0, ..material.clone() };
        let mut settings = HairSettings {
            materials: vec![material, preloaded],
            simulation_bounds_padding: Vec3::replicate(1.0),
            ..HairSettings::default()
        };
        settings.init_render_and_simulation_strands(&vertices, &strands)?;
        settings.init()?;
        let mut simulation = Simulation::new(settings, RVec3::zero(), Quat::identity(), layers::MOVING)?;
        simulation.update(0.0, Mat44::identity(), None, &context.system)?;
        self.simulation = Some(simulation);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        if let Some(simulation) = &self.simulation {
            let settings = HairDrawSettings { draw_unloaded_rods: true, ..Default::default() };
            simulation.draw(&settings, context);
        }

        // Update the hair
        if let Some(simulation) = &mut self.simulation {
            simulation.step(params.delta_time, Mat44::identity(), None, &context.system);
        }
    }

    fn record_state(&self, stream: &mut rustyjolt_physics::StateRecorder) -> std::io::Result<()> {
        self.simulation.as_ref().map_or(Ok(()), |simulation| simulation.record(stream))
    }

    fn get_world_scale(&self) -> f32 {
        0.01
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let value = Value::Choice { value: &mut self.scene, names: &SCENES };
        vec![Setting { name: "Select Scene".into(), value, restart: true }]
    }

    fn get_status_string(&self) -> String {
        self.simulation.as_ref().map_or_else(String::new, Simulation::status)
    }
}
