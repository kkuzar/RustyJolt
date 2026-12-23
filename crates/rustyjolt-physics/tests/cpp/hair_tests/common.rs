// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The functions of `HairTests.cpp` that make hair. `rustyjolt-compute-wgpu` includes this file too.

use rustyjolt_math::Vec3;
use rustyjolt_physics::hair::{Gradient, HairSettings, Material, SStrand, SVertex};
use std::sync::Arc;

/// Adds a straight strand from `root`. The root is fixed.
pub fn add_strand(
    vertices: &mut Vec<SVertex>,
    strands: &mut Vec<SStrand>,
    root: Vec3,
    delta: Vec3,
    num_vertices: u32,
    material_index: u32,
) {
    let start = vertices.len() as u32;
    for i in 0..num_vertices {
        let position = (root + i as f32 * delta).store_float3();
        vertices.push(SVertex::new(position, if i == 0 { 0.0 } else { 1.0 }));
    }
    strands.push(SStrand::new(start, start + num_vertices, material_index));
}

/// A soft material. All strands are simulated, and nothing pulls them to the modeled pose.
pub fn create_material() -> Material {
    Material {
        simulation_strands_fraction: 1.0,
        global_pose: Gradient::constant(0.0),
        gravity_factor: Gradient::constant(1.0),
        bend_compliance: 1.0e-4,
        ..Default::default()
    }
}

/// Settings after `init`. `configure` can change them before that.
pub fn create_settings(
    vertices: &[SVertex],
    strands: &[SStrand],
    materials: Vec<Material>,
    configure: impl FnOnce(&mut HairSettings),
) -> Arc<HairSettings> {
    let mut settings = HairSettings { materials, ..Default::default() };
    configure(&mut settings);
    settings.init_render_and_simulation_strands(vertices, strands).unwrap();
    settings.init().unwrap();
    Arc::new(settings)
}

/// Settings with one strand along the x axis. C++ uses 10 vertices with a distance of 0.05.
pub fn create_horizontal_strand(
    material: Material,
    num_vertices: u32,
    spacing: f32,
    configure: impl FnOnce(&mut HairSettings),
) -> Arc<HairSettings> {
    let (mut vertices, mut strands) = (Vec::new(), Vec::new());
    add_strand(&mut vertices, &mut strands, Vec3::zero(), Vec3::new(spacing, 0.0, 0.0), num_vertices, 0);
    create_settings(&vertices, &strands, vec![material], configure)
}
