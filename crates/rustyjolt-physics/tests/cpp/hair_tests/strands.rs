// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// `TestHairResample` and `TestHairInitRenderAndSimulationStrands`
use super::common::{add_strand, create_material};
use crate::common::{Approx, assert_approx};
use rustyjolt_math::{Float3, Quat, Vec3};
use rustyjolt_physics::hair::{HairSettings, Material, SStrand, SVertex};

// CPP: HairTests::TestHairResample
#[test]
fn test_hair_resample() {
    let vertices = [
        // L shaped strand with length 2
        SVertex::new(Float3::new(0.0, 0.0, 0.0), 0.0),
        SVertex::new(Float3::new(1.0, 0.0, 0.0), 1.0),
        SVertex::new(Float3::new(1.0, 1.0, 0.0), 1.0),
        // Straight strand with length 3
        SVertex::new(Float3::new(0.0, 0.0, 5.0), 0.0),
        SVertex::new(Float3::new(0.0, -3.0, 5.0), 1.0),
    ];
    let mut strands = [SStrand::new(0, 3, 0), SStrand::new(3, 5, 1)];

    let vertices = HairSettings::resample(&vertices, &mut strands, 5).unwrap();

    assert_eq!(strands, [SStrand::new(0, 5, 0), SStrand::new(5, 10, 1)]);
    assert_eq!(vertices.len(), 10);

    // Vertices should be evenly spaced along the strand
    let expected = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.5, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 0.5, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 5.0),
        Vec3::new(0.0, -0.75, 5.0),
        Vec3::new(0.0, -1.5, 5.0),
        Vec3::new(0.0, -2.25, 5.0),
        Vec3::new(0.0, -3.0, 5.0),
    ];
    // Inverse mass is interpolated and then rounded to 0 or 1
    let expected_inv_mass = [0.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    for ((vertex, position), inv_mass) in vertices.iter().zip(expected).zip(expected_inv_mass) {
        assert_approx!(Vec3::from(vertex.position), position, 1.0e-5);
        assert_eq!(vertex.inv_mass, inv_mass);
    }
    assert_approx!(strands[0].measure_length(&vertices), 2.0, 1.0e-5);
    assert_approx!(strands[1].measure_length(&vertices), 3.0, 1.0e-5);
}

// CPP: HairTests::TestHairInitRenderAndSimulationStrands
#[test]
fn test_hair_init_render_and_simulation_strands() {
    let m0 = Material { simulation_strands_fraction: 0.5, ..create_material() };
    // Should still result in 1 simulated strand
    let m1 = Material { simulation_strands_fraction: 0.0, ..create_material() };

    // Create interleaved strands for 2 materials
    let (mut vertices, mut strands) = (Vec::new(), Vec::new());
    let delta = Vec3::new(0.0, -0.1, 0.0);
    for (x, z, num_vertices, material) in
        [(0.0, 0.0, 5, 0), (0.0, 1.0, 4, 1), (0.1, 0.0, 5, 0), (0.2, 0.0, 5, 0), (0.1, 1.0, 4, 1), (0.3, 0.0, 5, 0)]
    {
        add_strand(&mut vertices, &mut strands, Vec3::new(x, 0.0, z), delta, num_vertices, material);
    }

    let mut settings = HairSettings { materials: vec![m0, m1], ..Default::default() };
    settings.init_render_and_simulation_strands(&vertices, &strands).unwrap();

    // All strands should be rendered
    assert_eq!(settings.render_strands.len(), strands.len());
    for (render, strand) in settings.render_strands.iter().zip(&strands) {
        assert_eq!((render.start_vtx, render.end_vtx), (strand.start_vtx, strand.end_vtx));
    }
    assert_eq!(settings.render_vertices.len(), vertices.len());
    for (render, vertex) in settings.render_vertices.iter().zip(&vertices) {
        assert_eq!(render.position, vertex.position);
    }

    // Check the number of simulated strands per material
    let mut num_simulated = [0; 2];
    for s in &settings.sim_strands {
        num_simulated[s.material_index as usize] += 1;
    }
    assert_eq!(num_simulated, [2, 1]);

    // Each simulated strand should be a copy of an input strand with the same material
    for s in &settings.sim_strands {
        let mut found = false;
        for input in &strands {
            if input.material_index == s.material_index
                && input.vertex_count() == s.vertex_count()
                && vertices[input.start_vtx as usize].position == settings.sim_vertices[s.start_vtx as usize].position
            {
                found = true;
                for v in 0..s.vertex_count() {
                    let sim = &settings.sim_vertices[(s.start_vtx + v) as usize];
                    let original = &vertices[(input.start_vtx + v) as usize];
                    assert_eq!(sim.position, original.position);
                    assert_eq!(sim.inv_mass, original.inv_mass);
                }
            }
        }
        assert!(found);
    }

    // Each render vertex should be attached to the closest vertex of a simulated strand with the same material
    for input in &strands {
        for v in input.start_vtx..input.end_vtx {
            let sim_vtx = settings.render_vertices[v as usize].influences[0].vertex_index;
            assert!((sim_vtx as usize) < settings.sim_vertices.len());
            let sim_strand =
                settings.sim_strands.iter().find(|s| sim_vtx >= s.start_vtx && sim_vtx < s.end_vtx).unwrap();
            assert_eq!(sim_strand.material_index, input.material_index);
            // All strands are parallel, so the vertex at the same height is the closest
            assert_eq!(sim_vtx - sim_strand.start_vtx, v - input.start_vtx);
        }
    }

    // No scalp
    assert_eq!(settings.init().unwrap(), 0.0);
    for rv in &settings.render_vertices {
        // Weights should be normalized
        let total_weight: f32 = rv.influences.iter().map(|influence| influence.weight).sum();
        assert_approx!(total_weight, 1.0);

        // The position relative to the simulated vertex should rotate back to the original offset
        let inf = &rv.influences[0];
        let sv = &settings.sim_vertices[inf.vertex_index as usize];
        assert_approx!(
            Quat::from(sv.bishop) * Vec3::from(inf.relative_position),
            Vec3::from(rv.position) - Vec3::from(sv.position),
            1.0e-5
        );
    }
}
