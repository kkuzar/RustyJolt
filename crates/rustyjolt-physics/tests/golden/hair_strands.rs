// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the selection and the resampling of strands with C++. See `oracle/src/PhysHairStrands.cpp`.

use rustyjolt_math::Float3;
use rustyjolt_physics::hair::{HairSettings, Material, NO_INFLUENCE, SStrand, SVertex};
use rustyjolt_testkit::{Golden, In, Out};

fn write_strand(o: &mut Out, s: &SStrand) {
    o.u32s(&[s.start_vtx, s.end_vtx, s.material_index]);
}

fn write_vertices(o: &mut Out, vertices: &[SVertex]) {
    o.u32(vertices.len() as u32);
    for v in vertices {
        let p = v.position;
        o.f32s(&[p.x, p.y, p.z, v.inv_mass, v.length, v.strand_fraction]);
    }
}

/// The strands of the oracle, which records their number, sizes and vertices.
fn groom(i: &mut In, num_strands: i32) -> (Vec<SVertex>, Vec<SStrand>) {
    let (mut vertices, mut strands) = (Vec::new(), Vec::new());
    for s in 0..num_strands {
        while i.i32() == 0 {
            vertices.push(SVertex::new(Float3::default(), 1.0));
        }
        let start = vertices.len() as u32;
        let n = i.i32();
        for v in 0..n {
            let [x, y, z]: [i32; 3] = std::array::from_fn(|_| i.i32());
            let mut position = Float3::new(x as f32 * 0.25, y as f32 * 0.25, z as f32 * 0.25);
            if i.i32() == 0 {
                let [x, y, z] = i.f32s();
                position = Float3::new(x, y, z);
            }
            if v == 1 && vertices.last().is_some_and(|previous: &SVertex| previous.position == position) {
                position.x += 0.125;
            }
            let mut vertex = SVertex::new(position, 0.25 * i.i32() as f32);
            vertex.length = i.f32();
            vertex.strand_fraction = i.f32();
            vertices.push(vertex);
        }
        strands.push(SStrand::new(start, vertices.len() as u32, s as u32));
        if n == 1 {
            let mut next = vertices[vertices.len() - 1].position;
            next.x += 0.125;
            vertices.push(SVertex::new(next, 1.0));
        }
    }
    (vertices, strands)
}

/// As in `oracle/src/PhysHairStrands.cpp`. A local record can have more, with `std::shuffle` of libc++.
const MAX_STRANDS_PER_MATERIAL: i32 = 1;

#[test]
fn hair_strands() {
    let golden = Golden::load("phys.hair_strands");

    golden.check("resample", |i, o| {
        let num_strands = i.i32();
        let (vertices, mut strands) = groom(i, num_strands);
        // The first number selects the range of the second one
        i.i32();
        let n = i.i32() as u32;
        let resampled = HairSettings::resample(&vertices, &mut strands, n).unwrap();
        write_vertices(o, &resampled);
        for s in &strands {
            write_strand(o, s);
        }
    });

    golden.check("init", |i, o| {
        let num_materials = i.i32();
        let materials = (0..num_materials)
            .map(|_| {
                let fraction = [0.0, 0.1, 0.5, 1.0, -0.0, -0.5][i.i32() as usize];
                let fraction: f32 = if MAX_STRANDS_PER_MATERIAL > 1 { f32::abs(fraction) } else { fraction };
                Material { simulation_strands_fraction: fraction, ..Default::default() }
            })
            .collect();
        let mut settings = HairSettings { materials, ..Default::default() };
        let num_strands = i.i32();
        let (vertices, mut strands) = groom(i, num_strands);
        for (s, strand) in strands.iter_mut().enumerate() {
            strand.material_index =
                if MAX_STRANDS_PER_MATERIAL == 1 { (num_materials - 1 - s as i32) as u32 } else { i.i32() as u32 };
        }
        settings.init_render_and_simulation_strands(&vertices, &strands).unwrap();

        o.u32(settings.render_vertices.len() as u32);
        for v in &settings.render_vertices {
            o.f32s(&[v.position.x, v.position.y, v.position.z]);
            for influence in &v.influences {
                o.u32(influence.vertex_index);
                o.f32s(&[influence.relative_position.x, influence.weight]);
            }
        }
        for s in &settings.render_strands {
            o.u32s(&[s.start_vtx, s.end_vtx]);
        }
        write_vertices(o, &settings.sim_vertices);
        o.u32(settings.sim_strands.len() as u32);
        for s in &settings.sim_strands {
            write_strand(o, s);
        }
    });
}

/// The last vertex of a simulated strand without vertices is number -1 in C++, which wraps, so the search for the closest
/// strand reads the vertices of the next strands and selects the empty one.
#[test]
fn an_empty_strand_is_the_closest() {
    let vertices = [0.0, 1.0, 0.0, 1.0, 4.0, 5.0].map(|y| SVertex::new(Float3::new(0.0, y, 0.0), 1.0));
    let strands = [SStrand::new(0, 0, 0), SStrand::new(0, 2, 0), SStrand::new(2, 4, 0), SStrand::new(4, 6, 0)];
    let mut settings = HairSettings {
        materials: vec![Material { simulation_strands_fraction: 0.75, ..Default::default() }],
        ..Default::default()
    };
    settings.init_render_and_simulation_strands(&vertices, &strands).unwrap();
    let simulated: Vec<_> = settings.sim_strands.iter().map(|s| (s.start_vtx, s.end_vtx)).collect();
    assert_eq!(simulated, [(0, 0), (0, 2), (2, 4)]);
    // The second strand is attached to the empty one, which has no vertex for it
    let influences: Vec<_> = settings.render_vertices.iter().map(|v| v.influences[0].vertex_index).collect();
    assert_eq!(influences, [NO_INFLUENCE, NO_INFLUENCE, 0, 1, 2, 3]);
}

/// C++ then only copies the vertices to the render vertices. It needs no material for that.
#[test]
fn no_strands() {
    let mut settings = HairSettings::default();
    settings.init_render_and_simulation_strands(&[SVertex::new(Float3::new(1.0, 2.0, 3.0), 1.0)], &[]).unwrap();
    assert_eq!(settings.render_vertices.len(), 1);
    assert_eq!(settings.render_vertices[0].position, Float3::new(1.0, 2.0, 3.0));
    assert_eq!(settings.render_vertices[0].influences[0].vertex_index, NO_INFLUENCE);
    assert!(settings.render_strands.is_empty() && settings.sim_strands.is_empty() && settings.sim_vertices.is_empty());
}

/// C++ has no limit here, only in `InitCompute` and only for the materials of strands.
#[test]
fn more_than_256_materials() {
    let vertices = [0.0, 1.0].map(|y| SVertex::new(Float3::new(0.0, y, 0.0), 1.0));
    for material_index in [255, 256] {
        let mut settings = HairSettings { materials: vec![Material::default(); 257], ..Default::default() };
        settings.init_render_and_simulation_strands(&vertices, &[SStrand::new(0, 2, material_index)]).unwrap();
        settings.init().unwrap();
        assert_eq!(settings.sim_strands[0].material_index, material_index);
        assert_eq!(settings.validate().is_ok(), material_index == 255);
    }
}
