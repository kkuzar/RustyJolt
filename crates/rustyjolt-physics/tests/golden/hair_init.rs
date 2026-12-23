// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the members that `HairSettings::init` calculates and the buffers with C++. See `oracle/src/PhysHairInit.cpp`.

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::{ComputeBuffer, ComputeSystem};
use rustyjolt_geometry::IndexedTriangleNoMaterial;
use rustyjolt_math::{Float3, Float4, Mat44, UVec4, Vec3};
use rustyjolt_physics::hair::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

fn f3(i: &mut In) -> Float3 {
    let [x, y, z] = i.f32s();
    Float3::new(x, y, z)
}

fn mat(i: &mut In) -> Mat44 {
    Mat44::load_float4x4(&std::array::from_fn(|_| {
        let [x, y, z, w] = i.f32s();
        Float4::new(x, y, z, w)
    }))
}

fn list<T>(i: &mut In, mut item: impl FnMut(&mut In) -> T) -> Vec<T> {
    (0..i.u32()).map(|_| item(i)).collect()
}

fn settings(i: &mut In) -> HairSettings {
    let materials = list(i, |i| {
        let [min, max, min_fraction, max_fraction] = i.f32s();
        let gravity_factor = Gradient::with_fractions(min, max, min_fraction, max_fraction);
        let bend_compliance = i.f32();
        let [x, y, z, w] = i.f32s();
        Material {
            gravity_factor,
            bend_compliance,
            bend_compliance_multiplier: Float4::new(x, y, z, w),
            stretch_compliance: i.f32(),
            gravity_preload_factor: i.f32(),
            ..Default::default()
        }
    });
    let sim_vertices = list(i, |i| {
        let (position, inv_mass, length) = (f3(i), i.f32(), i.f32());
        let [x, y, z, w] = i.f32s();
        SVertex { length, omega0: Float4::new(x, y, z, w), ..SVertex::new(position, inv_mass) }
    });
    let sim_strands = list(i, |i| SStrand::new(i.u32(), i.u32(), i.u32()));
    let scalp_vertices = list(i, f3);
    let scalp_triangles = list(i, |i| IndexedTriangleNoMaterial::new(i.u32(), i.u32(), i.u32()));
    let grid_size = UVec4::new(i.u32(), i.u32(), i.u32(), 0);
    let simulation_bounds_padding = Vec3::from(f3(i));
    let initial_gravity = Vec3::from(f3(i));
    let scalp_inverse_bind_pose = list(i, mat);
    let scalp_num_skin_weights_per_vertex = i.u32();
    let scalp_skin_weights = list(i, |i| SkinWeight { joint_idx: i.u32(), weight: i.f32() });
    let neutral_density = list(i, |i| i.f32());
    let render_vertices = list(i, |i| RVertex {
        position: f3(i),
        influences: std::array::from_fn(|_| SVertexInfluence {
            vertex_index: i.u32(),
            relative_position: f3(i),
            weight: i.f32(),
        }),
    });
    HairSettings {
        materials,
        sim_vertices,
        sim_strands,
        scalp_vertices,
        scalp_triangles,
        grid_size,
        simulation_bounds_padding,
        initial_gravity,
        scalp_inverse_bind_pose,
        scalp_num_skin_weights_per_vertex,
        scalp_skin_weights,
        neutral_density,
        render_vertices,
        ..Default::default()
    }
}

fn put3(o: &mut Out, v: Float3) {
    o.f32s(&[v.x, v.y, v.z]);
}

fn put4(o: &mut Out, v: Float4) {
    o.f32s(&[v.x, v.y, v.z, v.w]);
}

/// The words of a buffer. The CPU system can read each of its buffers back.
fn words(buffer: &Arc<dyn ComputeBuffer>) -> Vec<u32> {
    buffer.create_read_back_buffer().unwrap().read_words().unwrap()
}

/// All that `init` writes.
fn computed(s: &HairSettings) -> String {
    format!(
        "{:?}",
        (
            (&s.sim_vertices, &s.skin_points, &s.render_vertices),
            (s.simulation_bounds, &s.neutral_density, s.density_scale, s.max_vertices_per_strand),
        )
    )
}

fn init(system: &dyn ComputeSystem, i: &mut In, o: &mut Out) {
    let mut s = settings(i);
    let added_to_density = !s.neutral_density.is_empty();
    let mut max_dist_sq = 0.0;
    for _ in 0..i.u32() {
        max_dist_sq = s.init().unwrap();
    }
    if !added_to_density && !s.skin_points.is_empty() {
        let once = computed(&s);
        s.init().unwrap();
        assert_eq!(computed(&s), once, "init twice");
    }
    let s = Arc::new(s);
    let b = s.init_compute(system).unwrap();

    o.f32(max_dist_sq);
    for v in &s.sim_vertices {
        put3(o, v.position);
        o.f32s(&[v.length, v.strand_fraction]);
        put4(o, v.bishop);
        put4(o, v.omega0);
    }
    o.u32(s.skin_points.len() as u32);
    for p in &s.skin_points {
        o.u32(p.triangle_index);
        o.f32s(&[p.u, p.v]);
        o.u32(p.to_bishop);
    }
    for inf in s.render_vertices.iter().flat_map(|v| &v.influences) {
        o.u32(inf.vertex_index);
        put3(o, inf.relative_position);
        o.f32(inf.weight);
    }
    put3(o, s.simulation_bounds.min.store_float3());
    put3(o, s.simulation_bounds.max.store_float3());
    o.u32(s.neutral_density.len() as u32);
    o.f32s(&s.neutral_density);
    o.f32(s.density_scale);
    o.u32(s.max_vertices_per_strand);

    let optional = [&b.scalp_vertices, &b.scalp_triangles, &b.scalp_skin_weights, &b.skin_points];
    let others = [&b.strand_vertex_counts, &b.strand_material_index, &b.neutral_density, &b.svertex_influences];
    for buffer in optional.map(Option::as_ref).into_iter().chain(others.map(Some)) {
        o.bool(buffer.is_some());
        if let Some(buffer) = buffer {
            let words = words(buffer);
            o.u32(words.len() as u32);
            o.u32s(&words);
        }
    }

    let [position, bishop, omega0, length, fixed, fraction] = [
        &b.vertices_position,
        &b.vertices_bishop,
        &b.vertices_omega0,
        &b.vertices_length,
        &b.vertices_fixed,
        &b.vertices_strand_fraction,
    ]
    .map(words);
    o.u32(b.vertices_position.get_size() as u32);
    o.u32(fixed.len() as u32);
    o.u32(fraction.len() as u32);
    let num_strands = s.sim_strands.len();
    for (strand_idx, strand) in s.sim_strands.iter().enumerate() {
        for v in 0..s.max_vertices_per_strand as usize {
            let idx = strand_idx + v * num_strands;
            let is_fixed = (fixed[idx >> 5] >> (idx & 31)) & 1;
            let byte = (fraction[idx >> 2] >> (8 * (idx & 3))) & 0xff;
            let real = [
                position[3 * idx],
                position[3 * idx + 1],
                position[3 * idx + 2],
                bishop[idx],
                omega0[idx],
                length[idx],
                is_fixed,
                byte,
            ];
            if v < strand.vertex_count() as usize {
                o.u32s(&real);
            } else {
                // Not in C++
                assert_eq!(real, [0, 0, 0, 0, 0, 0, 1, 0], "an unused place");
            }
        }
    }

    if !s.scalp_inverse_bind_pose.is_empty() {
        let joint_to_hair = mat(i);
        let joints: Vec<_> = s.scalp_inverse_bind_pose.iter().map(|_| mat(i)).collect();
        for m in s.prepare_for_scalp_skinning(joint_to_hair, &joints) {
            m.store_float4x4().into_iter().for_each(|c| put4(o, c));
        }
        for v in s.skin_scalp_vertices(joint_to_hair, &joints) {
            put3(o, v.store_float3());
        }
    }
}

/// Influences of vertices that are in no strand. Their frames are no rotations, and often a second `init` follows.
fn influences(system: &dyn ComputeSystem, i: &mut In, o: &mut Out) {
    let mut sim_vertices = vec![SVertex::new(Float3::default(), 0.0), SVertex::new(Float3::new(0.0, 1.0, 0.0), 1.0)];
    for _ in 0..4 {
        let position = f3(i);
        let [x, y, z, w] = i.f32s();
        sim_vertices.push(SVertex { bishop: Float4::new(x, y, z, w), ..SVertex::new(position, 1.0) });
    }
    let render_vertices = (0..6)
        .map(|_| RVertex {
            position: f3(i),
            influences: std::array::from_fn(|_| SVertexInfluence { vertex_index: i.u32(), ..Default::default() }),
        })
        .collect();
    let mut s = HairSettings {
        materials: vec![Material::default()],
        sim_vertices,
        sim_strands: vec![SStrand::new(0, 2, 0)],
        grid_size: UVec4::new(2, 2, 2, 0),
        simulation_bounds_padding: Vec3::replicate(0.1),
        render_vertices,
        ..Default::default()
    };
    for _ in 0..i.u32() {
        s.init().unwrap();
    }
    let mut influences = s.render_vertices.iter().flat_map(|v| &v.influences);
    for inf in influences.clone() {
        o.u32(inf.vertex_index);
        put3(o, inf.relative_position);
        o.f32(inf.weight);
    }
    // Here C++ reads out of range
    let without_strand = influences.any(|inf| inf.vertex_index != NO_INFLUENCE && inf.vertex_index >= 2);
    assert_eq!(Arc::new(s).init_compute(system).is_err(), without_strand);
}

#[test]
fn golden_hair_init() {
    let system = ComputeSystemCPU::default();
    let golden = Golden::load("phys.hair_init");
    golden.check("init", |i, o| init(&system, i, o));
    golden.check("influences", |i, o| influences(&system, i, o));
}

/// What only `init` can see in the inputs is an error too. C++ calculates NaN, or reads out of range.
#[test]
fn init_rejects_what_has_no_frame() {
    let p = |x, y| Float3::new(x, y, 0.0);
    let groom = |scalp_vertices: [Float3; 3], tip: Float3| HairSettings {
        materials: vec![Material::default()],
        sim_vertices: vec![SVertex::new(p(0.0, 1.0), 0.0), SVertex::new(tip, 1.0)],
        sim_strands: vec![SStrand::new(0, 2, 0)],
        scalp_vertices: scalp_vertices.to_vec(),
        scalp_triangles: vec![IndexedTriangleNoMaterial::new(0, 1, 2)],
        ..Default::default()
    };
    let scalp = [p(0.0, 0.0), p(1.0, 0.0), Float3::new(0.0, 0.0, 1.0)];
    assert_eq!(groom(scalp, p(0.0, 2.0)).init().unwrap(), 1.0);
    // A triangle without an area, and a root that moves onto the next vertex
    assert!(groom([p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0)], p(0.0, 2.0)).init().is_err());
    assert!(groom(scalp, p(0.0, 0.0)).init().is_err());

    // A gravity preload that takes the whole length of the rod away
    let mut s = groom(scalp, p(0.0, 2.0));
    s.scalp_triangles.clear();
    s.materials[0] = Material {
        gravity_factor: Gradient::new(1.0, 1.0),
        gravity_preload_factor: 1.0,
        stretch_compliance: 1.0,
        ..Default::default()
    };
    s.initial_gravity = Vec3::new(0.0, 0.5, 0.0);
    assert!(s.init().is_ok());
    s.initial_gravity = Vec3::new(0.0, 1.0, 0.0);
    assert!(s.init().is_err());
}

/// `init` keeps what it does not calculate. A second one gives the same bits where C++ would read out of range, also with
/// a smaller scalp.
#[test]
fn init_again() {
    let mut s = HairSettings {
        materials: vec![Material::default()],
        sim_vertices: [1.0, 2.0, 3.0].map(|y| SVertex::new(Float3::new(2.0, y, 0.0), 1.0)).to_vec(),
        sim_strands: vec![SStrand::new(0, 3, 0)],
        scalp_vertices: [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (2.0, 0.0), (3.0, 0.0), (2.0, 1.0)]
            .map(|(x, z)| Float3::new(x, 0.0, z))
            .to_vec(),
        scalp_triangles: vec![IndexedTriangleNoMaterial::new(0, 1, 2), IndexedTriangleNoMaterial::new(3, 4, 5)],
        ..Default::default()
    };
    s.sim_vertices[2].length = 5.0;
    s.sim_vertices[2].omega0 = Float4::new(1.0, 0.0, 0.0, 0.0);
    s.init().unwrap();
    assert_eq!(s.skin_points[0].triangle_index, 1);
    assert_eq!((s.sim_vertices[2].length, s.sim_vertices[2].omega0), (5.0, Float4::new(1.0, 0.0, 0.0, 0.0)));

    let once = computed(&s);
    s.init().unwrap();
    assert_eq!(computed(&s), once);

    // The triangle of the skin point is gone
    s.scalp_triangles.truncate(1);
    s.init().unwrap();
    assert_eq!((s.skin_points.len(), s.skin_points[0].triangle_index), (1, 0));
    Arc::new(s.clone()).init_compute(&ComputeSystemCPU::default()).unwrap();

    // Without a scalp there are no skin points, and C++ adds the density again
    s.scalp_triangles.clear();
    s.init().unwrap();
    let density = s.neutral_density.clone();
    s.init().unwrap();
    assert!(s.skin_points.is_empty());
    assert_eq!(s.neutral_density, density.iter().map(|d| 2.0 * d).collect::<Vec<_>>());
}

/// Rods of which the squared length is denormal have a frame in C++, one of which it is zero does not.
#[test]
fn init_of_very_short_rods() {
    let groom = |length: f32| HairSettings {
        materials: vec![Material::default()],
        sim_vertices: [0.0, 1.0, 2.0].map(|i| SVertex::new(Float3::new(i * length, i * length, 0.0), 1.0)).to_vec(),
        sim_strands: vec![SStrand::new(0, 3, 0)],
        ..Default::default()
    };
    assert!(groom(1.0e-21).init().is_ok());
    assert!(groom(1.0e-30).init().is_err());
}

/// C++ visits the second child of a node only when it is strictly closer than the closest triangle. Here triangles
/// overlap, and a visit at the same distance finds triangle 2, closer by rounding only.
#[test]
fn init_takes_the_triangle_of_the_tree_order() {
    let points: [(f32, f32); 8] = [
        (0.25, 0.25),
        (0.125, 0.0),
        (1.75, 0.75),
        (0.875, 0.5),
        (1.125, 0.375),
        (0.75, 1.625),
        (0.25, 1.625),
        (1.625, 0.5),
    ];
    let triangles = [[5, 0, 2], [5, 0, 2], [7, 4, 5], [1, 4, 3], [5, 7, 0], [2, 5, 7], [2, 3, 7], [0, 6, 2], [5, 3, 4]];
    let mut s = HairSettings {
        materials: vec![Material::default()],
        sim_vertices: vec![
            SVertex::new(Float3::new(1.2, 0.3, 0.5), 0.0),
            SVertex::new(Float3::new(1.2, 1.0, 0.5), 1.0),
        ],
        sim_strands: vec![SStrand::new(0, 2, 0)],
        scalp_vertices: points.map(|(x, z)| Float3::new(x, 0.0, z)).to_vec(),
        scalp_triangles: triangles.map(|[a, b, c]| IndexedTriangleNoMaterial::new(a, b, c)).to_vec(),
        ..Default::default()
    };
    s.init().unwrap();
    assert_eq!(s.skin_points[0].triangle_index, 6);
}

/// C++ visits also the first child of a node only when it is strictly closer than the closest triangle. Here a visit at the
/// same distance finds triangle 18, closer by rounding only.
#[test]
fn init_skips_a_first_child_at_the_same_distance() {
    let points = [
        (0.75, 0.0, 0.75),
        (0.25, 0.125, 0.125),
        (0.0, 0.25, 0.875),
        (1.125, 0.25, 1.625),
        (0.25, 0.25, 1.5),
        (1.125, 0.25, 1.625),
    ];
    let triangles = [
        [3, 1, 0],
        [2, 3, 1],
        [0, 4, 1],
        [4, 0, 1],
        [5, 2, 0],
        [2, 3, 0],
        [5, 2, 0],
        [4, 2, 3],
        [1, 2, 3],
        [3, 4, 5],
        [0, 4, 5],
        [4, 2, 1],
        [4, 3, 1],
        [5, 4, 1],
        [4, 0, 3],
        [4, 3, 5],
        [1, 5, 0],
        [0, 4, 5],
        [2, 5, 3],
        [0, 5, 2],
        [5, 0, 4],
        [0, 4, 3],
    ];
    let root = Float3::new(-0.4, 0.70000005, 0.79999995);
    let mut s = HairSettings {
        materials: vec![Material::default()],
        sim_vertices: vec![SVertex::new(root, 0.0), SVertex::new(Float3::new(root.x, root.y + 3.0, root.z), 1.0)],
        sim_strands: vec![SStrand::new(0, 2, 0)],
        scalp_vertices: points.map(|(x, y, z)| Float3::new(x, y, z)).to_vec(),
        scalp_triangles: triangles.map(|[a, b, c]| IndexedTriangleNoMaterial::new(a, b, c)).to_vec(),
        ..Default::default()
    };
    s.init().unwrap();
    assert_eq!(s.skin_points[0].triangle_index, 11);
}

/// Without strands `init` calculates the grid and the influences. The numbers are the results of C++.
#[test]
fn init_without_strands() {
    let p = Float3::new;
    let mut s = HairSettings {
        sim_vertices: vec![SVertex::new(p(0.0, 0.0, 0.0), 1.0), SVertex::new(p(0.3, 1.0, 0.0), 0.5)],
        scalp_vertices: vec![p(-1.0, 0.0, -1.0), p(-1.0, 0.0, 1.0), p(1.0, 0.0, 0.0)],
        scalp_triangles: vec![IndexedTriangleNoMaterial::new(0, 1, 2)],
        render_vertices: vec![RVertex { position: p(0.3, 0.5, 0.1), ..Default::default() }],
        grid_size: UVec4::new(2, 2, 2, 0),
        ..Default::default()
    };
    s.render_vertices[0].influences[0].vertex_index = 0;
    s.render_vertices[0].influences[1].vertex_index = 1;
    assert_eq!(s.init().unwrap(), 0.0);
    assert!(s.skin_points.is_empty() && s.max_vertices_per_strand == 0);
    let density = [0, 0, 0, 0, 0x3f00_0000, 0x3eaa_aaab, 0x3dcc_ccce, 0x4004_4444];
    assert_eq!(s.neutral_density.iter().map(|d| d.to_bits()).collect::<Vec<_>>(), density);
    assert_eq!(s.density_scale.to_bits(), 0x3ef7_bdf0);
    let influences = s.render_vertices[0].influences.map(|i| (i.vertex_index, i.weight.to_bits()));
    assert_eq!(influences, [(1, 0x3f09_7e9c), (0, 0x3eed_02c9), (NO_INFLUENCE, 0)]);
}
