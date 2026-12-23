// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings of hair that are wrong, and streams of them that are cut or changed: an error, never a panic.

use rustyjolt_geometry::IndexedTriangleNoMaterial;
use rustyjolt_math::{Float3, Mat44, UVec4, Vec3};
use rustyjolt_physics::hair::{
    Gradient, GradientSampler, HairError, HairSettings, HairSkinPoint, HairSkinWeight, Material, NO_INFLUENCE, RStrand,
    RVertex, SStrand, SVertex,
};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{ErrorKind, Result};

/// One strand of 3 vertices on a skinned scalp, with the values that `init` calculates.
fn settings() -> HairSettings {
    let mut s = HairSettings {
        sim_vertices: (0..3).map(|i| SVertex::new(Float3::new(i as f32, 0.0, 0.0), 1.0)).collect(),
        sim_strands: vec![SStrand::new(0, 3, 0)],
        render_vertices: vec![RVertex::default(); 2],
        render_strands: vec![RStrand::new(0, 2)],
        scalp_vertices: vec![Float3::new(0.0, 0.0, 0.0), Float3::new(1.0, 0.0, 0.0), Float3::new(0.0, 0.0, 1.0)],
        scalp_triangles: vec![IndexedTriangleNoMaterial::new(0, 1, 2)],
        scalp_inverse_bind_pose: vec![Mat44::identity()],
        scalp_skin_weights: vec![HairSkinWeight { joint_idx: 0, weight: 1.0 }; 3],
        scalp_num_skin_weights_per_vertex: 1,
        materials: vec![Material::default()],
        skin_points: vec![HairSkinPoint::default()],
        neutral_density: vec![0.5; 8],
        grid_size: UVec4::new(2, 2, 2, 0),
        max_vertices_per_strand: 3,
        ..Default::default()
    };
    s.render_vertices[1].influences[0].vertex_index = 2;
    s
}

fn save(s: &HairSettings) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    s.save_binary_state(&mut bytes)?;
    Ok(bytes)
}

fn restore(mut bytes: &[u8]) -> Result<HairSettings> {
    let mut s = settings();
    s.restore_binary_state(&mut StreamIn::without_factory(&mut bytes))?;
    Ok(s)
}

type Change = fn(&mut HairSettings);

#[test]
fn validate_refuses_what_the_shaders_cannot_use() {
    let refused: [Change; 35] = [
        |s| s.materials.clear(),
        |s| {
            s.materials = vec![Material::default(); 257];
            s.sim_strands[0].material_index = 256;
        },
        |s| s.sim_strands.clear(),
        |s| s.sim_strands[0].end_vtx = 4,
        |s| s.sim_strands[0].start_vtx = 4,
        |s| {
            s.sim_strands[0].end_vtx = 1;
            s.render_vertices[1].influences[0].vertex_index = 0;
        },
        |s| {
            s.scalp_triangles.clear();
            s.skin_points.clear();
        },
        |s| s.sim_strands[0].material_index = 1,
        |s| s.sim_vertices[2].position.x = f32::NAN,
        |s| s.sim_vertices[2].position = s.sim_vertices[1].position,
        |s| s.sim_vertices[2].position.x = f32::MAX,
        |s| s.render_vertices[0].position.y = f32::INFINITY,
        |s| s.scalp_vertices[0].z = f32::NAN,
        |s| s.render_strands[0].end_vtx = 3,
        |s| s.render_strands[0].start_vtx = 3,
        |s| s.render_vertices[0].influences[2].vertex_index = 3,
        |s| s.scalp_triangles[0].idx[2] = 3,
        |s| s.grid_size = UVec4::new(1, 2, 2, 0),
        |s| {
            s.grid_size = UVec4::new(1024, 1024, 2, 0);
            s.neutral_density = vec![0.0; 2 << 20];
        },
        // A dispatch of the grid has one thread per value
        |s| s.neutral_density = vec![0.0; 65_535 * 32 + 1],
        |s| s.max_vertices_per_strand = 2,
        |s| s.max_vertices_per_strand = 256,
        |s| s.max_delta_time = -1.0,
        |s| s.max_delta_time = -0.51 / 360.0,
        |s| s.sim_vertices[0].bishop.w = f32::NAN,
        |s| s.sim_vertices[2].omega0.x = f32::INFINITY,
        |s| s.sim_vertices[1].strand_fraction = -0.01,
        |s| s.sim_vertices[1].strand_fraction = f32::NAN,
        |s| s.sim_vertices[1].strand_fraction = 2.0e7,
        |s| s.neutral_density.truncate(7),
        |s| s.skin_points.clear(),
        |s| s.skin_points[0].triangle_index = 1,
        |s| s.scalp_skin_weights[2].joint_idx = 1,
        |s| s.scalp_num_skin_weights_per_vertex = 0,
        |s| s.scalp_skin_weights.truncate(2),
    ];
    assert_eq!(settings().validate(), Ok(()));
    for (index, change) in refused.iter().enumerate() {
        let mut s = settings();
        change(&mut s);
        assert!(matches!(s.validate(), Err(HairError::Invalid(_))), "change {index}");
        // What cannot be restored is not saved
        assert_eq!(save(&s).unwrap_err().kind(), ErrorKind::InvalidData, "change {index}");
    }
    // Without a skin the scalp needs no weights, and without a scalp no skin points
    let others: [Change; 2] = [
        |s| s.scalp_triangles.clear(),
        |s| {
            s.scalp_vertices.clear();
            s.scalp_triangles.clear();
        },
    ];
    for change in others {
        let mut s = settings();
        s.scalp_inverse_bind_pose.clear();
        s.scalp_skin_weights.clear();
        change(&mut s);
        s.skin_points.truncate(s.scalp_triangles.len());
        assert_eq!(s.validate(), Ok(()));
    }
    // Without strands C++ has no position for a render vertex, and no buffers for a skinned scalp
    let mut s = settings();
    s.sim_strands.clear();
    s.scalp_inverse_bind_pose.clear();
    s.render_vertices.iter_mut().for_each(|v| *v = RVertex::default());
    assert!(s.validate().is_err());
    s.render_vertices.clear();
    s.render_strands.clear();
    assert_eq!(s.validate(), Ok(()));
    s.scalp_inverse_bind_pose = settings().scalp_inverse_bind_pose;
    assert!(s.validate().is_err());
    // More strands without a skin point
    let mut s = settings();
    s.sim_strands.push(SStrand::new(0, 3, 0));
    assert!(s.validate().is_err());
    s.skin_points.push(HairSkinPoint::default());
    assert_eq!(s.validate(), Ok(()));
    // Skin weights of a vertex that does not exist
    s.scalp_num_skin_weights_per_vertex = u32::MAX;
    assert!(s.validate().is_err());
    // An influence of a vertex that no strand has
    let mut s = settings();
    s.sim_vertices.push(SVertex::default());
    assert_eq!(s.validate(), Ok(()));
    s.render_vertices[0].influences[1].vertex_index = 3;
    assert!(s.validate().is_err());
    s.render_vertices[0].influences[1].vertex_index = NO_INFLUENCE;
    assert_eq!(s.validate(), Ok(()));
}

#[test]
fn validate_accepts_the_limits() {
    let accepted: [Change; 17] = [
        |s| {
            s.materials = vec![Material::default(); 257];
            s.sim_strands[0].material_index = 255;
        },
        |s| {
            s.sim_vertices = (0..255).map(|i| SVertex::new(Float3::new(i as f32, 0.0, 0.0), 0.0)).collect();
            s.sim_strands = vec![SStrand::new(0, 255, 0)];
            s.max_vertices_per_strand = 255;
        },
        |s| {
            s.sim_strands[0].end_vtx = 2;
            s.render_vertices[1].influences[0].vertex_index = 1;
        },
        |s| s.max_vertices_per_strand = 255,
        |s| {
            s.grid_size = UVec4::new(257, 510, 16, 9);
            s.neutral_density = vec![0.0; 65_535 * 32];
        },
        |s| s.neutral_density.push(0.0),
        |s| s.max_delta_time = f32::NAN,
        // Rounds to no iteration
        |s| s.max_delta_time = -0.49 / 360.0,
        |s| {
            s.max_delta_time = -1.0;
            s.num_iterations_per_second = 0;
        },
        |s| s.sim_vertices[1].strand_fraction = -0.003,
        |s| s.sim_vertices[1].inv_mass = f32::NAN,
        |s| s.scalp_skin_weights[2] = HairSkinWeight { joint_idx: 7, weight: -1.0 },
        |s| s.scalp_skin_weights[2] = HairSkinWeight { joint_idx: 7, weight: f32::NAN },
        |s| s.render_strands.push(RStrand::new(2, 2)),
        // As C++: a long axis, a weight that no vertex has, and weights without joints
        |s| {
            s.grid_size = UVec4::new(2048, 2, 2, 0);
            s.neutral_density = vec![0.0; 8192];
        },
        |s| s.scalp_skin_weights.push(HairSkinWeight { joint_idx: 7, weight: 1.0 }),
        |s| {
            s.scalp_inverse_bind_pose.clear();
            s.scalp_skin_weights.truncate(2);
        },
    ];
    for (index, change) in accepted.iter().enumerate() {
        let mut s = settings();
        change(&mut s);
        assert_eq!(s.validate(), Ok(()), "change {index}");
    }
}

#[test]
fn stream() {
    let bytes = save(&settings()).unwrap();
    assert_eq!(save(&restore(&bytes).unwrap()).unwrap(), bytes);
    for length in 0..bytes.len() {
        assert_eq!(restore(&bytes[..length]).unwrap_err().kind(), ErrorKind::UnexpectedEof, "{length}");
    }
    // Any 4 bytes changed: an error, or settings that can be saved and restored again
    for at in 0..bytes.len() - 3 {
        for word in [0, 1, 2, 3, 255, 256, 1025, 0x7f80_0000, 0x7fc0_0000, 0x8000_0000, u32::MAX] {
            let mut changed = bytes.clone();
            changed[at..at + 4].copy_from_slice(&word.to_le_bytes());
            if let Ok(s) = restore(&changed) {
                restore(&save(&s).unwrap()).unwrap();
            }
        }
    }
}

#[test]
fn stream_without_calculated_members() {
    // As C++ saves it before `init`: nothing is checked, `init` does that
    let mut s = settings();
    s.skin_points.clear();
    s.neutral_density.clear();
    s.max_vertices_per_strand = 0;
    s.sim_strands[0].end_vtx = 100;
    s.density_scale = 2.0;
    s.simulation_bounds.min = Vec3::new(1.0, 2.0, 3.0);
    let bytes = save(&s).unwrap();
    let restored = restore(&bytes).unwrap();
    assert_eq!(save(&restored).unwrap(), bytes);
    assert_eq!(restored.simulation_bounds, s.simulation_bounds);
    assert!(restored.validate().is_err());
    // Each of the calculated lists is enough for a check
    for change in [
        (|s| s.skin_points.push(HairSkinPoint::default())) as Change,
        |s| s.neutral_density.push(1.0),
        |s| s.max_vertices_per_strand = 1,
    ] {
        let mut s = s.clone();
        change(&mut s);
        assert_eq!(save(&s).unwrap_err().kind(), ErrorKind::InvalidData);
    }
}

#[test]
fn validate_and_values_as_cpp() {
    // `std::min` and `std::max` of C++ give the first value when both are equal
    let sampler = GradientSampler::new(&Gradient::new(0.0, -0.0)).to_float4();
    assert_eq!([sampler.z.to_bits(), sampler.w.to_bits()], [0, 0]);
    // With collision a material is always simulated
    let material = Material { global_pose: Gradient::constant(1.0), ..Default::default() };
    assert!(!material.global_pose_only());
}
