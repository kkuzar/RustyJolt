// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the shaders that move the hair with the head with C++. See `oracle/src/PhysHairShadersPose.cpp`.

use rustyjolt_compute::cpu::{CpuShader, EBindingType, Slot, Slots, Threads};
use rustyjolt_physics::hair::shaders::*;
use rustyjolt_testkit::{Golden, In, Out};

/// Reads `sizes[b]` words for the binding `b`, runs one group of threads and records all words of the RW buffers.
fn run(i: &mut In, o: &mut Out, shader: CpuShader, sizes: &[usize]) {
    assert_eq!(sizes.len(), shader.bindings.len(), "{}", shader.name);
    let mut buffers: Vec<Vec<u32>> = sizes.iter().map(|&size| (0..size).map(|_| i.u32()).collect()).collect();
    let slots = shader.bindings.iter().zip(&mut buffers).map(|(binding, words)| match binding.binding_type {
        EBindingType::RWBuffer => Slot::Write(words),
        _ => Slot::Read(words),
    });
    (shader.dispatch)(Slots::new(slots.collect()), Threads(shader.group_size));
    for (binding, words) in shader.bindings.iter().zip(&buffers) {
        if binding.binding_type == EBindingType::RWBuffer {
            words.iter().for_each(|&word| o.f32(f32::from_bits(word)));
        }
    }
}

#[test]
fn hair_shaders_pose() {
    // 3 strands, 12 vertices, 2 materials, a scalp of 4 vertices, 2 triangles, 2 weights and 3 joints, 4 render vertices
    const CONTEXT: usize = 64;
    const MATERIALS: usize = 2 * 40;
    const POSITIONS: usize = 7 * 12;
    const VELOCITIES: usize = 6 * 12;
    const ROOTS: usize = 7 * 3;
    let shaders: [(CpuShader, &[usize]); 7] = [
        (HairTeleport::SHADER, &[CONTEXT, 36, 12, POSITIONS, VELOCITIES]),
        (HairApplyDeltaTransform::SHADER, &[CONTEXT, 1, 3, 1, MATERIALS, POSITIONS, VELOCITIES]),
        (HairSkinVertices::SHADER, &[CONTEXT, 12, 16, 48, 12]),
        (HairSkinRoots::SHADER, &[CONTEXT, 12, 12, 6, 9, 3, ROOTS, ROOTS]),
        (HairApplyGlobalPose::SHADER, &[CONTEXT, 1, 3, 36, 12, 1, MATERIALS, ROOTS, POSITIONS]),
        (HairUpdateRoots::SHADER, &[CONTEXT, 2, ROOTS, ROOTS, ROOTS, ROOTS]),
        (HairCalculateRenderPositions::SHADER, &[CONTEXT, 60, POSITIONS, 12]),
    ];
    let golden = Golden::load("phys.hair_shaders_pose");
    for (shader, sizes) in shaders {
        golden.check(shader.name, |i, o| run(i, o, shader, sizes));
    }
}

/// The RW buffers after one group of threads with 4 vertices. All other words are arbitrary numbers.
fn run_words(shader: CpuShader, num_strands: u32, material_index: u32, materials: &[u32]) -> Vec<Vec<u32>> {
    let numbers = |n: usize| (0..n).map(|i| (0.1 + 0.25 * (i % 7) as f32).to_bits()).collect::<Vec<_>>();
    let mut buffers: Vec<_> = shader
        .bindings
        .iter()
        .map(|binding| match binding.name {
            "gContext" => [vec![num_strands, 4], numbers(62)].concat(),
            "gIterationContext" => numbers(2),
            "gVerticesFixed" => vec![0],
            "gStrandMaterialIndex" => vec![material_index],
            "gMaterials" => materials.to_vec(),
            _ => numbers(84),
        })
        .collect();
    let is_rw = shader.bindings.iter().map(|binding| binding.binding_type == EBindingType::RWBuffer);
    let slots =
        is_rw.clone().zip(&mut buffers).map(|(rw, words)| if rw { Slot::Write(words) } else { Slot::Read(words) });
    (shader.dispatch)(Slots::new(slots.collect()), Threads(shader.group_size));
    buffers.into_iter().zip(is_rw).filter_map(|(words, rw)| rw.then_some(words)).collect()
}

/// Input that is out of range in C++ and that `HairSettings::validate` refuses: a panic is not allowed here.
#[test]
fn hair_shaders_out_of_range() {
    let material: Vec<u32> = (0..40).map(|i| (0.3 + 0.01 * i as f32).to_bits()).collect();
    for shader in [HairApplyDeltaTransform::SHADER, HairApplyGlobalPose::SHADER] {
        // A material that does not exist is one of zeros
        let mut materials = material.repeat(5);
        materials.resize(6 * 40, 0);
        let missing = run_words(shader, 1, 5, &material);
        assert_eq!(missing, run_words(shader, 1, 5, &materials), "{}", shader.name);
        assert_ne!(missing, run_words(shader, 1, 0, &material), "{}", shader.name);

        // Without strands all vertices are of strand 0, and there is no root to skip
        let one_strand = run_words(shader, 1, 0, &material);
        for (with, without) in one_strand.iter().zip(run_words(shader, 0, 0, &material)) {
            assert_eq!(with[7..], without[7..], "{}", shader.name);
            assert_ne!(with[..6], without[..6], "{}", shader.name);
        }
    }
    // These do nothing without strands
    for shader in [HairUpdateVelocity::SHADER, HairUpdateVelocityIntegrate::SHADER] {
        let unchanged = run_words(shader, 1000, 0, &material); // No vertex is after the roots
        assert_eq!(run_words(shader, 0, 0, &material), unchanged, "{}", shader.name);
        assert_ne!(run_words(shader, 1, 0, &material), unchanged, "{}", shader.name);
    }
}
