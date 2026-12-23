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
