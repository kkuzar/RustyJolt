// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the shaders of the grid and of the collision planes with C++. See `oracle/src/PhysHairShadersGrid.cpp`.

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::{ComputeBuffer, ComputeSystem, EBufferType, ShaderType};
use rustyjolt_physics::hair::{
    HairCollisionPlane, HairPosition, HairUpdateContext, HairVelocity, hair_register_shaders,
};
use rustyjolt_testkit::{Golden, In};
use std::sync::Arc;

/// Reads `count` elements of `T` from the input and makes a buffer of them.
fn buffer<T: ShaderType>(
    system: &dyn ComputeSystem,
    buffer_type: EBufferType,
    i: &mut In,
    count: u32,
) -> Arc<dyn ComputeBuffer> {
    let words: Vec<u32> = (0..count as usize * T::WORDS).map(|_| i.u32()).collect();
    system.create_compute_buffer(buffer_type, count as usize, T::WORDS, Some(&words)).unwrap()
}

/// Runs the shader `name` with the buffers of `reads`, and returns the words of the written buffer after it.
fn run(
    system: &dyn ComputeSystem,
    (name, group_size): (&str, u32),
    groups: u32,
    context: &Arc<dyn ComputeBuffer>,
    reads: &[(&str, &Arc<dyn ComputeBuffer>)],
    (rw_name, rw): (&str, &Arc<dyn ComputeBuffer>),
) -> Vec<u32> {
    let mut queue = system.create_compute_queue().unwrap();
    queue.set_shader(&system.create_compute_shader(name, [group_size, 1, 1]).unwrap());
    queue.set_constant_buffer("gContext", Some(context));
    reads.iter().for_each(|&(name, buffer)| queue.set_buffer(name, Some(buffer)));
    queue.set_rw_buffer(rw_name, Some(rw));
    queue.dispatch([groups, 1, 1]);
    queue.execute_and_wait().unwrap();
    rw.create_read_back_buffer().unwrap().read_words().unwrap()
}

#[test]
fn golden_grid_and_planes() {
    use EBufferType::{ConstantBuffer, RWBuffer, UploadBuffer};
    let mut system = ComputeSystemCPU::default();
    hair_register_shaders(&mut system);
    let golden = Golden::load("phys.hair_shaders_grid");
    for (function, shader) in [("grid_clear", "HairGridClear"), ("grid_normalize", "HairGridNormalize")] {
        golden.check(function, |i, o| {
            let [groups, cells] = i.u32s();
            let context = buffer::<HairUpdateContext>(&system, ConstantBuffer, i, 1);
            let grid = buffer::<[u32; 4]>(&system, RWBuffer, i, cells);
            o.u32s(&run(&system, (shader, 32), groups, &context, &[], ("gVelocityAndDensity", &grid)));
        });
    }
    golden.check("grid_accumulate", |i, o| {
        let [groups, vertices, cells] = i.u32s();
        let context = buffer::<HairUpdateContext>(&system, ConstantBuffer, i, 1);
        let fixed = buffer::<u32>(&system, UploadBuffer, i, vertices.div_ceil(32));
        let positions = buffer::<HairPosition>(&system, UploadBuffer, i, vertices);
        let velocities = buffer::<HairVelocity>(&system, UploadBuffer, i, vertices);
        let grid = buffer::<[u32; 4]>(&system, RWBuffer, i, cells);
        let reads = [("gVerticesFixed", &fixed), ("gPositions", &positions), ("gVelocities", &velocities)];
        o.u32s(&run(&system, ("HairGridAccumulate", 64), groups, &context, &reads, ("gVelocityAndDensity", &grid)));
    });
    golden.check("collision_planes", |i, o| {
        let [groups, vertices, num_planes, num_shape_vertices, num_indices] = i.u32s();
        let context = buffer::<HairUpdateContext>(&system, ConstantBuffer, i, 1);
        let positions = buffer::<HairPosition>(&system, UploadBuffer, i, vertices);
        let planes = buffer::<[f32; 4]>(&system, UploadBuffer, i, num_planes);
        let shape_vertices = buffer::<[f32; 3]>(&system, UploadBuffer, i, num_shape_vertices);
        let indices = buffer::<u32>(&system, UploadBuffer, i, num_indices);
        let output = buffer::<HairCollisionPlane>(&system, RWBuffer, i, vertices);
        let reads = [
            ("gPositions", &positions),
            ("gShapePlanes", &planes),
            ("gShapeVertices", &shape_vertices),
            ("gShapeIndices", &indices),
        ];
        let shader = ("HairCalculateCollisionPlanes", 64);
        for element in
            run(&system, shader, groups, &context, &reads, ("gCollisionPlanes", &output)).as_chunks::<5>().0.iter()
        {
            let value = HairCollisionPlane::read(element);
            o.f32s(&[value.plane.x, value.plane.y, value.plane.z, value.plane.w]);
            o.u32(value.shape_index);
        }
    });
}
