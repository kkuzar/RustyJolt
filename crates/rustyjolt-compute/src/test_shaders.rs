// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The shaders of the tests of all backends: `TestCompute.hlsl` and `TestCompute2.hlsl`.

#![expect(unused_variables)]

use crate::cpu::Threads;
use crate::hlsl::{Float3, Float4, Mat44};
use crate::{cpu_shader, shader_struct};

/// The number of threads of a group of [`TestCompute`].
pub const TEST_COMPUTE_GROUP_SIZE: u32 = 64;

/// The number of threads of a group of [`TestCompute2`].
pub const TEST_COMPUTE2_GROUP_SIZE: u32 = 1;

shader_struct! {
    /// The constants of [`TestCompute`]. A `uint` follows a `float3` without a gap.
    #[allow(missing_docs)]
    pub struct TestComputeContext {
        pub float3_value: Float3,
        pub uint_value: u32,
        pub float3_value2: Float3,
        pub uint_value2: u32,
        pub num_elements: u32,
    }

    /// The input of [`TestCompute2`].
    #[allow(missing_docs)]
    pub struct TestCompute2Input {
        pub mat44_value: Mat44,
        pub mat44_mul_value: Float3,
        pub compressed_vec3: u32,
        pub compressed_quat: u32,
    }

    /// The output of [`TestCompute2`].
    #[allow(missing_docs)]
    pub struct TestCompute2Output {
        pub mul_3x4_output: Float3,
        pub mul_3x3_output: Float3,
        pub decompressed_vec3: Float3,
        pub decompressed_quat: Float4,
    }
}

cpu_shader! {
    /// Calculates with whole numbers.
    pub struct TestCompute = "TestCompute" [TEST_COMPUTE_GROUP_SIZE, 1, 1];
    constant { context = "gContext": TestComputeContext }
    buffer { upload_data = "gUploadData": u32, optional_data = "gOptionalData": u32 }
    rw { data = "gData": u32 }
    main = test_compute;

    /// Calls the helper functions of Jolt.
    pub struct TestCompute2 = "TestCompute2" [TEST_COMPUTE2_GROUP_SIZE, 1, 1];
    constant {}
    buffer { input = "gInput": TestCompute2Input }
    rw { output = "gOutput": TestCompute2Output }
    main = test_compute2;
}

fn test_compute(s: &mut TestCompute, threads: Threads) {
    todo!()
}

fn test_compute2(s: &mut TestCompute2, threads: Threads) {
    todo!()
}
