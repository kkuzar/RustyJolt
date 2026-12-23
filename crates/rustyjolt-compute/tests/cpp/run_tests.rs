// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `RunTests` of `ComputeTests.cpp`, for each `&dyn ComputeSystem`. `rustyjolt-compute-wgpu` includes this file too.

use rustyjolt_compute::test_shaders::{
    TEST_COMPUTE_GROUP_SIZE, TEST_COMPUTE2_GROUP_SIZE, TestCompute2Input, TestCompute2Output, TestComputeContext,
};
use rustyjolt_compute::{
    ComputeBuffer, ComputeSystem, EBufferType, create_buffer, create_empty_buffer, read_buffer, write_buffer,
};
use rustyjolt_math::{Mat44, Quat, Vec3, Vec4};
use rustyjolt_testkit::Random;
use std::sync::Arc;

pub fn run_tests(compute_system: &dyn ComputeSystem) {
    // Create a queue
    let queue_result = compute_system.create_compute_queue();
    assert!(queue_result.is_ok());
    let mut queue = queue_result.unwrap();

    // Test failing shader creation
    {
        let shader_result = compute_system.create_compute_shader("NonExistingShader", [64, 1, 1]);
        assert!(shader_result.is_err());
    }

    {
        const NUM_ELEMENTS: u32 = 1234; // Not a multiple of TEST_COMPUTE_GROUP_SIZE
        const NUM_ITERATIONS: u32 = 10;
        const FLOAT3_VALUE: Vec3 = Vec3::new(0.0, 0.0, 0.0);
        const FLOAT3_VALUE2: Vec3 = Vec3::new(0.0, 13.0, 0.0);
        const UINT_VALUE: u32 = 7;
        const UPLOAD_VALUE: u32 = 42;

        // Can't change context buffer while commands are queued, so create multiple constant buffers
        let mut context: Vec<Option<Arc<dyn ComputeBuffer>>> = (0..NUM_ITERATIONS)
            .map(|_| {
                let buffer_result =
                    create_empty_buffer::<TestComputeContext>(compute_system, EBufferType::ConstantBuffer, 1);
                assert!(buffer_result.is_ok());
                Some(buffer_result.unwrap())
            })
            .collect();

        // Create an upload buffer
        let upload_buffer_result = create_empty_buffer::<u32>(compute_system, EBufferType::UploadBuffer, 1);
        assert!(upload_buffer_result.is_ok());
        let upload_buffer = upload_buffer_result.unwrap();
        write_buffer(&*upload_buffer, &[UPLOAD_VALUE]).unwrap();

        // Create a read buffer
        let mut rnd = Random::default();
        let optional_data: Vec<u32> = (0..NUM_ELEMENTS).map(|_| rnd.bits()).collect();
        let optional_buffer_result = create_buffer(compute_system, EBufferType::Buffer, &optional_data);
        assert!(optional_buffer_result.is_ok());
        let mut optional_buffer = Some(optional_buffer_result.unwrap());

        // Create a read-write buffer
        let buffer_result = create_empty_buffer::<u32>(compute_system, EBufferType::RWBuffer, NUM_ELEMENTS as usize);
        assert!(buffer_result.is_ok());
        let buffer = buffer_result.unwrap();

        // Create a read back buffer
        let readback_buffer_result = buffer.create_read_back_buffer();
        assert!(readback_buffer_result.is_ok());
        let readback_buffer = readback_buffer_result.unwrap();

        // Create the shader
        let shader_result = compute_system.create_compute_shader("TestCompute", [TEST_COMPUTE_GROUP_SIZE, 1, 1]);
        assert!(shader_result.is_ok(), "Shader could not be created: {}", shader_result.err().unwrap());
        let shader = shader_result.unwrap();

        // Schedule work
        for iter in 0..NUM_ITERATIONS {
            // Fill in the context
            let value = TestComputeContext {
                float3_value: FLOAT3_VALUE.into(),
                uint_value: UINT_VALUE,
                float3_value2: FLOAT3_VALUE2.into(),
                uint_value2: iter,
                num_elements: NUM_ELEMENTS,
            };
            write_buffer(&**context[iter as usize].as_ref().unwrap(), &[value]).unwrap();

            queue.set_shader(&shader);
            queue.set_constant_buffer("gContext", context[iter as usize].as_ref());
            context[iter as usize] = None; // Release the reference to ensure the queue keeps ownership
            queue.set_buffer("gOptionalData", optional_buffer.as_ref());
            // Release the reference so we test that the queue keeps ownership and that in the 2nd iteration we can set a
            // null buffer
            optional_buffer = None;
            queue.set_buffer("gUploadData", Some(&upload_buffer));
            queue.set_rw_buffer("gData", Some(&buffer));
            queue.dispatch([NUM_ELEMENTS.div_ceil(TEST_COMPUTE_GROUP_SIZE), 1, 1]);
        }

        // Run all queued commands
        queue.schedule_readback(&readback_buffer, &buffer);
        queue.execute_and_wait().unwrap();

        // Calculate the expected result
        let mut expected_data = vec![0_u32; NUM_ELEMENTS as usize];
        for iter in 0..NUM_ITERATIONS {
            // Copy of the shader logic
            let uint_value2 = iter;
            if uint_value2 == 0 {
                // First write, uses optional data and tests that the packing of float3/uint3's works
                for (expected, optional) in expected_data.iter_mut().zip(&optional_data) {
                    *expected = optional.wrapping_add(FLOAT3_VALUE2.get_y() as i32 as u32).wrapping_add(UPLOAD_VALUE);
                }
            } else {
                // Read-modify-write gData
                for expected in &mut expected_data {
                    *expected = expected.wrapping_add(UINT_VALUE).wrapping_mul(uint_value2);
                }
            }
        }

        // Compare computed data with expected data
        let data = read_buffer::<u32>(&*readback_buffer).unwrap();
        for i in 0..NUM_ELEMENTS as usize {
            assert_eq!(data[i], expected_data[i]);
        }
    }

    // Test helper functions
    {
        // Create the shader
        let shader_result = compute_system.create_compute_shader("TestCompute2", [TEST_COMPUTE2_GROUP_SIZE, 1, 1]);
        assert!(shader_result.is_ok(), "Shader could not be created: {}", shader_result.err().unwrap());
        let shader = shader_result.unwrap();

        let mat44_value = Mat44::new(
            Vec4::new(2.0, 3.0, 5.0, 0.0),
            Vec4::new(7.0, 11.0, 13.0, 0.0),
            Vec4::new(13.0, 15.0, 17.0, 0.0),
            Vec4::new(17.0, 19.0, 23.0, 0.0),
        );
        let mat44_mul_value = Vec3::new(29.0, 31.0, 37.0);

        let decompressed_vec3 = Vec3::new(-2.0, 3.0, -5.0).normalized();
        let compressed_vec3 = decompressed_vec3.compress_unit_vector();

        let decompressed_quat =
            Quat::from(rustyjolt_compute::hlsl::Float4::from(Vec4::new(2.0, -3.0, 5.0, -7.0).normalized()));
        let compressed_quat = decompressed_quat.compress_unit_quat();

        // Generate input data
        let input = TestCompute2Input {
            mat44_value: std::array::from_fn(|i| mat44_value.get_column4(i).into()),
            mat44_mul_value: mat44_mul_value.into(),
            compressed_vec3,
            compressed_quat,
        };

        // Create input buffer
        let buffer_result = create_buffer(compute_system, EBufferType::Buffer, &[input]);
        assert!(buffer_result.is_ok());
        let input_buffer = buffer_result.unwrap();

        // Create a read-write buffer for the output
        let buffer_result = create_empty_buffer::<TestCompute2Output>(compute_system, EBufferType::RWBuffer, 1);
        assert!(buffer_result.is_ok());
        let output_buffer = buffer_result.unwrap();

        // Create a read back buffer
        let buffer_result = output_buffer.create_read_back_buffer();
        assert!(buffer_result.is_ok());
        let readback_buffer = buffer_result.unwrap();

        // Execute the shader
        queue.set_shader(&shader);
        queue.set_buffer("gInput", Some(&input_buffer));
        queue.set_rw_buffer("gOutput", Some(&output_buffer));
        queue.dispatch([1, 1, 1]);
        queue.schedule_readback(&readback_buffer, &output_buffer);
        queue.execute_and_wait().unwrap();

        // Verify the output
        let output = read_buffer::<TestCompute2Output>(&*readback_buffer).unwrap()[0];

        let expected_mul3x4 = mat44_value * mat44_mul_value;
        assert!(Vec3::from(output.mul_3x4_output) == expected_mul3x4);

        let expected_mul3x3 = mat44_value.multiply_3x3(mat44_mul_value);
        assert!(Vec3::from(output.mul_3x3_output) == expected_mul3x3);

        let expected_decompressed_vec3 = Vec3::decompress_unit_vector(compressed_vec3);
        assert!(Vec3::from(output.decompressed_vec3).is_close(expected_decompressed_vec3, 1.0e-12));

        let expected_decompressed_quat = Quat::decompress_unit_quat(compressed_quat);
        assert!(Quat::from(output.decompressed_quat).is_close(expected_decompressed_quat, 1.0e-12));
    }
}
