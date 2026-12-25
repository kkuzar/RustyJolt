// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/TestCompute2.hlsl. Do not change it.
// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT
struct TestCompute2Input_std430_0
{
    @align(4) mMat44Value_c0_x_0 : f32,
    @align(4) mMat44Value_c0_y_0 : f32,
    @align(4) mMat44Value_c0_z_0 : f32,
    @align(4) mMat44Value_c0_w_0 : f32,
    @align(4) mMat44Value_c1_x_0 : f32,
    @align(4) mMat44Value_c1_y_0 : f32,
    @align(4) mMat44Value_c1_z_0 : f32,
    @align(4) mMat44Value_c1_w_0 : f32,
    @align(4) mMat44Value_c2_x_0 : f32,
    @align(4) mMat44Value_c2_y_0 : f32,
    @align(4) mMat44Value_c2_z_0 : f32,
    @align(4) mMat44Value_c2_w_0 : f32,
    @align(4) mMat44Value_c3_x_0 : f32,
    @align(4) mMat44Value_c3_y_0 : f32,
    @align(4) mMat44Value_c3_z_0 : f32,
    @align(4) mMat44Value_c3_w_0 : f32,
    @align(4) mMat44MulValue_x_0 : f32,
    @align(4) mMat44MulValue_y_0 : f32,
    @align(4) mMat44MulValue_z_0 : f32,
    @align(4) mCompressedVec3_0 : u32,
    @align(4) mCompressedQuat_0 : u32,
};

@binding(0) @group(0) var<storage, read> gInput : array<TestCompute2Input_std430_0>;

struct TestCompute2Output_std430_0
{
    @align(4) mMul3x4Output_x_0 : f32,
    @align(4) mMul3x4Output_y_0 : f32,
    @align(4) mMul3x4Output_z_0 : f32,
    @align(4) mMul3x3Output_x_0 : f32,
    @align(4) mMul3x3Output_y_0 : f32,
    @align(4) mMul3x3Output_z_0 : f32,
    @align(4) mDecompressedVec3_x_0 : f32,
    @align(4) mDecompressedVec3_y_0 : f32,
    @align(4) mDecompressedVec3_z_0 : f32,
    @align(4) mDecompressedQuat_x_0 : f32,
    @align(4) mDecompressedQuat_y_0 : f32,
    @align(4) mDecompressedQuat_z_0 : f32,
    @align(4) mDecompressedQuat_w_0 : f32,
};

@binding(1) @group(0) var<storage, read_write> gOutput : array<TestCompute2Output_std430_0>;

fn TestCompute2Input_mMat44Value_c0_get_0( this_0 : ptr<function, TestCompute2Input_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_0).mMat44Value_c0_x_0, (*this_0).mMat44Value_c0_y_0, (*this_0).mMat44Value_c0_z_0, (*this_0).mMat44Value_c0_w_0);
}

fn TestCompute2Input_mMat44Value_c1_get_0( this_1 : ptr<function, TestCompute2Input_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_1).mMat44Value_c1_x_0, (*this_1).mMat44Value_c1_y_0, (*this_1).mMat44Value_c1_z_0, (*this_1).mMat44Value_c1_w_0);
}

fn TestCompute2Input_mMat44Value_c2_get_0( this_2 : ptr<function, TestCompute2Input_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_2).mMat44Value_c2_x_0, (*this_2).mMat44Value_c2_y_0, (*this_2).mMat44Value_c2_z_0, (*this_2).mMat44Value_c2_w_0);
}

fn TestCompute2Input_mMat44Value_c3_get_0( this_3 : ptr<function, TestCompute2Input_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_3).mMat44Value_c3_x_0, (*this_3).mMat44Value_c3_y_0, (*this_3).mMat44Value_c3_z_0, (*this_3).mMat44Value_c3_w_0);
}

fn TestCompute2Input_mMat44Value_get_0( this_4 : ptr<function, TestCompute2Input_std430_0>,  _S1 : ptr<function, array<vec4<f32>, i32(4)>>)
{
    var _S2 : vec4<f32> = TestCompute2Input_mMat44Value_c0_get_0(&((*this_4)));
    var _S3 : vec4<f32> = TestCompute2Input_mMat44Value_c1_get_0(&((*this_4)));
    var _S4 : vec4<f32> = TestCompute2Input_mMat44Value_c2_get_0(&((*this_4)));
    var _S5 : vec4<f32> = TestCompute2Input_mMat44Value_c3_get_0(&((*this_4)));
    (*_S1)[i32(0)] = _S2;
    (*_S1)[i32(1)] = _S3;
    (*_S1)[i32(2)] = _S4;
    (*_S1)[i32(3)] = _S5;
    return;
}

fn TestCompute2Input_mMat44MulValue_get_0( this_5 : ptr<function, TestCompute2Input_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_5).mMat44MulValue_x_0, (*this_5).mMat44MulValue_y_0, (*this_5).mMat44MulValue_z_0);
}

fn JPH_Mat44Mul3x4Vec3_0( inLHS_0 : array<vec4<f32>, i32(4)>,  inRHS_0 : vec3<f32>) -> vec3<f32>
{
    return inLHS_0[i32(0)].xyz * vec3<f32>(inRHS_0.x) + inLHS_0[i32(1)].xyz * vec3<f32>(inRHS_0.y) + inLHS_0[i32(2)].xyz * vec3<f32>(inRHS_0.z) + inLHS_0[i32(3)].xyz;
}

fn JPH_Mat44Mul3x3Vec3_0( inLHS_1 : array<vec4<f32>, i32(4)>,  inRHS_1 : vec3<f32>) -> vec3<f32>
{
    return inLHS_1[i32(0)].xyz * vec3<f32>(inRHS_1.x) + inLHS_1[i32(1)].xyz * vec3<f32>(inRHS_1.y) + inLHS_1[i32(2)].xyz * vec3<f32>(inRHS_1.z);
}

fn JPH_Vec3DecompressUnit_0( inValue_0 : u32) -> vec3<f32>
{
    var v2_0 : vec2<f32> = vec2<f32>(f32(i32((inValue_0 & (u32(16383)))) - i32(8191)), f32(i32((((inValue_0 >> (u32(14)))) & (u32(16383)))) - i32(8191))) * vec2<f32>(8.6327279859688133e-05f);
    var v_0 : vec3<f32> = vec3<f32>(v2_0, sqrt(max(1.0f - dot(v2_0, v2_0), 0.0f)));
    var v_1 : vec3<f32>;
    if(((inValue_0 & (u32(2147483648)))) != u32(0))
    {
        v_1 = - v_0;
    }
    else
    {
        v_1 = v_0;
    }
    var max_element_0 : u32 = (((inValue_0 >> (u32(29)))) & (u32(3)));
    if(max_element_0 == u32(0))
    {
        v_1 = v_1.zxy;
    }
    else
    {
        if(max_element_0 == u32(1))
        {
            v_1 = v_1.xzy;
        }
    }
    return v_1;
}

fn JPH_QuatDecompress_0( inValue_1 : u32) -> vec4<f32>
{
    var v3_0 : vec3<f32> = vec3<f32>(f32(i32((inValue_1 & (u32(511)))) - i32(255)), f32(i32((((inValue_1 >> (u32(9)))) & (u32(511)))) - i32(255)), f32((u32(i32((inValue_1 >> (u32(18))))) & (u32(511)))) - 255.0f) * vec3<f32>(0.0027729677967727184f);
    var v_2 : vec4<f32> = vec4<f32>(v3_0, sqrt(max(1.0f - dot(v3_0, v3_0), 0.0f)));
    var v_3 : vec4<f32>;
    if(((inValue_1 & (u32(2147483648)))) != u32(0))
    {
        v_3 = - v_2;
    }
    else
    {
        v_3 = v_2;
    }
    var max_element_1 : u32 = (((inValue_1 >> (u32(29)))) & (u32(3)));
    if(max_element_1 == u32(0))
    {
        v_3 = v_3.wxyz;
    }
    else
    {
        if(max_element_1 == u32(1))
        {
            v_3 = v_3.xwyz;
        }
        else
        {
            if(max_element_1 == u32(2))
            {
                v_3 = v_3.xywz;
            }
        }
    }
    return v_3;
}

struct TestCompute2Output_0
{
     mMul3x4Output_x_0 : f32,
     mMul3x4Output_y_0 : f32,
     mMul3x4Output_z_0 : f32,
     mMul3x3Output_x_0 : f32,
     mMul3x3Output_y_0 : f32,
     mMul3x3Output_z_0 : f32,
     mDecompressedVec3_x_0 : f32,
     mDecompressedVec3_y_0 : f32,
     mDecompressedVec3_z_0 : f32,
     mDecompressedQuat_x_0 : f32,
     mDecompressedQuat_y_0 : f32,
     mDecompressedQuat_z_0 : f32,
     mDecompressedQuat_w_0 : f32,
};

@compute
@workgroup_size(1, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var _S6 : u32 = tid_0.x;
    var _S7 : TestCompute2Input_std430_0 = gInput[_S6];
    var _S8 : array<vec4<f32>, i32(4)>;
    TestCompute2Input_mMat44Value_get_0(&(_S7), &(_S8));
    var _S9 : vec3<f32> = TestCompute2Input_mMat44MulValue_get_0(&(_S7));
    var _S10 : vec3<f32> = JPH_Mat44Mul3x4Vec3_0(_S8, _S9);
    var output_0 : TestCompute2Output_0;
    output_0.mMul3x4Output_x_0 = _S10.x;
    output_0.mMul3x4Output_y_0 = _S10.y;
    output_0.mMul3x4Output_z_0 = _S10.z;
    var _S11 : vec3<f32> = JPH_Mat44Mul3x3Vec3_0(_S8, _S9);
    output_0.mMul3x3Output_x_0 = _S11.x;
    output_0.mMul3x3Output_y_0 = _S11.y;
    output_0.mMul3x3Output_z_0 = _S11.z;
    var _S12 : vec3<f32> = JPH_Vec3DecompressUnit_0(_S7.mCompressedVec3_0);
    output_0.mDecompressedVec3_x_0 = _S12.x;
    output_0.mDecompressedVec3_y_0 = _S12.y;
    output_0.mDecompressedVec3_z_0 = _S12.z;
    var _S13 : vec4<f32> = JPH_QuatDecompress_0(_S7.mCompressedQuat_0);
    output_0.mDecompressedQuat_x_0 = _S13.x;
    output_0.mDecompressedQuat_y_0 = _S13.y;
    output_0.mDecompressedQuat_z_0 = _S13.z;
    output_0.mDecompressedQuat_w_0 = _S13.w;
    gOutput[_S6].mMul3x4Output_x_0 = output_0.mMul3x4Output_x_0;
    gOutput[_S6].mMul3x4Output_y_0 = output_0.mMul3x4Output_y_0;
    gOutput[_S6].mMul3x4Output_z_0 = output_0.mMul3x4Output_z_0;
    gOutput[_S6].mMul3x3Output_x_0 = output_0.mMul3x3Output_x_0;
    gOutput[_S6].mMul3x3Output_y_0 = output_0.mMul3x3Output_y_0;
    gOutput[_S6].mMul3x3Output_z_0 = output_0.mMul3x3Output_z_0;
    gOutput[_S6].mDecompressedVec3_x_0 = output_0.mDecompressedVec3_x_0;
    gOutput[_S6].mDecompressedVec3_y_0 = output_0.mDecompressedVec3_y_0;
    gOutput[_S6].mDecompressedVec3_z_0 = output_0.mDecompressedVec3_z_0;
    gOutput[_S6].mDecompressedQuat_x_0 = output_0.mDecompressedQuat_x_0;
    gOutput[_S6].mDecompressedQuat_y_0 = output_0.mDecompressedQuat_y_0;
    gOutput[_S6].mDecompressedQuat_z_0 = output_0.mDecompressedQuat_z_0;
    gOutput[_S6].mDecompressedQuat_w_0 = output_0.mDecompressedQuat_w_0;
    return;
}

