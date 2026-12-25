// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairSkinVertices.hlsl. Do not change it.
// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT
struct SLANG_ParameterGroup_gContext_std140_0
{
    @align(16) cNumStrands : u32,
    @align(4) cNumVertices : u32,
    @align(8) cNumGridPoints : u32,
    @align(4) cNumRenderVertices : u32,
    @align(16) cGridSizeMin2 : vec3<u32>,
    @align(4) cTwoDivDeltaTime : f32,
    @align(16) cGridSizeMin1 : vec3<f32>,
    @align(4) cDeltaTime : f32,
    @align(16) cGridOffset : vec3<f32>,
    @align(4) cHalfDeltaTime : f32,
    @align(16) cGridScale : vec3<f32>,
    @align(4) cInvDeltaTimeSq : f32,
    @align(16) cSubStepGravity : vec3<f32>,
    @align(4) cNumSkinVertices : u32,
    @align(16) cGridStride : vec3<u32>,
    @align(4) cNumSkinWeightsPerVertex : u32,
    @align(16) cDeltaTransform : array<vec4<f32>, i32(4)>,
    @align(16) cScalpToHead : array<vec4<f32>, i32(4)>,
    @align(16) cDeltaTransformQuat : vec4<f32>,
};

@binding(0) @group(0) var<uniform> gContext : SLANG_ParameterGroup_gContext_std140_0;
struct JPH_HairSkinWeight_std430_0
{
    @align(4) mJointIdx_0 : u32,
    @align(4) mWeight_0 : f32,
};

@binding(3) @group(0) var<storage, read> gScalpSkinWeights : array<JPH_HairSkinWeight_std430_0>;

@binding(4) @group(0) var<storage, read> gScalpJointMatrices : array<array<vec4<f32>, i32(4)>>;

@binding(2) @group(0) var<storage, read> gScalpVertices_mData_0 : array<f32>;

@binding(5) @group(0) var<storage, read_write> gScalpVerticesOut_mData_0 : array<f32>;

fn JPH_Float3Buffer_operatorx5Bx5D_get_0( _S1 : u32) -> vec3<f32>
{
    var i_0 : u32 = u32(3) * _S1;
    return vec3<f32>(gScalpVertices_mData_0[i_0], gScalpVertices_mData_0[i_0 + u32(1)], gScalpVertices_mData_0[i_0 + u32(2)]);
}

fn JPH_Mat44Mul3x4Vec3_0( _S2 : u32,  _S3 : vec3<f32>) -> vec3<f32>
{
    return gScalpJointMatrices[_S2][i32(0)].xyz * vec3<f32>(_S3.x) + gScalpJointMatrices[_S2][i32(1)].xyz * vec3<f32>(_S3.y) + gScalpJointMatrices[_S2][i32(2)].xyz * vec3<f32>(_S3.z) + gScalpJointMatrices[_S2][i32(3)].xyz;
}

@compute
@workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var vtx_0 : u32 = tid_0.x;
    if((vtx_0 >= (gContext.cNumSkinVertices)))
    {
        return;
    }
    const _S4 : vec3<f32> = vec3<f32>(0.0f, 0.0f, 0.0f);
    var w_0 : u32 = vtx_0 * gContext.cNumSkinWeightsPerVertex;
    var _S5 : u32 = w_0 + gContext.cNumSkinWeightsPerVertex;
    var w_1 : u32 = w_0;
    var v_0 : vec3<f32> = _S4;
    loop
    {
        if((w_1 < _S5))
        {
        }
        else
        {
            break;
        }
        var sw_0 : JPH_HairSkinWeight_std430_0 = gScalpSkinWeights[w_1];
        if(((sw_0.mWeight_0) > 0.0f))
        {
            v_0 = v_0 + vec3<f32>(sw_0.mWeight_0) * JPH_Mat44Mul3x4Vec3_0(sw_0.mJointIdx_0, JPH_Float3Buffer_operatorx5Bx5D_get_0(vtx_0));
        }
        w_1 = w_1 + u32(1);
    }
    var i_1 : u32 = u32(3) * vtx_0;
    gScalpVerticesOut_mData_0[i_1] = v_0.x;
    gScalpVerticesOut_mData_0[i_1 + u32(1)] = v_0.y;
    gScalpVerticesOut_mData_0[i_1 + u32(2)] = v_0.z;
    return;
}

