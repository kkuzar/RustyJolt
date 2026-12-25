// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairCalculateRenderPositions.hlsl. Do not change it.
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
struct JPH_HairSVertexInfluence_std430_0
{
    @align(4) mVertexIndex_0 : u32,
    @align(4) mRelativePosition_x_0 : f32,
    @align(4) mRelativePosition_y_0 : f32,
    @align(4) mRelativePosition_z_0 : f32,
    @align(4) mWeight_0 : f32,
};

@binding(2) @group(0) var<storage, read> gSVertexInfluences : array<JPH_HairSVertexInfluence_std430_0>;

struct JPH_HairPosition_std430_0
{
    @align(4) mPosition_x_0 : f32,
    @align(4) mPosition_y_0 : f32,
    @align(4) mPosition_z_0 : f32,
    @align(4) mRotation_x_0 : f32,
    @align(4) mRotation_y_0 : f32,
    @align(4) mRotation_z_0 : f32,
    @align(4) mRotation_w_0 : f32,
};

@binding(3) @group(0) var<storage, read> gPositions : array<JPH_HairPosition_std430_0>;

@binding(4) @group(0) var<storage, read_write> gRenderPositions_mData_0 : array<f32>;

fn JPH_HairPosition_mPosition_get_0( this_0 : ptr<function, JPH_HairPosition_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_0).mPosition_x_0, (*this_0).mPosition_y_0, (*this_0).mPosition_z_0);
}

fn JPH_HairPosition_mRotation_get_0( this_1 : ptr<function, JPH_HairPosition_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_1).mRotation_x_0, (*this_1).mRotation_y_0, (*this_1).mRotation_z_0, (*this_1).mRotation_w_0);
}

fn JPH_HairSVertexInfluence_mRelativePosition_get_0( this_2 : ptr<function, JPH_HairSVertexInfluence_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_2).mRelativePosition_x_0, (*this_2).mRelativePosition_y_0, (*this_2).mRelativePosition_z_0);
}

fn JPH_QuatMulVec3_0( inLHS_0 : vec4<f32>,  inRHS_0 : vec3<f32>) -> vec3<f32>
{
    var v_xyz_0 : vec3<f32> = inLHS_0.xyz;
    var v_yzx_0 : vec3<f32> = inLHS_0.yzx;
    var q_cross_p_0 : vec3<f32> = (inRHS_0.yzx * v_xyz_0 - v_yzx_0 * inRHS_0).yzx;
    var v_0 : vec3<f32> = vec3<f32>(inLHS_0.w) * q_cross_p_0 + (q_cross_p_0.yzx * v_xyz_0 - v_yzx_0 * q_cross_p_0).yzx;
    return inRHS_0 + (v_0 + v_0);
}

fn SkinRenderVertex_0( inVertexIndex_0 : u32) -> vec3<f32>
{
    const _S1 : vec3<f32> = vec3<f32>(0.0f, 0.0f, 0.0f);
    var idx_0 : u32 = inVertexIndex_0 * u32(3);
    var _S2 : u32 = idx_0 + u32(3);
    var idx_1 : u32 = idx_0;
    var out_position_0 : vec3<f32> = _S1;
    loop
    {
        if((idx_1 < _S2))
        {
        }
        else
        {
            break;
        }
        var _S3 : JPH_HairSVertexInfluence_std430_0 = gSVertexInfluences[idx_1];
        var _S4 : JPH_HairPosition_std430_0 = gPositions[_S3.mVertexIndex_0];
        var _S5 : f32 = _S3.mWeight_0;
        var _S6 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S4));
        var _S7 : vec4<f32> = JPH_HairPosition_mRotation_get_0(&(_S4));
        var _S8 : vec3<f32> = JPH_HairSVertexInfluence_mRelativePosition_get_0(&(_S3));
        var out_position_1 : vec3<f32> = out_position_0 + vec3<f32>(_S5) * (_S6 + JPH_QuatMulVec3_0(_S7, _S8));
        idx_1 = idx_1 + u32(1);
        out_position_0 = out_position_1;
    }
    return out_position_0;
}

@compute
@workgroup_size(128, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var vtx_0 : u32 = tid_0.x;
    if((vtx_0 >= (gContext.cNumRenderVertices)))
    {
        return;
    }
    var out_position_2 : vec3<f32> = SkinRenderVertex_0(vtx_0);
    var i_0 : u32 = u32(3) * vtx_0;
    gRenderPositions_mData_0[i_0] = out_position_2.x;
    gRenderPositions_mData_0[i_0 + u32(1)] = out_position_2.y;
    gRenderPositions_mData_0[i_0 + u32(2)] = out_position_2.z;
    return;
}

