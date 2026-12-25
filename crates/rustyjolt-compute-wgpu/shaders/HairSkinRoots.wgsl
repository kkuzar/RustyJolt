// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairSkinRoots.hlsl. Do not change it.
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
struct JPH_HairSkinPoint_std430_0
{
    @align(4) mTriangleIndex_0 : u32,
    @align(4) mU_0 : f32,
    @align(4) mV_0 : f32,
    @align(4) mToBishop_0 : u32,
};

@binding(2) @group(0) var<storage, read> gSkinPoints : array<JPH_HairSkinPoint_std430_0>;

@binding(4) @group(0) var<storage, read> gScalpTriangles : array<u32>;

@binding(3) @group(0) var<storage, read> gScalpVertices_mData_0 : array<f32>;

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

@binding(7) @group(0) var<storage, read_write> gPositions : array<JPH_HairPosition_std430_0>;

@binding(6) @group(0) var<storage, read> gInitialBishops : array<u32>;

@binding(5) @group(0) var<storage, read> gInitialPositions_mData_0 : array<f32>;

struct JPH_HairGlobalPoseTransform_std430_0
{
    @align(4) mPosition_x_1 : f32,
    @align(4) mPosition_y_1 : f32,
    @align(4) mPosition_z_1 : f32,
    @align(4) mRotation_x_1 : f32,
    @align(4) mRotation_y_1 : f32,
    @align(4) mRotation_z_1 : f32,
    @align(4) mRotation_w_1 : f32,
};

@binding(8) @group(0) var<storage, read_write> gGlobalPoseTransforms : array<JPH_HairGlobalPoseTransform_std430_0>;

fn JPH_QuatFromMat33_0( inCol0_0 : vec3<f32>,  inCol1_0 : vec3<f32>,  inCol2_0 : vec3<f32>) -> vec4<f32>
{
    var _S1 : f32 = inCol0_0.x;
    var _S2 : f32 = inCol1_0.y;
    var _S3 : f32 = _S1 + _S2;
    var _S4 : f32 = inCol2_0.z;
    var tr_0 : f32 = _S3 + _S4;
    if((tr_0 >= 0.0f))
    {
        var s_0 : f32 = sqrt(tr_0 + 1.0f);
        var is_0 : f32 = 0.5f / s_0;
        return vec4<f32>((inCol1_0.z - inCol2_0.y) * is_0, (inCol2_0.x - inCol0_0.z) * is_0, (inCol0_0.y - inCol1_0.x) * is_0, 0.5f * s_0);
    }
    else
    {
        var _S5 : bool;
        if((_S1 > _S2))
        {
            _S5 = (_S1 > _S4);
        }
        else
        {
            _S5 = false;
        }
        if(_S5)
        {
            var s_1 : f32 = sqrt(_S1 - (_S2 + _S4) + 1.0f);
            var is_1 : f32 = 0.5f / s_1;
            return vec4<f32>(0.5f * s_1, (inCol1_0.x + inCol0_0.y) * is_1, (inCol0_0.z + inCol2_0.x) * is_1, (inCol1_0.z - inCol2_0.y) * is_1);
        }
        else
        {
            if((_S2 > _S4))
            {
                var s_2 : f32 = sqrt(_S2 - (_S4 + _S1) + 1.0f);
                var is_2 : f32 = 0.5f / s_2;
                return vec4<f32>((inCol1_0.x + inCol0_0.y) * is_2, 0.5f * s_2, (inCol2_0.y + inCol1_0.z) * is_2, (inCol2_0.x - inCol0_0.z) * is_2);
            }
            else
            {
                var s_3 : f32 = sqrt(_S4 - _S3 + 1.0f);
                var is_3 : f32 = 0.5f / s_3;
                return vec4<f32>((inCol0_0.z + inCol2_0.x) * is_3, (inCol2_0.y + inCol1_0.z) * is_3, 0.5f * s_3, (inCol0_0.y - inCol1_0.x) * is_3);
            }
        }
    }
}

fn JPH_QuatDecompress_0( inValue_0 : u32) -> vec4<f32>
{
    var v3_0 : vec3<f32> = vec3<f32>(f32(i32((inValue_0 & (u32(511)))) - i32(255)), f32(i32((((inValue_0 >> (u32(9)))) & (u32(511)))) - i32(255)), f32((u32(i32((inValue_0 >> (u32(18))))) & (u32(511)))) - 255.0f) * vec3<f32>(0.0027729677967727184f);
    var v_0 : vec4<f32> = vec4<f32>(v3_0, sqrt(max(1.0f - dot(v3_0, v3_0), 0.0f)));
    var v_1 : vec4<f32>;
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
        v_1 = v_1.wxyz;
    }
    else
    {
        if(max_element_0 == u32(1))
        {
            v_1 = v_1.xwyz;
        }
        else
        {
            if(max_element_0 == u32(2))
            {
                v_1 = v_1.xywz;
            }
            else
            {
            }
        }
    }
    return v_1;
}

fn JPH_QuatMulQuat_0( inLHS_0 : vec4<f32>,  inRHS_0 : vec4<f32>) -> vec4<f32>
{
    var _S6 : f32 = inLHS_0.w;
    var _S7 : f32 = inRHS_0.x;
    var _S8 : f32 = inLHS_0.x;
    var _S9 : f32 = inRHS_0.w;
    var _S10 : f32 = inLHS_0.y;
    var _S11 : f32 = inRHS_0.z;
    var _S12 : f32 = inLHS_0.z;
    var _S13 : f32 = inRHS_0.y;
    return vec4<f32>(_S6 * _S7 + _S8 * _S9 + _S10 * _S11 - _S12 * _S13, _S6 * _S13 - _S8 * _S11 + _S10 * _S9 + _S12 * _S7, _S6 * _S11 + _S8 * _S13 - _S10 * _S7 + _S12 * _S9, _S6 * _S9 - _S8 * _S7 - _S10 * _S13 - _S12 * _S11);
}

struct JPH_HairPosition_0
{
     mPosition_x_0 : f32,
     mPosition_y_0 : f32,
     mPosition_z_0 : f32,
     mRotation_x_0 : f32,
     mRotation_y_0 : f32,
     mRotation_z_0 : f32,
     mRotation_w_0 : f32,
};

fn JPH_HairPosition_mRotation_get_0( this_0 : JPH_HairPosition_0) -> vec4<f32>
{
    return vec4<f32>(this_0.mRotation_x_0, this_0.mRotation_y_0, this_0.mRotation_z_0, this_0.mRotation_w_0);
}

fn JPH_QuatConjugate_0( inRotation_0 : vec4<f32>) -> vec4<f32>
{
    return vec4<f32>(- inRotation_0.x, - inRotation_0.y, - inRotation_0.z, inRotation_0.w);
}

fn JPH_HairPosition_mPosition_get_0( this_1 : JPH_HairPosition_0) -> vec3<f32>
{
    return vec3<f32>(this_1.mPosition_x_0, this_1.mPosition_y_0, this_1.mPosition_z_0);
}

struct JPH_HairGlobalPoseTransform_0
{
     mPosition_x_1 : f32,
     mPosition_y_1 : f32,
     mPosition_z_1 : f32,
     mRotation_x_1 : f32,
     mRotation_y_1 : f32,
     mRotation_z_1 : f32,
     mRotation_w_1 : f32,
};

fn JPH_HairGlobalPoseTransform_mRotation_get_0( this_2 : JPH_HairGlobalPoseTransform_0) -> vec4<f32>
{
    return vec4<f32>(this_2.mRotation_x_1, this_2.mRotation_y_1, this_2.mRotation_z_1, this_2.mRotation_w_1);
}

fn JPH_QuatMulVec3_0( inLHS_1 : vec4<f32>,  inRHS_1 : vec3<f32>) -> vec3<f32>
{
    var v_xyz_0 : vec3<f32> = inLHS_1.xyz;
    var v_yzx_0 : vec3<f32> = inLHS_1.yzx;
    var q_cross_p_0 : vec3<f32> = (inRHS_1.yzx * v_xyz_0 - v_yzx_0 * inRHS_1).yzx;
    var v_2 : vec3<f32> = vec3<f32>(inLHS_1.w) * q_cross_p_0 + (q_cross_p_0.yzx * v_xyz_0 - v_yzx_0 * q_cross_p_0).yzx;
    return inRHS_1 + (v_2 + v_2);
}

fn JPH_Float3Buffer_operatorx5Bx5D_get_0( _S14 : u32) -> vec3<f32>
{
    var i_0 : u32 = u32(3) * _S14;
    return vec3<f32>(gScalpVertices_mData_0[i_0], gScalpVertices_mData_0[i_0 + u32(1)], gScalpVertices_mData_0[i_0 + u32(2)]);
}

fn JPH_Mat44Mul3x3Vec3_0( _S15 : vec3<f32>) -> vec3<f32>
{
    return gContext.cScalpToHead[i32(0)].xyz * vec3<f32>(_S15.x) + gContext.cScalpToHead[i32(1)].xyz * vec3<f32>(_S15.y) + gContext.cScalpToHead[i32(2)].xyz * vec3<f32>(_S15.z);
}

fn JPH_Float3Buffer_operatorx5Bx5D_get_1( _S16 : u32) -> vec3<f32>
{
    var i_1 : u32 = u32(3) * _S16;
    return vec3<f32>(gInitialPositions_mData_0[i_1], gInitialPositions_mData_0[i_1 + u32(1)], gInitialPositions_mData_0[i_1 + u32(2)]);
}

@compute
@workgroup_size(32, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var strand_idx_0 : u32 = tid_0.x;
    if((strand_idx_0 >= (gContext.cNumStrands)))
    {
        return;
    }
    var sp_0 : JPH_HairSkinPoint_std430_0 = gSkinPoints[strand_idx_0];
    var tri_idx_0 : u32 = sp_0.mTriangleIndex_0 * u32(3);
    var _S17 : vec3<f32> = JPH_Mat44Mul3x3Vec3_0(JPH_Float3Buffer_operatorx5Bx5D_get_0(gScalpTriangles[tri_idx_0]));
    var _S18 : vec3<f32> = JPH_Mat44Mul3x3Vec3_0(JPH_Float3Buffer_operatorx5Bx5D_get_0(gScalpTriangles[tri_idx_0 + u32(1)]));
    var _S19 : vec3<f32> = JPH_Mat44Mul3x3Vec3_0(JPH_Float3Buffer_operatorx5Bx5D_get_0(gScalpTriangles[tri_idx_0 + u32(2)]));
    var _S20 : vec3<f32> = vec3<f32>(sp_0.mU_0) * _S17 + vec3<f32>(sp_0.mV_0) * _S18 + vec3<f32>((1.0f - sp_0.mU_0 - sp_0.mV_0)) * _S19 + gContext.cScalpToHead[i32(3)].xyz;
    var root_0 : JPH_HairPosition_0;
    root_0.mPosition_x_0 = _S20.x;
    root_0.mPosition_y_0 = _S20.y;
    root_0.mPosition_z_0 = _S20.z;
    var tangent_0 : vec3<f32> = normalize(_S18 - _S17);
    var normal_0 : vec3<f32> = normalize(cross(tangent_0, _S19 - _S17));
    var _S21 : vec4<f32> = JPH_QuatMulQuat_0(JPH_QuatFromMat33_0(normal_0, cross(tangent_0, normal_0), tangent_0), JPH_QuatDecompress_0(sp_0.mToBishop_0));
    root_0.mRotation_x_0 = _S21.x;
    root_0.mRotation_y_0 = _S21.y;
    root_0.mRotation_z_0 = _S21.z;
    root_0.mRotation_w_0 = _S21.w;
    gPositions[strand_idx_0].mPosition_x_0 = root_0.mPosition_x_0;
    gPositions[strand_idx_0].mPosition_y_0 = root_0.mPosition_y_0;
    gPositions[strand_idx_0].mPosition_z_0 = root_0.mPosition_z_0;
    gPositions[strand_idx_0].mRotation_x_0 = root_0.mRotation_x_0;
    gPositions[strand_idx_0].mRotation_y_0 = root_0.mRotation_y_0;
    gPositions[strand_idx_0].mRotation_z_0 = root_0.mRotation_z_0;
    gPositions[strand_idx_0].mRotation_w_0 = root_0.mRotation_w_0;
    var _S22 : vec4<f32> = JPH_QuatMulQuat_0(JPH_HairPosition_mRotation_get_0(root_0), JPH_QuatConjugate_0(JPH_QuatDecompress_0(gInitialBishops[strand_idx_0])));
    var transform_0 : JPH_HairGlobalPoseTransform_0;
    transform_0.mRotation_x_1 = _S22.x;
    transform_0.mRotation_y_1 = _S22.y;
    transform_0.mRotation_z_1 = _S22.z;
    transform_0.mRotation_w_1 = _S22.w;
    var _S23 : vec3<f32> = JPH_HairPosition_mPosition_get_0(root_0) - JPH_QuatMulVec3_0(JPH_HairGlobalPoseTransform_mRotation_get_0(transform_0), JPH_Float3Buffer_operatorx5Bx5D_get_1(strand_idx_0));
    transform_0.mPosition_x_1 = _S23.x;
    transform_0.mPosition_y_1 = _S23.y;
    transform_0.mPosition_z_1 = _S23.z;
    gGlobalPoseTransforms[strand_idx_0].mPosition_x_1 = transform_0.mPosition_x_1;
    gGlobalPoseTransforms[strand_idx_0].mPosition_y_1 = transform_0.mPosition_y_1;
    gGlobalPoseTransforms[strand_idx_0].mPosition_z_1 = transform_0.mPosition_z_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_x_1 = transform_0.mRotation_x_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_y_1 = transform_0.mRotation_y_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_z_1 = transform_0.mRotation_z_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_w_1 = transform_0.mRotation_w_1;
    return;
}

