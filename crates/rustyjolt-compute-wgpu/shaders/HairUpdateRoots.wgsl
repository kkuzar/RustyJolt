// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairUpdateRoots.hlsl. Do not change it.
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
struct SLANG_ParameterGroup_gIterationContext_std140_0
{
    @align(16) cAccumulatedDeltaTime : f32,
    @align(4) cIterationFraction : f32,
};

@binding(1) @group(0) var<uniform> gIterationContext : SLANG_ParameterGroup_gIterationContext_std140_0;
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

@binding(4) @group(0) var<storage, read_write> gPositions : array<JPH_HairPosition_std430_0>;

@binding(2) @group(0) var<storage, read> gTargetPositions : array<JPH_HairPosition_std430_0>;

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

@binding(5) @group(0) var<storage, read_write> gGlobalPoseTransforms : array<JPH_HairGlobalPoseTransform_std430_0>;

@binding(3) @group(0) var<storage, read> gTargetGlobalPoseTransforms : array<JPH_HairGlobalPoseTransform_std430_0>;

fn JPH_HairPosition_mPosition_get_0( this_0 : ptr<function, JPH_HairPosition_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_0).mPosition_x_0, (*this_0).mPosition_y_0, (*this_0).mPosition_z_0);
}

fn JPH_HairPosition_mRotation_get_0( this_1 : ptr<function, JPH_HairPosition_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_1).mRotation_x_0, (*this_1).mRotation_y_0, (*this_1).mRotation_z_0, (*this_1).mRotation_w_0);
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

fn JPH_HairPosition_mRotation_get_1( this_2 : JPH_HairPosition_0) -> vec4<f32>
{
    return vec4<f32>(this_2.mRotation_x_0, this_2.mRotation_y_0, this_2.mRotation_z_0, this_2.mRotation_w_0);
}

fn JPH_HairGlobalPoseTransform_mPosition_get_0( this_3 : ptr<function, JPH_HairGlobalPoseTransform_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_3).mPosition_x_1, (*this_3).mPosition_y_1, (*this_3).mPosition_z_1);
}

fn JPH_HairGlobalPoseTransform_mRotation_get_0( this_4 : ptr<function, JPH_HairGlobalPoseTransform_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_4).mRotation_x_1, (*this_4).mRotation_y_1, (*this_4).mRotation_z_1, (*this_4).mRotation_w_1);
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

fn JPH_HairGlobalPoseTransform_mRotation_get_1( this_5 : JPH_HairGlobalPoseTransform_0) -> vec4<f32>
{
    return vec4<f32>(this_5.mRotation_x_1, this_5.mRotation_y_1, this_5.mRotation_z_1, this_5.mRotation_w_1);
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
    var inv_fraction_0 : f32 = 1.0f - gIterationContext.cIterationFraction;
    var _S1 : JPH_HairPosition_std430_0 = gPositions[strand_idx_0];
    var pos_0 : JPH_HairPosition_0;
    pos_0.mPosition_x_0 = _S1.mPosition_x_0;
    pos_0.mPosition_y_0 = _S1.mPosition_y_0;
    pos_0.mPosition_z_0 = _S1.mPosition_z_0;
    pos_0.mRotation_x_0 = _S1.mRotation_x_0;
    pos_0.mRotation_y_0 = _S1.mRotation_y_0;
    pos_0.mRotation_z_0 = _S1.mRotation_z_0;
    pos_0.mRotation_w_0 = _S1.mRotation_w_0;
    var _S2 : JPH_HairPosition_std430_0 = gTargetPositions[strand_idx_0];
    var _S3 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S1));
    var _S4 : vec3<f32> = vec3<f32>(inv_fraction_0);
    var _S5 : vec3<f32> = _S3 * _S4;
    var _S6 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S2));
    var _S7 : vec3<f32> = _S5 + _S6 * vec3<f32>(gIterationContext.cIterationFraction);
    pos_0.mPosition_x_0 = _S7.x;
    pos_0.mPosition_y_0 = _S7.y;
    pos_0.mPosition_z_0 = _S7.z;
    var _S8 : vec4<f32> = vec4<f32>(inv_fraction_0);
    var _S9 : vec4<f32> = JPH_HairPosition_mRotation_get_1(pos_0) * _S8;
    var _S10 : vec4<f32> = JPH_HairPosition_mRotation_get_0(&(_S2));
    var _S11 : vec4<f32> = normalize(_S9 + _S10 * vec4<f32>(gIterationContext.cIterationFraction));
    pos_0.mRotation_x_0 = _S11.x;
    pos_0.mRotation_y_0 = _S11.y;
    pos_0.mRotation_z_0 = _S11.z;
    pos_0.mRotation_w_0 = _S11.w;
    gPositions[strand_idx_0].mPosition_x_0 = pos_0.mPosition_x_0;
    gPositions[strand_idx_0].mPosition_y_0 = pos_0.mPosition_y_0;
    gPositions[strand_idx_0].mPosition_z_0 = pos_0.mPosition_z_0;
    gPositions[strand_idx_0].mRotation_x_0 = pos_0.mRotation_x_0;
    gPositions[strand_idx_0].mRotation_y_0 = pos_0.mRotation_y_0;
    gPositions[strand_idx_0].mRotation_z_0 = pos_0.mRotation_z_0;
    gPositions[strand_idx_0].mRotation_w_0 = pos_0.mRotation_w_0;
    var _S12 : JPH_HairGlobalPoseTransform_std430_0 = gGlobalPoseTransforms[strand_idx_0];
    var transf_0 : JPH_HairGlobalPoseTransform_0;
    transf_0.mPosition_x_1 = _S12.mPosition_x_1;
    transf_0.mPosition_y_1 = _S12.mPosition_y_1;
    transf_0.mPosition_z_1 = _S12.mPosition_z_1;
    transf_0.mRotation_x_1 = _S12.mRotation_x_1;
    transf_0.mRotation_y_1 = _S12.mRotation_y_1;
    transf_0.mRotation_z_1 = _S12.mRotation_z_1;
    transf_0.mRotation_w_1 = _S12.mRotation_w_1;
    var _S13 : JPH_HairGlobalPoseTransform_std430_0 = gTargetGlobalPoseTransforms[strand_idx_0];
    var _S14 : vec3<f32> = JPH_HairGlobalPoseTransform_mPosition_get_0(&(_S12));
    var _S15 : vec3<f32> = _S14 * _S4;
    var _S16 : vec3<f32> = JPH_HairGlobalPoseTransform_mPosition_get_0(&(_S13));
    var _S17 : vec3<f32> = _S15 + _S16 * vec3<f32>(gIterationContext.cIterationFraction);
    transf_0.mPosition_x_1 = _S17.x;
    transf_0.mPosition_y_1 = _S17.y;
    transf_0.mPosition_z_1 = _S17.z;
    var _S18 : vec4<f32> = JPH_HairGlobalPoseTransform_mRotation_get_1(transf_0) * _S8;
    var _S19 : vec4<f32> = JPH_HairGlobalPoseTransform_mRotation_get_0(&(_S13));
    var _S20 : vec4<f32> = normalize(_S18 + _S19 * vec4<f32>(gIterationContext.cIterationFraction));
    transf_0.mRotation_x_1 = _S20.x;
    transf_0.mRotation_y_1 = _S20.y;
    transf_0.mRotation_z_1 = _S20.z;
    transf_0.mRotation_w_1 = _S20.w;
    gGlobalPoseTransforms[strand_idx_0].mPosition_x_1 = transf_0.mPosition_x_1;
    gGlobalPoseTransforms[strand_idx_0].mPosition_y_1 = transf_0.mPosition_y_1;
    gGlobalPoseTransforms[strand_idx_0].mPosition_z_1 = transf_0.mPosition_z_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_x_1 = transf_0.mRotation_x_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_y_1 = transf_0.mRotation_y_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_z_1 = transf_0.mRotation_z_1;
    gGlobalPoseTransforms[strand_idx_0].mRotation_w_1 = transf_0.mRotation_w_1;
    return;
}

