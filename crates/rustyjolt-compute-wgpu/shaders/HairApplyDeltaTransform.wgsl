// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairApplyDeltaTransform.hlsl. Do not change it.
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
@binding(2) @group(0) var<storage, read> gVerticesFixed : array<u32>;

@binding(4) @group(0) var<storage, read> gStrandMaterialIndex : array<u32>;

struct JPH_HairMaterial_std430_0
{
    @align(4) mWorldTransformInfluence_x_0 : f32,
    @align(4) mWorldTransformInfluence_y_0 : f32,
    @align(4) mWorldTransformInfluence_z_0 : f32,
    @align(4) mWorldTransformInfluence_w_0 : f32,
    @align(4) mGlobalPose_x_0 : f32,
    @align(4) mGlobalPose_y_0 : f32,
    @align(4) mGlobalPose_z_0 : f32,
    @align(4) mGlobalPose_w_0 : f32,
    @align(4) mSkinGlobalPose_x_0 : f32,
    @align(4) mSkinGlobalPose_y_0 : f32,
    @align(4) mSkinGlobalPose_z_0 : f32,
    @align(4) mSkinGlobalPose_w_0 : f32,
    @align(4) mGravityFactor_x_0 : f32,
    @align(4) mGravityFactor_y_0 : f32,
    @align(4) mGravityFactor_z_0 : f32,
    @align(4) mGravityFactor_w_0 : f32,
    @align(4) mHairRadius_x_0 : f32,
    @align(4) mHairRadius_y_0 : f32,
    @align(4) mHairRadius_z_0 : f32,
    @align(4) mHairRadius_w_0 : f32,
    @align(4) mBendComplianceMultiplier_x_0 : f32,
    @align(4) mBendComplianceMultiplier_y_0 : f32,
    @align(4) mBendComplianceMultiplier_z_0 : f32,
    @align(4) mBendComplianceMultiplier_w_0 : f32,
    @align(4) mGridVelocityFactor_x_0 : f32,
    @align(4) mGridVelocityFactor_y_0 : f32,
    @align(4) mGridVelocityFactor_z_0 : f32,
    @align(4) mGridVelocityFactor_w_0 : f32,
    @align(4) mEnableCollision_0 : u32,
    @align(4) mEnableLRA_0 : u32,
    @align(4) mEnableGrid_0 : u32,
    @align(4) mFriction_0 : f32,
    @align(4) mExpLinearDampingDeltaTime_0 : f32,
    @align(4) mExpAngularDampingDeltaTime_0 : f32,
    @align(4) mBendComplianceInvDeltaTimeSq_0 : f32,
    @align(4) mStretchComplianceInvDeltaTimeSq_0 : f32,
    @align(4) mGridDensityForceFactor_0 : f32,
    @align(4) mInertiaMultiplier_0 : f32,
    @align(4) mMaxLinearVelocitySq_0 : f32,
    @align(4) mMaxAngularVelocitySq_0 : f32,
};

@binding(5) @group(0) var<storage, read> gMaterials : array<JPH_HairMaterial_std430_0>;

@binding(3) @group(0) var<storage, read> gStrandFractions : array<u32>;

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

@binding(6) @group(0) var<storage, read_write> gPositions : array<JPH_HairPosition_std430_0>;

struct JPH_HairVelocity_std430_0
{
    @align(4) mVelocity_x_0 : f32,
    @align(4) mVelocity_y_0 : f32,
    @align(4) mVelocity_z_0 : f32,
    @align(4) mAngularVelocity_x_0 : f32,
    @align(4) mAngularVelocity_y_0 : f32,
    @align(4) mAngularVelocity_z_0 : f32,
};

@binding(7) @group(0) var<storage, read_write> gVelocities : array<JPH_HairVelocity_std430_0>;

fn GradientSamplerSample_0( inSampler_0 : vec4<f32>,  inStrandFraction_0 : f32) -> f32
{
    return min(inSampler_0.w, max(inSampler_0.z, inSampler_0.y + inStrandFraction_0 * inSampler_0.x));
}

fn JPH_HairPosition_mPosition_get_0( this_0 : ptr<function, JPH_HairPosition_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_0).mPosition_x_0, (*this_0).mPosition_y_0, (*this_0).mPosition_z_0);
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

fn JPH_HairPosition_mRotation_get_0( this_1 : JPH_HairPosition_0) -> vec4<f32>
{
    return vec4<f32>(this_1.mRotation_x_0, this_1.mRotation_y_0, this_1.mRotation_z_0, this_1.mRotation_w_0);
}

fn JPH_QuatMulQuat_0( inLHS_0 : vec4<f32>,  inRHS_0 : vec4<f32>) -> vec4<f32>
{
    var _S1 : f32 = inLHS_0.w;
    var _S2 : f32 = inRHS_0.x;
    var _S3 : f32 = inLHS_0.x;
    var _S4 : f32 = inRHS_0.w;
    var _S5 : f32 = inLHS_0.y;
    var _S6 : f32 = inRHS_0.z;
    var _S7 : f32 = inLHS_0.z;
    var _S8 : f32 = inRHS_0.y;
    return vec4<f32>(_S1 * _S2 + _S3 * _S4 + _S5 * _S6 - _S7 * _S8, _S1 * _S8 - _S3 * _S6 + _S5 * _S4 + _S7 * _S2, _S1 * _S6 + _S3 * _S8 - _S5 * _S2 + _S7 * _S4, _S1 * _S4 - _S3 * _S2 - _S5 * _S8 - _S7 * _S6);
}

fn JPH_HairVelocity_mVelocity_get_0( this_2 : ptr<function, JPH_HairVelocity_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_2).mVelocity_x_0, (*this_2).mVelocity_y_0, (*this_2).mVelocity_z_0);
}

struct JPH_HairVelocity_0
{
     mVelocity_x_0 : f32,
     mVelocity_y_0 : f32,
     mVelocity_z_0 : f32,
     mAngularVelocity_x_0 : f32,
     mAngularVelocity_y_0 : f32,
     mAngularVelocity_z_0 : f32,
};

fn JPH_HairVelocity_mAngularVelocity_get_0( this_3 : JPH_HairVelocity_0) -> vec3<f32>
{
    return vec3<f32>(this_3.mAngularVelocity_x_0, this_3.mAngularVelocity_y_0, this_3.mAngularVelocity_z_0);
}

fn IsVertexFixed_0( _S9 : u32) -> bool
{
    return ((gVerticesFixed[(_S9 >> (u32(5)))] & (((u32(1) << (((_S9 & (u32(31)))))))))) != u32(0);
}

fn GetStrandMaterialIndex_0( _S10 : u32) -> u32
{
    return (((gStrandMaterialIndex[(_S10 >> (u32(2)))] >> (((((_S10 & (u32(3)))) << (u32(3))))))) & (u32(255)));
}

fn GetVertexStrandFraction_0( _S11 : u32) -> f32
{
    return f32((((gStrandFractions[(_S11 >> (u32(2)))] >> (((((_S11 & (u32(3)))) << (u32(3))))))) & (u32(255)))) * 0.0039215688593685627f;
}

fn JPH_HairMaterial_mWorldTransformInfluence_get_0( _S12 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S12].mWorldTransformInfluence_x_0, gMaterials[_S12].mWorldTransformInfluence_y_0, gMaterials[_S12].mWorldTransformInfluence_z_0, gMaterials[_S12].mWorldTransformInfluence_w_0);
}

fn JPH_Mat44Mul3x4Vec3_0( _S13 : vec3<f32>) -> vec3<f32>
{
    return gContext.cDeltaTransform[i32(0)].xyz * vec3<f32>(_S13.x) + gContext.cDeltaTransform[i32(1)].xyz * vec3<f32>(_S13.y) + gContext.cDeltaTransform[i32(2)].xyz * vec3<f32>(_S13.z) + gContext.cDeltaTransform[i32(3)].xyz;
}

fn JPH_Mat44Mul3x3Vec3_0( _S14 : vec3<f32>) -> vec3<f32>
{
    return gContext.cDeltaTransform[i32(0)].xyz * vec3<f32>(_S14.x) + gContext.cDeltaTransform[i32(1)].xyz * vec3<f32>(_S14.y) + gContext.cDeltaTransform[i32(2)].xyz * vec3<f32>(_S14.z);
}

@compute
@workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var vtx_0 : u32 = tid_0.x + gContext.cNumStrands;
    if((vtx_0 >= (gContext.cNumVertices)))
    {
        return;
    }
    if(IsVertexFixed_0(vtx_0))
    {
        return;
    }
    var strand_idx_0 : u32 = vtx_0 % gContext.cNumStrands;
    var _S15 : u32 = GetStrandMaterialIndex_0(strand_idx_0);
    var _S16 : f32 = GetVertexStrandFraction_0(vtx_0);
    var _S17 : JPH_HairPosition_std430_0 = gPositions[vtx_0];
    var pos_0 : JPH_HairPosition_0;
    pos_0.mPosition_x_0 = _S17.mPosition_x_0;
    pos_0.mPosition_y_0 = _S17.mPosition_y_0;
    pos_0.mPosition_z_0 = _S17.mPosition_z_0;
    pos_0.mRotation_x_0 = _S17.mRotation_x_0;
    pos_0.mRotation_y_0 = _S17.mRotation_y_0;
    pos_0.mRotation_z_0 = _S17.mRotation_z_0;
    pos_0.mRotation_w_0 = _S17.mRotation_w_0;
    var _S18 : JPH_HairVelocity_std430_0 = gVelocities[vtx_0];
    var vel_0 : JPH_HairVelocity_0;
    vel_0.mVelocity_x_0 = _S18.mVelocity_x_0;
    vel_0.mVelocity_y_0 = _S18.mVelocity_y_0;
    vel_0.mVelocity_z_0 = _S18.mVelocity_z_0;
    vel_0.mAngularVelocity_x_0 = _S18.mAngularVelocity_x_0;
    vel_0.mAngularVelocity_y_0 = _S18.mAngularVelocity_y_0;
    vel_0.mAngularVelocity_z_0 = _S18.mAngularVelocity_z_0;
    var influence_0 : f32 = GradientSamplerSample_0(JPH_HairMaterial_mWorldTransformInfluence_get_0(_S15), _S16);
    var _S19 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S17));
    var _S20 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S17));
    var _S21 : vec3<f32> = JPH_Mat44Mul3x4Vec3_0(_S20);
    var _S22 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S17));
    var _S23 : vec3<f32> = _S19 + vec3<f32>(influence_0) * (_S21 - _S22);
    pos_0.mPosition_x_0 = _S23.x;
    pos_0.mPosition_y_0 = _S23.y;
    pos_0.mPosition_z_0 = _S23.z;
    var _S24 : vec4<f32> = normalize(JPH_QuatMulQuat_0(vec4<f32>(influence_0) * gContext.cDeltaTransformQuat + vec4<f32>(0.0f, 0.0f, 0.0f, 1.0f - influence_0), JPH_HairPosition_mRotation_get_0(pos_0)));
    pos_0.mRotation_x_0 = _S24.x;
    pos_0.mRotation_y_0 = _S24.y;
    pos_0.mRotation_z_0 = _S24.z;
    pos_0.mRotation_w_0 = _S24.w;
    var _S25 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0(&(_S18));
    var _S26 : vec3<f32> = JPH_Mat44Mul3x3Vec3_0(_S25);
    vel_0.mVelocity_x_0 = _S26.x;
    vel_0.mVelocity_y_0 = _S26.y;
    vel_0.mVelocity_z_0 = _S26.z;
    var _S27 : vec3<f32> = JPH_Mat44Mul3x3Vec3_0(JPH_HairVelocity_mAngularVelocity_get_0(vel_0));
    vel_0.mAngularVelocity_x_0 = _S27.x;
    vel_0.mAngularVelocity_y_0 = _S27.y;
    vel_0.mAngularVelocity_z_0 = _S27.z;
    gPositions[vtx_0].mPosition_x_0 = pos_0.mPosition_x_0;
    gPositions[vtx_0].mPosition_y_0 = pos_0.mPosition_y_0;
    gPositions[vtx_0].mPosition_z_0 = pos_0.mPosition_z_0;
    gPositions[vtx_0].mRotation_x_0 = pos_0.mRotation_x_0;
    gPositions[vtx_0].mRotation_y_0 = pos_0.mRotation_y_0;
    gPositions[vtx_0].mRotation_z_0 = pos_0.mRotation_z_0;
    gPositions[vtx_0].mRotation_w_0 = pos_0.mRotation_w_0;
    gVelocities[vtx_0].mVelocity_x_0 = vel_0.mVelocity_x_0;
    gVelocities[vtx_0].mVelocity_y_0 = vel_0.mVelocity_y_0;
    gVelocities[vtx_0].mVelocity_z_0 = vel_0.mVelocity_z_0;
    gVelocities[vtx_0].mAngularVelocity_x_0 = vel_0.mAngularVelocity_x_0;
    gVelocities[vtx_0].mAngularVelocity_y_0 = vel_0.mAngularVelocity_y_0;
    gVelocities[vtx_0].mAngularVelocity_z_0 = vel_0.mAngularVelocity_z_0;
    return;
}

