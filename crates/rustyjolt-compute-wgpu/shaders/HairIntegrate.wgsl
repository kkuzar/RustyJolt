// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairIntegrate.hlsl. Do not change it.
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

@binding(6) @group(0) var<storage, read> gStrandMaterialIndex : array<u32>;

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

@binding(7) @group(0) var<storage, read> gMaterials : array<JPH_HairMaterial_std430_0>;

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

@binding(9) @group(0) var<storage, read_write> gPositions : array<JPH_HairPosition_std430_0>;

struct JPH_HairVelocity_std430_0
{
    @align(4) mVelocity_x_0 : f32,
    @align(4) mVelocity_y_0 : f32,
    @align(4) mVelocity_z_0 : f32,
    @align(4) mAngularVelocity_x_0 : f32,
    @align(4) mAngularVelocity_y_0 : f32,
    @align(4) mAngularVelocity_z_0 : f32,
};

@binding(8) @group(0) var<storage, read> gVelocities : array<JPH_HairVelocity_std430_0>;

@binding(10) @group(0) var<storage, read_write> gPreviousPositions : array<JPH_HairPosition_std430_0>;

@binding(5) @group(0) var<storage, read> gVelocityAndDensity : array<vec4<f32>>;

@binding(4) @group(0) var<storage, read> gNeutralDensity : array<f32>;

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

fn JPH_HairPosition_mPosition_get_1( this_1 : JPH_HairPosition_0) -> vec3<f32>
{
    return vec3<f32>(this_1.mPosition_x_0, this_1.mPosition_y_0, this_1.mPosition_z_0);
}

fn GridPositionToIndexAndFraction_0( inPosition_0 : vec3<f32>,  outIndex_0 : ptr<function, vec3<u32>>,  outFraction_0 : ptr<function, vec3<f32>>)
{
    var _S1 : vec3<f32> = min(max(inPosition_0 - gContext.cGridOffset, vec3<f32>(0.0f, 0.0f, 0.0f)) * gContext.cGridScale, gContext.cGridSizeMin1);
    var _S2 : vec3<u32> = min(vec3<u32>(_S1), gContext.cGridSizeMin2);
    (*outIndex_0) = _S2;
    (*outFraction_0) = _S1 - vec3<f32>(_S2);
    return;
}

fn GridIndexToBufferIndex_0( inIndex_0 : vec3<u32>) -> u32
{
    return inIndex_0.x + inIndex_0.y * gContext.cGridStride.y + inIndex_0.z * gContext.cGridStride.z;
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

fn JPH_HairVelocity_mVelocity_get_0( this_2 : JPH_HairVelocity_0) -> vec3<f32>
{
    return vec3<f32>(this_2.mVelocity_x_0, this_2.mVelocity_y_0, this_2.mVelocity_z_0);
}

fn GradientSamplerSample_0( inSampler_0 : vec4<f32>,  inStrandFraction_0 : f32) -> f32
{
    return min(inSampler_0.w, max(inSampler_0.z, inSampler_0.y + inStrandFraction_0 * inSampler_0.x));
}

fn DeltaDensity_0( inIndex_1 : u32) -> f32
{
    return gVelocityAndDensity[inIndex_1].w - gNeutralDensity[inIndex_1];
}

fn JPH_HairVelocity_mAngularVelocity_get_0( this_3 : JPH_HairVelocity_0) -> vec3<f32>
{
    return vec3<f32>(this_3.mAngularVelocity_x_0, this_3.mAngularVelocity_y_0, this_3.mAngularVelocity_z_0);
}

fn JPH_HairPosition_mRotation_get_0( this_4 : JPH_HairPosition_0) -> vec4<f32>
{
    return vec4<f32>(this_4.mRotation_x_0, this_4.mRotation_y_0, this_4.mRotation_z_0, this_4.mRotation_w_0);
}

fn JPH_QuatImaginaryMulQuat_0( inLHS_0 : vec3<f32>,  inRHS_0 : vec4<f32>) -> vec4<f32>
{
    var _S3 : f32 = inLHS_0.x;
    var _S4 : f32 = inRHS_0.w;
    var _S5 : f32 = inLHS_0.y;
    var _S6 : f32 = inRHS_0.z;
    var _S7 : f32 = inLHS_0.z;
    var _S8 : f32 = inRHS_0.y;
    var _S9 : f32 = - _S3;
    var _S10 : f32 = inRHS_0.x;
    return vec4<f32>(_S3 * _S4 + _S5 * _S6 - _S7 * _S8, _S9 * _S6 + _S5 * _S4 + _S7 * _S10, _S3 * _S8 - _S5 * _S10 + _S7 * _S4, _S9 * _S10 - _S5 * _S8 - _S7 * _S6);
}

fn IsVertexFixed_0( _S11 : u32) -> bool
{
    return ((gVerticesFixed[(_S11 >> (u32(5)))] & (((u32(1) << (((_S11 & (u32(31)))))))))) != u32(0);
}

fn GetStrandMaterialIndex_0( _S12 : u32) -> u32
{
    return (((gStrandMaterialIndex[(_S12 >> (u32(2)))] >> (((((_S12 & (u32(3)))) << (u32(3))))))) & (u32(255)));
}

fn GetVertexStrandFraction_0( _S13 : u32) -> f32
{
    return f32((((gStrandFractions[(_S13 >> (u32(2)))] >> (((((_S13 & (u32(3)))) << (u32(3))))))) & (u32(255)))) * 0.0039215688593685627f;
}

fn JPH_HairMaterial_mGridVelocityFactor_get_0( _S14 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S14].mGridVelocityFactor_x_0, gMaterials[_S14].mGridVelocityFactor_y_0, gMaterials[_S14].mGridVelocityFactor_z_0, gMaterials[_S14].mGridVelocityFactor_w_0);
}

fn ApplyGrid_0( _S15 : ptr<function, JPH_HairPosition_std430_0>,  _S16 : ptr<function, JPH_HairVelocity_0>,  _S17 : u32,  _S18 : f32)
{
    if(bool(select(u32(0), u32(1), !bool(gMaterials[_S17].mEnableGrid_0))))
    {
        return;
    }
    var _S19 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&((*_S15)));
    var index_0 : vec3<u32>;
    var ma_0 : vec3<f32>;
    GridPositionToIndexAndFraction_0(_S19, &(index_0), &(ma_0));
    var a_0 : vec3<f32> = vec3<f32>(1.0f, 1.0f, 1.0f) - ma_0;
    var adr_000_0 : u32 = GridIndexToBufferIndex_0(index_0);
    var adr_100_0 : u32 = adr_000_0 + u32(1);
    var adr_010_0 : u32 = adr_000_0 + gContext.cGridStride.y;
    var adr_110_0 : u32 = adr_010_0 + u32(1);
    var _S20 : f32 = a_0.x;
    var _S21 : f32 = a_0.y;
    var _S22 : f32 = _S20 * _S21;
    var _S23 : f32 = a_0.z;
    var _S24 : u32 = gContext.cGridStride.z;
    var _S25 : u32 = adr_000_0 + _S24;
    var _S26 : u32 = adr_100_0 + _S24;
    var _S27 : u32 = adr_010_0 + _S24;
    var _S28 : u32 = adr_110_0 + _S24;
    var _S29 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S16)) + vec3<f32>(GradientSamplerSample_0(JPH_HairMaterial_mGridVelocityFactor_get_0(_S17), _S18)) * (gVelocityAndDensity[adr_000_0].xyz * vec3<f32>((_S22 * _S23)) + gVelocityAndDensity[adr_100_0].xyz * vec3<f32>((ma_0.x * _S21 * _S23)) + gVelocityAndDensity[adr_010_0].xyz * vec3<f32>((_S20 * ma_0.y * _S23)) + gVelocityAndDensity[adr_110_0].xyz * vec3<f32>((ma_0.x * ma_0.y * _S23)) + gVelocityAndDensity[_S25].xyz * vec3<f32>((_S22 * ma_0.z)) + gVelocityAndDensity[_S26].xyz * vec3<f32>((ma_0.x * _S21 * ma_0.z)) + gVelocityAndDensity[_S27].xyz * vec3<f32>((_S20 * ma_0.y * ma_0.z)) + gVelocityAndDensity[_S28].xyz * vec3<f32>((ma_0.x * ma_0.y * ma_0.z)) - JPH_HairVelocity_mVelocity_get_0((*_S16)));
    (*_S16).mVelocity_x_0 = _S29.x;
    (*_S16).mVelocity_y_0 = _S29.y;
    (*_S16).mVelocity_z_0 = _S29.z;
    var dd000_0 : f32 = DeltaDensity_0(adr_000_0);
    var dd100_0 : f32 = DeltaDensity_0(adr_100_0);
    var dd010_0 : f32 = DeltaDensity_0(adr_010_0);
    var dd110_0 : f32 = DeltaDensity_0(adr_110_0);
    var dd001_0 : f32 = DeltaDensity_0(_S25);
    var dd101_0 : f32 = DeltaDensity_0(_S26);
    var dd011_0 : f32 = DeltaDensity_0(_S27);
    var dd111_0 : f32 = DeltaDensity_0(_S28);
    var _S30 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S16)) + vec3<f32>(gMaterials[_S17].mGridDensityForceFactor_0) * vec3<f32>(_S21 * _S23 * (dd000_0 - dd100_0) + ma_0.y * _S23 * (dd010_0 - dd110_0) + _S21 * ma_0.z * (dd001_0 - dd101_0) + ma_0.y * ma_0.z * (dd011_0 - dd111_0), _S20 * _S23 * (dd000_0 - dd010_0) + ma_0.x * _S23 * (dd100_0 - dd110_0) + _S20 * ma_0.z * (dd001_0 - dd011_0) + ma_0.x * ma_0.z * (dd101_0 - dd111_0), _S22 * (dd000_0 - dd001_0) + ma_0.x * _S21 * (dd100_0 - dd101_0) + _S20 * ma_0.y * (dd010_0 - dd011_0) + ma_0.x * ma_0.y * (dd110_0 - dd111_0)) * vec3<f32>(gContext.cDeltaTime);
    (*_S16).mVelocity_x_0 = _S30.x;
    (*_S16).mVelocity_y_0 = _S30.y;
    (*_S16).mVelocity_z_0 = _S30.z;
    return;
}

fn JPH_HairMaterial_mGravityFactor_get_0( _S31 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S31].mGravityFactor_x_0, gMaterials[_S31].mGravityFactor_y_0, gMaterials[_S31].mGravityFactor_z_0, gMaterials[_S31].mGravityFactor_w_0);
}

fn Integrate_0( _S32 : ptr<function, JPH_HairPosition_0>,  _S33 : JPH_HairVelocity_0,  _S34 : u32,  _S35 : f32)
{
    var vel_0 : JPH_HairVelocity_0 = _S33;
    var _S36 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0(_S33) + gContext.cSubStepGravity * vec3<f32>(GradientSamplerSample_0(JPH_HairMaterial_mGravityFactor_get_0(_S34), _S35));
    vel_0.mVelocity_x_0 = _S36.x;
    vel_0.mVelocity_y_0 = _S36.y;
    vel_0.mVelocity_z_0 = _S36.z;
    var _S37 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0(vel_0) * vec3<f32>(gMaterials[_S34].mExpLinearDampingDeltaTime_0);
    vel_0.mVelocity_x_0 = _S37.x;
    vel_0.mVelocity_y_0 = _S37.y;
    vel_0.mVelocity_z_0 = _S37.z;
    var _S38 : vec3<f32> = JPH_HairVelocity_mAngularVelocity_get_0(vel_0) * vec3<f32>(gMaterials[_S34].mExpAngularDampingDeltaTime_0);
    vel_0.mAngularVelocity_x_0 = _S38.x;
    vel_0.mAngularVelocity_y_0 = _S38.y;
    vel_0.mAngularVelocity_z_0 = _S38.z;
    var _S39 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S32)) + JPH_HairVelocity_mVelocity_get_0(vel_0) * vec3<f32>(gContext.cDeltaTime);
    (*_S32).mPosition_x_0 = _S39.x;
    (*_S32).mPosition_y_0 = _S39.y;
    (*_S32).mPosition_z_0 = _S39.z;
    var rotation_0 : vec4<f32> = JPH_HairPosition_mRotation_get_0((*_S32));
    var _S40 : vec4<f32> = normalize(rotation_0 + vec4<f32>(gContext.cHalfDeltaTime) * JPH_QuatImaginaryMulQuat_0(JPH_HairVelocity_mAngularVelocity_get_0(vel_0), rotation_0));
    (*_S32).mRotation_x_0 = _S40.x;
    (*_S32).mRotation_y_0 = _S40.y;
    (*_S32).mRotation_z_0 = _S40.z;
    (*_S32).mRotation_w_0 = _S40.w;
    return;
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
    var _S41 : u32 = GetStrandMaterialIndex_0(strand_idx_0);
    var _S42 : f32 = GetVertexStrandFraction_0(vtx_0);
    var _S43 : JPH_HairPosition_std430_0 = gPositions[vtx_0];
    var pos_0 : JPH_HairPosition_0;
    pos_0.mPosition_x_0 = _S43.mPosition_x_0;
    pos_0.mPosition_y_0 = _S43.mPosition_y_0;
    pos_0.mPosition_z_0 = _S43.mPosition_z_0;
    pos_0.mRotation_x_0 = _S43.mRotation_x_0;
    pos_0.mRotation_y_0 = _S43.mRotation_y_0;
    pos_0.mRotation_z_0 = _S43.mRotation_z_0;
    pos_0.mRotation_w_0 = _S43.mRotation_w_0;
    var _S44 : JPH_HairVelocity_std430_0 = gVelocities[vtx_0];
    var vel_1 : JPH_HairVelocity_0;
    vel_1.mVelocity_x_0 = _S44.mVelocity_x_0;
    vel_1.mVelocity_y_0 = _S44.mVelocity_y_0;
    vel_1.mVelocity_z_0 = _S44.mVelocity_z_0;
    vel_1.mAngularVelocity_x_0 = _S44.mAngularVelocity_x_0;
    vel_1.mAngularVelocity_y_0 = _S44.mAngularVelocity_y_0;
    vel_1.mAngularVelocity_z_0 = _S44.mAngularVelocity_z_0;
    gPreviousPositions[vtx_0] = gPositions[vtx_0];
    ApplyGrid_0(&(_S43), &(vel_1), _S41, _S42);
    Integrate_0(&(pos_0), vel_1, _S41, _S42);
    gPositions[vtx_0].mPosition_x_0 = pos_0.mPosition_x_0;
    gPositions[vtx_0].mPosition_y_0 = pos_0.mPosition_y_0;
    gPositions[vtx_0].mPosition_z_0 = pos_0.mPosition_z_0;
    gPositions[vtx_0].mRotation_x_0 = pos_0.mRotation_x_0;
    gPositions[vtx_0].mRotation_y_0 = pos_0.mRotation_y_0;
    gPositions[vtx_0].mRotation_z_0 = pos_0.mRotation_z_0;
    gPositions[vtx_0].mRotation_w_0 = pos_0.mRotation_w_0;
    return;
}

