// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairUpdateVelocityIntegrate.hlsl. Do not change it.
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

@binding(8) @group(0) var<storage, read> gStrandMaterialIndex : array<u32>;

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

@binding(9) @group(0) var<storage, read> gMaterials : array<JPH_HairMaterial_std430_0>;

@binding(3) @group(0) var<storage, read> gStrandFractions : array<u32>;

@binding(4) @group(0) var<storage, read> gInitialPositions_mData_0 : array<f32>;

@binding(5) @group(0) var<storage, read> gInitialBishops : array<u32>;

struct JPH_HairGlobalPoseTransform_std430_0
{
    @align(4) mPosition_x_0 : f32,
    @align(4) mPosition_y_0 : f32,
    @align(4) mPosition_z_0 : f32,
    @align(4) mRotation_x_0 : f32,
    @align(4) mRotation_y_0 : f32,
    @align(4) mRotation_z_0 : f32,
    @align(4) mRotation_w_0 : f32,
};

@binding(10) @group(0) var<storage, read> gGlobalPoseTransforms : array<JPH_HairGlobalPoseTransform_std430_0>;

struct JPH_HairPosition_std430_0
{
    @align(4) mPosition_x_1 : f32,
    @align(4) mPosition_y_1 : f32,
    @align(4) mPosition_z_1 : f32,
    @align(4) mRotation_x_1 : f32,
    @align(4) mRotation_y_1 : f32,
    @align(4) mRotation_z_1 : f32,
    @align(4) mRotation_w_1 : f32,
};

@binding(14) @group(0) var<storage, read_write> gPositions : array<JPH_HairPosition_std430_0>;

@binding(13) @group(0) var<storage, read_write> gPreviousPositions : array<JPH_HairPosition_std430_0>;

struct JPH_HairCollisionPlane_std430_0
{
    @align(4) mPlane_x_0 : f32,
    @align(4) mPlane_y_0 : f32,
    @align(4) mPlane_z_0 : f32,
    @align(4) mPlane_w_0 : f32,
    @align(4) mShapeIndex_0 : u32,
};

@binding(12) @group(0) var<storage, read> gCollisionPlanes : array<JPH_HairCollisionPlane_std430_0>;

struct JPH_HairCollisionShape_std430_0
{
    @align(4) mCenterOfMass_x_0 : f32,
    @align(4) mCenterOfMass_y_0 : f32,
    @align(4) mCenterOfMass_z_0 : f32,
    @align(4) mLinearVelocity_x_0 : f32,
    @align(4) mLinearVelocity_y_0 : f32,
    @align(4) mLinearVelocity_z_0 : f32,
    @align(4) mAngularVelocity_x_0 : f32,
    @align(4) mAngularVelocity_y_0 : f32,
    @align(4) mAngularVelocity_z_0 : f32,
};

@binding(11) @group(0) var<storage, read> gCollisionShapes : array<JPH_HairCollisionShape_std430_0>;

struct SLANG_ParameterGroup_gIterationContext_std140_0
{
    @align(16) cAccumulatedDeltaTime : f32,
    @align(4) cIterationFraction : f32,
};

@binding(1) @group(0) var<uniform> gIterationContext : SLANG_ParameterGroup_gIterationContext_std140_0;
@binding(7) @group(0) var<storage, read> gVelocityAndDensity : array<vec4<f32>>;

@binding(6) @group(0) var<storage, read> gNeutralDensity : array<f32>;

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

fn GradientSamplerSample_0( inSampler_0 : vec4<f32>,  inStrandFraction_0 : f32) -> f32
{
    return min(inSampler_0.w, max(inSampler_0.z, inSampler_0.y + inStrandFraction_0 * inSampler_0.x));
}

fn JPH_HairGlobalPoseTransform_mPosition_get_0( this_0 : ptr<function, JPH_HairGlobalPoseTransform_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_0).mPosition_x_0, (*this_0).mPosition_y_0, (*this_0).mPosition_z_0);
}

fn JPH_HairGlobalPoseTransform_mRotation_get_0( this_1 : ptr<function, JPH_HairGlobalPoseTransform_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_1).mRotation_x_0, (*this_1).mRotation_y_0, (*this_1).mRotation_z_0, (*this_1).mRotation_w_0);
}

fn JPH_QuatMulVec3_0( inLHS_0 : vec4<f32>,  inRHS_0 : vec3<f32>) -> vec3<f32>
{
    var v_xyz_0 : vec3<f32> = inLHS_0.xyz;
    var v_yzx_0 : vec3<f32> = inLHS_0.yzx;
    var q_cross_p_0 : vec3<f32> = (inRHS_0.yzx * v_xyz_0 - v_yzx_0 * inRHS_0).yzx;
    var v_2 : vec3<f32> = vec3<f32>(inLHS_0.w) * q_cross_p_0 + (q_cross_p_0.yzx * v_xyz_0 - v_yzx_0 * q_cross_p_0).yzx;
    return inRHS_0 + (v_2 + v_2);
}

fn JPH_QuatMulQuat_0( inLHS_1 : vec4<f32>,  inRHS_1 : vec4<f32>) -> vec4<f32>
{
    var _S1 : f32 = inLHS_1.w;
    var _S2 : f32 = inRHS_1.x;
    var _S3 : f32 = inLHS_1.x;
    var _S4 : f32 = inRHS_1.w;
    var _S5 : f32 = inLHS_1.y;
    var _S6 : f32 = inRHS_1.z;
    var _S7 : f32 = inLHS_1.z;
    var _S8 : f32 = inRHS_1.y;
    return vec4<f32>(_S1 * _S2 + _S3 * _S4 + _S5 * _S6 - _S7 * _S8, _S1 * _S8 - _S3 * _S6 + _S5 * _S4 + _S7 * _S2, _S1 * _S6 + _S3 * _S8 - _S5 * _S2 + _S7 * _S4, _S1 * _S4 - _S3 * _S2 - _S5 * _S8 - _S7 * _S6);
}

fn JPH_HairPosition_mPosition_get_0( this_2 : ptr<function, JPH_HairPosition_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_2).mPosition_x_1, (*this_2).mPosition_y_1, (*this_2).mPosition_z_1);
}

struct JPH_HairPosition_0
{
     mPosition_x_1 : f32,
     mPosition_y_1 : f32,
     mPosition_z_1 : f32,
     mRotation_x_1 : f32,
     mRotation_y_1 : f32,
     mRotation_z_1 : f32,
     mRotation_w_1 : f32,
};

fn JPH_HairPosition_mPosition_get_1( this_3 : JPH_HairPosition_0) -> vec3<f32>
{
    return vec3<f32>(this_3.mPosition_x_1, this_3.mPosition_y_1, this_3.mPosition_z_1);
}

fn JPH_HairPosition_mRotation_get_0( this_4 : ptr<function, JPH_HairPosition_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_4).mRotation_x_1, (*this_4).mRotation_y_1, (*this_4).mRotation_z_1, (*this_4).mRotation_w_1);
}

fn JPH_HairPosition_mRotation_get_1( this_5 : JPH_HairPosition_0) -> vec4<f32>
{
    return vec4<f32>(this_5.mRotation_x_1, this_5.mRotation_y_1, this_5.mRotation_z_1, this_5.mRotation_w_1);
}

fn JPH_QuatConjugate_0( inRotation_0 : vec4<f32>) -> vec4<f32>
{
    return vec4<f32>(- inRotation_0.x, - inRotation_0.y, - inRotation_0.z, inRotation_0.w);
}

fn JPH_HairCollisionPlane_mPlane_get_0( this_6 : ptr<function, JPH_HairCollisionPlane_std430_0>) -> vec4<f32>
{
    return vec4<f32>((*this_6).mPlane_x_0, (*this_6).mPlane_y_0, (*this_6).mPlane_z_0, (*this_6).mPlane_w_0);
}

fn JPH_PlaneSignedDistance_0( inPlane_0 : vec4<f32>,  inPoint_0 : vec3<f32>) -> f32
{
    return dot(inPoint_0, inPlane_0.xyz) + inPlane_0.w;
}

fn JPH_PlaneGetNormal_0( inPlane_1 : vec4<f32>) -> vec3<f32>
{
    return inPlane_1.xyz;
}

fn JPH_HairCollisionShape_mLinearVelocity_get_0( this_7 : ptr<function, JPH_HairCollisionShape_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_7).mLinearVelocity_x_0, (*this_7).mLinearVelocity_y_0, (*this_7).mLinearVelocity_z_0);
}

fn JPH_HairCollisionShape_mAngularVelocity_get_0( this_8 : ptr<function, JPH_HairCollisionShape_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_8).mAngularVelocity_x_0, (*this_8).mAngularVelocity_y_0, (*this_8).mAngularVelocity_z_0);
}

fn JPH_HairCollisionShape_mCenterOfMass_get_0( this_9 : ptr<function, JPH_HairCollisionShape_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_9).mCenterOfMass_x_0, (*this_9).mCenterOfMass_y_0, (*this_9).mCenterOfMass_z_0);
}

struct JPH_HairVelocity_0
{
     mVelocity_x_0 : f32,
     mVelocity_y_0 : f32,
     mVelocity_z_0 : f32,
     mAngularVelocity_x_1 : f32,
     mAngularVelocity_y_1 : f32,
     mAngularVelocity_z_1 : f32,
};

fn JPH_HairVelocity_mVelocity_get_0( this_10 : JPH_HairVelocity_0) -> vec3<f32>
{
    return vec3<f32>(this_10.mVelocity_x_0, this_10.mVelocity_y_0, this_10.mVelocity_z_0);
}

fn JPH_HairVelocity_mAngularVelocity_get_0( this_11 : JPH_HairVelocity_0) -> vec3<f32>
{
    return vec3<f32>(this_11.mAngularVelocity_x_1, this_11.mAngularVelocity_y_1, this_11.mAngularVelocity_z_1);
}

fn GridPositionToIndexAndFraction_0( inPosition_0 : vec3<f32>,  outIndex_0 : ptr<function, vec3<u32>>,  outFraction_0 : ptr<function, vec3<f32>>)
{
    var _S9 : vec3<f32> = min(max(inPosition_0 - gContext.cGridOffset, vec3<f32>(0.0f, 0.0f, 0.0f)) * gContext.cGridScale, gContext.cGridSizeMin1);
    var _S10 : vec3<u32> = min(vec3<u32>(_S9), gContext.cGridSizeMin2);
    (*outIndex_0) = _S10;
    (*outFraction_0) = _S9 - vec3<f32>(_S10);
    return;
}

fn GridIndexToBufferIndex_0( inIndex_0 : vec3<u32>) -> u32
{
    return inIndex_0.x + inIndex_0.y * gContext.cGridStride.y + inIndex_0.z * gContext.cGridStride.z;
}

fn DeltaDensity_0( inIndex_1 : u32) -> f32
{
    return gVelocityAndDensity[inIndex_1].w - gNeutralDensity[inIndex_1];
}

fn JPH_QuatImaginaryMulQuat_0( inLHS_2 : vec3<f32>,  inRHS_2 : vec4<f32>) -> vec4<f32>
{
    var _S11 : f32 = inLHS_2.x;
    var _S12 : f32 = inRHS_2.w;
    var _S13 : f32 = inLHS_2.y;
    var _S14 : f32 = inRHS_2.z;
    var _S15 : f32 = inLHS_2.z;
    var _S16 : f32 = inRHS_2.y;
    var _S17 : f32 = - _S11;
    var _S18 : f32 = inRHS_2.x;
    return vec4<f32>(_S11 * _S12 + _S13 * _S14 - _S15 * _S16, _S17 * _S14 + _S13 * _S12 + _S15 * _S18, _S11 * _S16 - _S13 * _S18 + _S15 * _S12, _S17 * _S18 - _S13 * _S16 - _S15 * _S14);
}

fn IsVertexFixed_0( _S19 : u32) -> bool
{
    return ((gVerticesFixed[(_S19 >> (u32(5)))] & (((u32(1) << (((_S19 & (u32(31)))))))))) != u32(0);
}

fn GetStrandMaterialIndex_0( _S20 : u32) -> u32
{
    return (((gStrandMaterialIndex[(_S20 >> (u32(2)))] >> (((((_S20 & (u32(3)))) << (u32(3))))))) & (u32(255)));
}

fn GetVertexStrandFraction_0( _S21 : u32) -> f32
{
    return f32((((gStrandFractions[(_S21 >> (u32(2)))] >> (((((_S21 & (u32(3)))) << (u32(3))))))) & (u32(255)))) * 0.0039215688593685627f;
}

fn JPH_Float3Buffer_operatorx5Bx5D_get_0( _S22 : u32) -> vec3<f32>
{
    var i_0 : u32 = u32(3) * _S22;
    return vec3<f32>(gInitialPositions_mData_0[i_0], gInitialPositions_mData_0[i_0 + u32(1)], gInitialPositions_mData_0[i_0 + u32(2)]);
}

fn JPH_HairMaterial_mSkinGlobalPose_get_0( _S23 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S23].mSkinGlobalPose_x_0, gMaterials[_S23].mSkinGlobalPose_y_0, gMaterials[_S23].mSkinGlobalPose_z_0, gMaterials[_S23].mSkinGlobalPose_w_0);
}

fn JPH_HairMaterial_mGlobalPose_get_0( _S24 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S24].mGlobalPose_x_0, gMaterials[_S24].mGlobalPose_y_0, gMaterials[_S24].mGlobalPose_z_0, gMaterials[_S24].mGlobalPose_w_0);
}

fn ApplyGlobalPose_0( _S25 : ptr<function, JPH_HairPosition_0>,  _S26 : vec3<f32>,  _S27 : vec4<f32>,  _S28 : ptr<function, JPH_HairGlobalPoseTransform_std430_0>,  _S29 : u32,  _S30 : f32)
{
    var skin_factor_0 : f32 = GradientSamplerSample_0(JPH_HairMaterial_mSkinGlobalPose_get_0(_S29), _S30);
    var _S31 : vec3<f32> = JPH_HairGlobalPoseTransform_mPosition_get_0(&((*_S28)));
    var _S32 : vec4<f32> = JPH_HairGlobalPoseTransform_mRotation_get_0(&((*_S28)));
    var in_rotation_0 : vec4<f32> = _S27 + vec4<f32>(skin_factor_0) * (JPH_QuatMulQuat_0(_S32, _S27) - _S27);
    var pose_factor_0 : f32 = GradientSamplerSample_0(JPH_HairMaterial_mGlobalPose_get_0(_S29), _S30);
    var _S33 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S25)) + vec3<f32>(pose_factor_0) * (_S26 + vec3<f32>(skin_factor_0) * (_S31 + JPH_QuatMulVec3_0(_S32, _S26) - _S26) - JPH_HairPosition_mPosition_get_1((*_S25)));
    (*_S25).mPosition_x_1 = _S33.x;
    (*_S25).mPosition_y_1 = _S33.y;
    (*_S25).mPosition_z_1 = _S33.z;
    var _S34 : vec4<f32> = JPH_HairPosition_mRotation_get_1((*_S25)) + vec4<f32>(pose_factor_0) * (in_rotation_0 - JPH_HairPosition_mRotation_get_1((*_S25)));
    (*_S25).mRotation_x_1 = _S34.x;
    (*_S25).mRotation_y_1 = _S34.y;
    (*_S25).mRotation_z_1 = _S34.z;
    (*_S25).mRotation_w_1 = _S34.w;
    var _S35 : vec4<f32> = normalize(JPH_HairPosition_mRotation_get_1((*_S25)));
    (*_S25).mRotation_x_1 = _S35.x;
    (*_S25).mRotation_y_1 = _S35.y;
    (*_S25).mRotation_z_1 = _S35.z;
    (*_S25).mRotation_w_1 = _S35.w;
    return;
}

fn JPH_HairMaterial_mHairRadius_get_0( _S36 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S36].mHairRadius_x_0, gMaterials[_S36].mHairRadius_y_0, gMaterials[_S36].mHairRadius_z_0, gMaterials[_S36].mHairRadius_w_0);
}

fn ApplyCollisionAndUpdateVelocity_0( _S37 : u32,  _S38 : ptr<function, JPH_HairPosition_0>,  _S39 : ptr<function, JPH_HairPosition_std430_0>,  _S40 : u32,  _S41 : f32,  _S42 : ptr<function, JPH_HairVelocity_0>)
{
    var _S43 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S38));
    var _S44 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&((*_S39)));
    var _S45 : vec3<f32> = (_S43 - _S44) / vec3<f32>(gContext.cDeltaTime);
    (*_S42).mVelocity_x_0 = _S45.x;
    (*_S42).mVelocity_y_0 = _S45.y;
    (*_S42).mVelocity_z_0 = _S45.z;
    var _S46 : f32 = gContext.cTwoDivDeltaTime;
    var _S47 : vec4<f32> = JPH_HairPosition_mRotation_get_1((*_S38));
    var _S48 : vec4<f32> = JPH_HairPosition_mRotation_get_0(&((*_S39)));
    var _S49 : vec3<f32> = vec3<f32>(_S46) * JPH_QuatMulQuat_0(_S47, JPH_QuatConjugate_0(_S48)).xyz;
    (*_S42).mAngularVelocity_x_1 = _S49.x;
    (*_S42).mAngularVelocity_y_1 = _S49.y;
    (*_S42).mAngularVelocity_z_1 = _S49.z;
    if(bool(gMaterials[_S40].mEnableCollision_0))
    {
        var _S50 : JPH_HairCollisionPlane_std430_0 = gCollisionPlanes[_S37];
        var _S51 : vec4<f32> = JPH_HairCollisionPlane_mPlane_get_0(&(_S50));
        var distance_to_plane_0 : f32 = JPH_PlaneSignedDistance_0(_S51, JPH_HairPosition_mPosition_get_1((*_S38)));
        var contact_normal_0 : vec3<f32> = JPH_PlaneGetNormal_0(_S51);
        var point_on_plane_0 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S38)) - vec3<f32>(distance_to_plane_0) * contact_normal_0;
        var _S52 : JPH_HairCollisionShape_std430_0 = gCollisionShapes[_S50.mShapeIndex_0];
        var _S53 : vec3<f32> = JPH_HairCollisionShape_mLinearVelocity_get_0(&(_S52));
        var _S54 : vec3<f32> = JPH_HairCollisionShape_mAngularVelocity_get_0(&(_S52));
        var _S55 : vec3<f32> = JPH_HairCollisionShape_mCenterOfMass_get_0(&(_S52));
        var plane_velocity_0 : vec3<f32> = _S53 + cross(_S54, point_on_plane_0 - _S55);
        var projected_distance_0 : f32 = - distance_to_plane_0 + dot(plane_velocity_0, contact_normal_0) * gIterationContext.cAccumulatedDeltaTime + GradientSamplerSample_0(JPH_HairMaterial_mHairRadius_get_0(_S40), _S41);
        if((projected_distance_0 > 0.0f))
        {
            var _S56 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S38)) + contact_normal_0 * vec3<f32>(projected_distance_0);
            (*_S38).mPosition_x_1 = _S56.x;
            (*_S38).mPosition_y_1 = _S56.y;
            (*_S38).mPosition_z_1 = _S56.z;
            var v_relative_0 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S42)) - plane_velocity_0;
            var v_relative_dot_normal_0 : f32 = dot(contact_normal_0, v_relative_0);
            if((v_relative_dot_normal_0 < 0.0f))
            {
                var v_normal_0 : vec3<f32> = contact_normal_0 * vec3<f32>(v_relative_dot_normal_0);
                var v_tangential_0 : vec3<f32> = v_relative_0 - v_normal_0;
                var v_tangential_length_0 : f32 = length(v_tangential_0);
                if((v_tangential_length_0 > 0.0f))
                {
                    var _S57 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S42)) - v_tangential_0 * vec3<f32>(min(gMaterials[_S40].mFriction_0 * projected_distance_0 / (v_tangential_length_0 * gContext.cDeltaTime), 1.0f));
                    (*_S42).mVelocity_x_0 = _S57.x;
                    (*_S42).mVelocity_y_0 = _S57.y;
                    (*_S42).mVelocity_z_0 = _S57.z;
                }
                var _S58 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S42)) - v_normal_0;
                (*_S42).mVelocity_x_0 = _S58.x;
                (*_S42).mVelocity_y_0 = _S58.y;
                (*_S42).mVelocity_z_0 = _S58.z;
            }
        }
    }
    return;
}

fn LimitVelocity_0( _S59 : ptr<function, JPH_HairVelocity_0>,  _S60 : u32)
{
    var linear_velocity_sq_0 : f32 = dot(JPH_HairVelocity_mVelocity_get_0((*_S59)), JPH_HairVelocity_mVelocity_get_0((*_S59)));
    var _S61 : f32 = gMaterials[_S60].mMaxLinearVelocitySq_0;
    if((linear_velocity_sq_0 > (gMaterials[_S60].mMaxLinearVelocitySq_0)))
    {
        var _S62 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S59)) * vec3<f32>(sqrt(_S61 / linear_velocity_sq_0));
        (*_S59).mVelocity_x_0 = _S62.x;
        (*_S59).mVelocity_y_0 = _S62.y;
        (*_S59).mVelocity_z_0 = _S62.z;
    }
    var angular_velocity_sq_0 : f32 = dot(JPH_HairVelocity_mAngularVelocity_get_0((*_S59)), JPH_HairVelocity_mAngularVelocity_get_0((*_S59)));
    var _S63 : f32 = gMaterials[_S60].mMaxAngularVelocitySq_0;
    if((angular_velocity_sq_0 > (gMaterials[_S60].mMaxAngularVelocitySq_0)))
    {
        var _S64 : vec3<f32> = JPH_HairVelocity_mAngularVelocity_get_0((*_S59)) * vec3<f32>(sqrt(_S63 / angular_velocity_sq_0));
        (*_S59).mAngularVelocity_x_1 = _S64.x;
        (*_S59).mAngularVelocity_y_1 = _S64.y;
        (*_S59).mAngularVelocity_z_1 = _S64.z;
    }
    return;
}

fn JPH_HairMaterial_mGridVelocityFactor_get_0( _S65 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S65].mGridVelocityFactor_x_0, gMaterials[_S65].mGridVelocityFactor_y_0, gMaterials[_S65].mGridVelocityFactor_z_0, gMaterials[_S65].mGridVelocityFactor_w_0);
}

fn ApplyGrid_0( _S66 : JPH_HairPosition_0,  _S67 : ptr<function, JPH_HairVelocity_0>,  _S68 : u32,  _S69 : f32)
{
    if(bool(select(u32(0), u32(1), !bool(gMaterials[_S68].mEnableGrid_0))))
    {
        return;
    }
    var index_0 : vec3<u32>;
    var ma_0 : vec3<f32>;
    GridPositionToIndexAndFraction_0(JPH_HairPosition_mPosition_get_1(_S66), &(index_0), &(ma_0));
    var a_0 : vec3<f32> = vec3<f32>(1.0f, 1.0f, 1.0f) - ma_0;
    var adr_000_0 : u32 = GridIndexToBufferIndex_0(index_0);
    var adr_100_0 : u32 = adr_000_0 + u32(1);
    var adr_010_0 : u32 = adr_000_0 + gContext.cGridStride.y;
    var adr_110_0 : u32 = adr_010_0 + u32(1);
    var _S70 : f32 = a_0.x;
    var _S71 : f32 = a_0.y;
    var _S72 : f32 = _S70 * _S71;
    var _S73 : f32 = a_0.z;
    var _S74 : u32 = gContext.cGridStride.z;
    var _S75 : u32 = adr_000_0 + _S74;
    var _S76 : u32 = adr_100_0 + _S74;
    var _S77 : u32 = adr_010_0 + _S74;
    var _S78 : u32 = adr_110_0 + _S74;
    var _S79 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S67)) + vec3<f32>(GradientSamplerSample_0(JPH_HairMaterial_mGridVelocityFactor_get_0(_S68), _S69)) * (gVelocityAndDensity[adr_000_0].xyz * vec3<f32>((_S72 * _S73)) + gVelocityAndDensity[adr_100_0].xyz * vec3<f32>((ma_0.x * _S71 * _S73)) + gVelocityAndDensity[adr_010_0].xyz * vec3<f32>((_S70 * ma_0.y * _S73)) + gVelocityAndDensity[adr_110_0].xyz * vec3<f32>((ma_0.x * ma_0.y * _S73)) + gVelocityAndDensity[_S75].xyz * vec3<f32>((_S72 * ma_0.z)) + gVelocityAndDensity[_S76].xyz * vec3<f32>((ma_0.x * _S71 * ma_0.z)) + gVelocityAndDensity[_S77].xyz * vec3<f32>((_S70 * ma_0.y * ma_0.z)) + gVelocityAndDensity[_S78].xyz * vec3<f32>((ma_0.x * ma_0.y * ma_0.z)) - JPH_HairVelocity_mVelocity_get_0((*_S67)));
    (*_S67).mVelocity_x_0 = _S79.x;
    (*_S67).mVelocity_y_0 = _S79.y;
    (*_S67).mVelocity_z_0 = _S79.z;
    var dd000_0 : f32 = DeltaDensity_0(adr_000_0);
    var dd100_0 : f32 = DeltaDensity_0(adr_100_0);
    var dd010_0 : f32 = DeltaDensity_0(adr_010_0);
    var dd110_0 : f32 = DeltaDensity_0(adr_110_0);
    var dd001_0 : f32 = DeltaDensity_0(_S75);
    var dd101_0 : f32 = DeltaDensity_0(_S76);
    var dd011_0 : f32 = DeltaDensity_0(_S77);
    var dd111_0 : f32 = DeltaDensity_0(_S78);
    var _S80 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S67)) + vec3<f32>(gMaterials[_S68].mGridDensityForceFactor_0) * vec3<f32>(_S71 * _S73 * (dd000_0 - dd100_0) + ma_0.y * _S73 * (dd010_0 - dd110_0) + _S71 * ma_0.z * (dd001_0 - dd101_0) + ma_0.y * ma_0.z * (dd011_0 - dd111_0), _S70 * _S73 * (dd000_0 - dd010_0) + ma_0.x * _S73 * (dd100_0 - dd110_0) + _S70 * ma_0.z * (dd001_0 - dd011_0) + ma_0.x * ma_0.z * (dd101_0 - dd111_0), _S72 * (dd000_0 - dd001_0) + ma_0.x * _S71 * (dd100_0 - dd101_0) + _S70 * ma_0.y * (dd010_0 - dd011_0) + ma_0.x * ma_0.y * (dd110_0 - dd111_0)) * vec3<f32>(gContext.cDeltaTime);
    (*_S67).mVelocity_x_0 = _S80.x;
    (*_S67).mVelocity_y_0 = _S80.y;
    (*_S67).mVelocity_z_0 = _S80.z;
    return;
}

fn JPH_HairMaterial_mGravityFactor_get_0( _S81 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S81].mGravityFactor_x_0, gMaterials[_S81].mGravityFactor_y_0, gMaterials[_S81].mGravityFactor_z_0, gMaterials[_S81].mGravityFactor_w_0);
}

fn Integrate_0( _S82 : ptr<function, JPH_HairPosition_0>,  _S83 : JPH_HairVelocity_0,  _S84 : u32,  _S85 : f32)
{
    var vel_0 : JPH_HairVelocity_0 = _S83;
    var _S86 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0(_S83) + gContext.cSubStepGravity * vec3<f32>(GradientSamplerSample_0(JPH_HairMaterial_mGravityFactor_get_0(_S84), _S85));
    vel_0.mVelocity_x_0 = _S86.x;
    vel_0.mVelocity_y_0 = _S86.y;
    vel_0.mVelocity_z_0 = _S86.z;
    var _S87 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0(vel_0) * vec3<f32>(gMaterials[_S84].mExpLinearDampingDeltaTime_0);
    vel_0.mVelocity_x_0 = _S87.x;
    vel_0.mVelocity_y_0 = _S87.y;
    vel_0.mVelocity_z_0 = _S87.z;
    var _S88 : vec3<f32> = JPH_HairVelocity_mAngularVelocity_get_0(vel_0) * vec3<f32>(gMaterials[_S84].mExpAngularDampingDeltaTime_0);
    vel_0.mAngularVelocity_x_1 = _S88.x;
    vel_0.mAngularVelocity_y_1 = _S88.y;
    vel_0.mAngularVelocity_z_1 = _S88.z;
    var _S89 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S82)) + JPH_HairVelocity_mVelocity_get_0(vel_0) * vec3<f32>(gContext.cDeltaTime);
    (*_S82).mPosition_x_1 = _S89.x;
    (*_S82).mPosition_y_1 = _S89.y;
    (*_S82).mPosition_z_1 = _S89.z;
    var rotation_0 : vec4<f32> = JPH_HairPosition_mRotation_get_1((*_S82));
    var _S90 : vec4<f32> = normalize(rotation_0 + vec4<f32>(gContext.cHalfDeltaTime) * JPH_QuatImaginaryMulQuat_0(JPH_HairVelocity_mAngularVelocity_get_0(vel_0), rotation_0));
    (*_S82).mRotation_x_1 = _S90.x;
    (*_S82).mRotation_y_1 = _S90.y;
    (*_S82).mRotation_z_1 = _S90.z;
    (*_S82).mRotation_w_1 = _S90.w;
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
    var _S91 : u32 = GetStrandMaterialIndex_0(strand_idx_0);
    var _S92 : f32 = GetVertexStrandFraction_0(vtx_0);
    var _S93 : vec3<f32> = JPH_Float3Buffer_operatorx5Bx5D_get_0(vtx_0);
    var initial_bishop_0 : vec4<f32> = JPH_QuatDecompress_0(gInitialBishops[vtx_0]);
    var _S94 : JPH_HairGlobalPoseTransform_std430_0 = gGlobalPoseTransforms[strand_idx_0];
    var pos_0 : JPH_HairPosition_0;
    pos_0.mPosition_x_1 = gPositions[vtx_0].mPosition_x_1;
    pos_0.mPosition_y_1 = gPositions[vtx_0].mPosition_y_1;
    pos_0.mPosition_z_1 = gPositions[vtx_0].mPosition_z_1;
    pos_0.mRotation_x_1 = gPositions[vtx_0].mRotation_x_1;
    pos_0.mRotation_y_1 = gPositions[vtx_0].mRotation_y_1;
    pos_0.mRotation_z_1 = gPositions[vtx_0].mRotation_z_1;
    pos_0.mRotation_w_1 = gPositions[vtx_0].mRotation_w_1;
    var _S95 : JPH_HairPosition_std430_0 = gPreviousPositions[vtx_0];
    ApplyGlobalPose_0(&(pos_0), _S93, initial_bishop_0, &(_S94), _S91, _S92);
    var vel_1 : JPH_HairVelocity_0;
    ApplyCollisionAndUpdateVelocity_0(vtx_0, &(pos_0), &(_S95), _S91, _S92, &(vel_1));
    LimitVelocity_0(&(vel_1), _S91);
    gPreviousPositions[vtx_0].mPosition_x_1 = pos_0.mPosition_x_1;
    gPreviousPositions[vtx_0].mPosition_y_1 = pos_0.mPosition_y_1;
    gPreviousPositions[vtx_0].mPosition_z_1 = pos_0.mPosition_z_1;
    gPreviousPositions[vtx_0].mRotation_x_1 = pos_0.mRotation_x_1;
    gPreviousPositions[vtx_0].mRotation_y_1 = pos_0.mRotation_y_1;
    gPreviousPositions[vtx_0].mRotation_z_1 = pos_0.mRotation_z_1;
    gPreviousPositions[vtx_0].mRotation_w_1 = pos_0.mRotation_w_1;
    ApplyGrid_0(pos_0, &(vel_1), _S91, _S92);
    Integrate_0(&(pos_0), vel_1, _S91, _S92);
    gPositions[vtx_0].mPosition_x_1 = pos_0.mPosition_x_1;
    gPositions[vtx_0].mPosition_y_1 = pos_0.mPosition_y_1;
    gPositions[vtx_0].mPosition_z_1 = pos_0.mPosition_z_1;
    gPositions[vtx_0].mRotation_x_1 = pos_0.mRotation_x_1;
    gPositions[vtx_0].mRotation_y_1 = pos_0.mRotation_y_1;
    gPositions[vtx_0].mRotation_z_1 = pos_0.mRotation_z_1;
    gPositions[vtx_0].mRotation_w_1 = pos_0.mRotation_w_1;
    return;
}

