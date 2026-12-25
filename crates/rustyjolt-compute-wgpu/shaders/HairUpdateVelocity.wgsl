// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairUpdateVelocity.hlsl. Do not change it.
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

@binding(9) @group(0) var<storage, read> gGlobalPoseTransforms : array<JPH_HairGlobalPoseTransform_std430_0>;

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

@binding(12) @group(0) var<storage, read_write> gPositions : array<JPH_HairPosition_std430_0>;

@binding(8) @group(0) var<storage, read> gPreviousPositions : array<JPH_HairPosition_std430_0>;

struct JPH_HairCollisionPlane_std430_0
{
    @align(4) mPlane_x_0 : f32,
    @align(4) mPlane_y_0 : f32,
    @align(4) mPlane_z_0 : f32,
    @align(4) mPlane_w_0 : f32,
    @align(4) mShapeIndex_0 : u32,
};

@binding(11) @group(0) var<storage, read> gCollisionPlanes : array<JPH_HairCollisionPlane_std430_0>;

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

@binding(10) @group(0) var<storage, read> gCollisionShapes : array<JPH_HairCollisionShape_std430_0>;

struct SLANG_ParameterGroup_gIterationContext_std140_0
{
    @align(16) cAccumulatedDeltaTime : f32,
    @align(4) cIterationFraction : f32,
};

@binding(1) @group(0) var<uniform> gIterationContext : SLANG_ParameterGroup_gIterationContext_std140_0;
struct JPH_HairVelocity_std430_0
{
    @align(4) mVelocity_x_0 : f32,
    @align(4) mVelocity_y_0 : f32,
    @align(4) mVelocity_z_0 : f32,
    @align(4) mAngularVelocity_x_1 : f32,
    @align(4) mAngularVelocity_y_1 : f32,
    @align(4) mAngularVelocity_z_1 : f32,
};

@binding(13) @group(0) var<storage, read_write> gVelocities : array<JPH_HairVelocity_std430_0>;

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

fn JPH_Float3Buffer_operatorx5Bx5D_get_0( _S12 : u32) -> vec3<f32>
{
    var i_0 : u32 = u32(3) * _S12;
    return vec3<f32>(gInitialPositions_mData_0[i_0], gInitialPositions_mData_0[i_0 + u32(1)], gInitialPositions_mData_0[i_0 + u32(2)]);
}

fn JPH_HairMaterial_mSkinGlobalPose_get_0( _S13 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S13].mSkinGlobalPose_x_0, gMaterials[_S13].mSkinGlobalPose_y_0, gMaterials[_S13].mSkinGlobalPose_z_0, gMaterials[_S13].mSkinGlobalPose_w_0);
}

fn JPH_HairMaterial_mGlobalPose_get_0( _S14 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S14].mGlobalPose_x_0, gMaterials[_S14].mGlobalPose_y_0, gMaterials[_S14].mGlobalPose_z_0, gMaterials[_S14].mGlobalPose_w_0);
}

fn ApplyGlobalPose_0( _S15 : ptr<function, JPH_HairPosition_0>,  _S16 : vec3<f32>,  _S17 : vec4<f32>,  _S18 : ptr<function, JPH_HairGlobalPoseTransform_std430_0>,  _S19 : u32,  _S20 : f32)
{
    var skin_factor_0 : f32 = GradientSamplerSample_0(JPH_HairMaterial_mSkinGlobalPose_get_0(_S19), _S20);
    var _S21 : vec3<f32> = JPH_HairGlobalPoseTransform_mPosition_get_0(&((*_S18)));
    var _S22 : vec4<f32> = JPH_HairGlobalPoseTransform_mRotation_get_0(&((*_S18)));
    var in_rotation_0 : vec4<f32> = _S17 + vec4<f32>(skin_factor_0) * (JPH_QuatMulQuat_0(_S22, _S17) - _S17);
    var pose_factor_0 : f32 = GradientSamplerSample_0(JPH_HairMaterial_mGlobalPose_get_0(_S19), _S20);
    var _S23 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S15)) + vec3<f32>(pose_factor_0) * (_S16 + vec3<f32>(skin_factor_0) * (_S21 + JPH_QuatMulVec3_0(_S22, _S16) - _S16) - JPH_HairPosition_mPosition_get_1((*_S15)));
    (*_S15).mPosition_x_1 = _S23.x;
    (*_S15).mPosition_y_1 = _S23.y;
    (*_S15).mPosition_z_1 = _S23.z;
    var _S24 : vec4<f32> = JPH_HairPosition_mRotation_get_1((*_S15)) + vec4<f32>(pose_factor_0) * (in_rotation_0 - JPH_HairPosition_mRotation_get_1((*_S15)));
    (*_S15).mRotation_x_1 = _S24.x;
    (*_S15).mRotation_y_1 = _S24.y;
    (*_S15).mRotation_z_1 = _S24.z;
    (*_S15).mRotation_w_1 = _S24.w;
    var _S25 : vec4<f32> = normalize(JPH_HairPosition_mRotation_get_1((*_S15)));
    (*_S15).mRotation_x_1 = _S25.x;
    (*_S15).mRotation_y_1 = _S25.y;
    (*_S15).mRotation_z_1 = _S25.z;
    (*_S15).mRotation_w_1 = _S25.w;
    return;
}

fn JPH_HairMaterial_mHairRadius_get_0( _S26 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S26].mHairRadius_x_0, gMaterials[_S26].mHairRadius_y_0, gMaterials[_S26].mHairRadius_z_0, gMaterials[_S26].mHairRadius_w_0);
}

fn ApplyCollisionAndUpdateVelocity_0( _S27 : u32,  _S28 : ptr<function, JPH_HairPosition_0>,  _S29 : ptr<function, JPH_HairPosition_std430_0>,  _S30 : u32,  _S31 : f32,  _S32 : ptr<function, JPH_HairVelocity_0>)
{
    var _S33 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S28));
    var _S34 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&((*_S29)));
    var _S35 : vec3<f32> = (_S33 - _S34) / vec3<f32>(gContext.cDeltaTime);
    (*_S32).mVelocity_x_0 = _S35.x;
    (*_S32).mVelocity_y_0 = _S35.y;
    (*_S32).mVelocity_z_0 = _S35.z;
    var _S36 : f32 = gContext.cTwoDivDeltaTime;
    var _S37 : vec4<f32> = JPH_HairPosition_mRotation_get_1((*_S28));
    var _S38 : vec4<f32> = JPH_HairPosition_mRotation_get_0(&((*_S29)));
    var _S39 : vec3<f32> = vec3<f32>(_S36) * JPH_QuatMulQuat_0(_S37, JPH_QuatConjugate_0(_S38)).xyz;
    (*_S32).mAngularVelocity_x_1 = _S39.x;
    (*_S32).mAngularVelocity_y_1 = _S39.y;
    (*_S32).mAngularVelocity_z_1 = _S39.z;
    if(bool(gMaterials[_S30].mEnableCollision_0))
    {
        var _S40 : JPH_HairCollisionPlane_std430_0 = gCollisionPlanes[_S27];
        var _S41 : vec4<f32> = JPH_HairCollisionPlane_mPlane_get_0(&(_S40));
        var distance_to_plane_0 : f32 = JPH_PlaneSignedDistance_0(_S41, JPH_HairPosition_mPosition_get_1((*_S28)));
        var contact_normal_0 : vec3<f32> = JPH_PlaneGetNormal_0(_S41);
        var point_on_plane_0 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S28)) - vec3<f32>(distance_to_plane_0) * contact_normal_0;
        var _S42 : JPH_HairCollisionShape_std430_0 = gCollisionShapes[_S40.mShapeIndex_0];
        var _S43 : vec3<f32> = JPH_HairCollisionShape_mLinearVelocity_get_0(&(_S42));
        var _S44 : vec3<f32> = JPH_HairCollisionShape_mAngularVelocity_get_0(&(_S42));
        var _S45 : vec3<f32> = JPH_HairCollisionShape_mCenterOfMass_get_0(&(_S42));
        var plane_velocity_0 : vec3<f32> = _S43 + cross(_S44, point_on_plane_0 - _S45);
        var projected_distance_0 : f32 = - distance_to_plane_0 + dot(plane_velocity_0, contact_normal_0) * gIterationContext.cAccumulatedDeltaTime + GradientSamplerSample_0(JPH_HairMaterial_mHairRadius_get_0(_S30), _S31);
        if((projected_distance_0 > 0.0f))
        {
            var _S46 : vec3<f32> = JPH_HairPosition_mPosition_get_1((*_S28)) + contact_normal_0 * vec3<f32>(projected_distance_0);
            (*_S28).mPosition_x_1 = _S46.x;
            (*_S28).mPosition_y_1 = _S46.y;
            (*_S28).mPosition_z_1 = _S46.z;
            var v_relative_0 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S32)) - plane_velocity_0;
            var v_relative_dot_normal_0 : f32 = dot(contact_normal_0, v_relative_0);
            if((v_relative_dot_normal_0 < 0.0f))
            {
                var v_normal_0 : vec3<f32> = contact_normal_0 * vec3<f32>(v_relative_dot_normal_0);
                var v_tangential_0 : vec3<f32> = v_relative_0 - v_normal_0;
                var v_tangential_length_0 : f32 = length(v_tangential_0);
                if((v_tangential_length_0 > 0.0f))
                {
                    var _S47 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S32)) - v_tangential_0 * vec3<f32>(min(gMaterials[_S30].mFriction_0 * projected_distance_0 / (v_tangential_length_0 * gContext.cDeltaTime), 1.0f));
                    (*_S32).mVelocity_x_0 = _S47.x;
                    (*_S32).mVelocity_y_0 = _S47.y;
                    (*_S32).mVelocity_z_0 = _S47.z;
                }
                var _S48 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S32)) - v_normal_0;
                (*_S32).mVelocity_x_0 = _S48.x;
                (*_S32).mVelocity_y_0 = _S48.y;
                (*_S32).mVelocity_z_0 = _S48.z;
            }
        }
    }
    return;
}

fn LimitVelocity_0( _S49 : ptr<function, JPH_HairVelocity_0>,  _S50 : u32)
{
    var linear_velocity_sq_0 : f32 = dot(JPH_HairVelocity_mVelocity_get_0((*_S49)), JPH_HairVelocity_mVelocity_get_0((*_S49)));
    var _S51 : f32 = gMaterials[_S50].mMaxLinearVelocitySq_0;
    if((linear_velocity_sq_0 > (gMaterials[_S50].mMaxLinearVelocitySq_0)))
    {
        var _S52 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0((*_S49)) * vec3<f32>(sqrt(_S51 / linear_velocity_sq_0));
        (*_S49).mVelocity_x_0 = _S52.x;
        (*_S49).mVelocity_y_0 = _S52.y;
        (*_S49).mVelocity_z_0 = _S52.z;
    }
    var angular_velocity_sq_0 : f32 = dot(JPH_HairVelocity_mAngularVelocity_get_0((*_S49)), JPH_HairVelocity_mAngularVelocity_get_0((*_S49)));
    var _S53 : f32 = gMaterials[_S50].mMaxAngularVelocitySq_0;
    if((angular_velocity_sq_0 > (gMaterials[_S50].mMaxAngularVelocitySq_0)))
    {
        var _S54 : vec3<f32> = JPH_HairVelocity_mAngularVelocity_get_0((*_S49)) * vec3<f32>(sqrt(_S53 / angular_velocity_sq_0));
        (*_S49).mAngularVelocity_x_1 = _S54.x;
        (*_S49).mAngularVelocity_y_1 = _S54.y;
        (*_S49).mAngularVelocity_z_1 = _S54.z;
    }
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
    var _S55 : u32 = GetStrandMaterialIndex_0(strand_idx_0);
    var _S56 : f32 = GetVertexStrandFraction_0(vtx_0);
    var _S57 : vec3<f32> = JPH_Float3Buffer_operatorx5Bx5D_get_0(vtx_0);
    var initial_bishop_0 : vec4<f32> = JPH_QuatDecompress_0(gInitialBishops[vtx_0]);
    var _S58 : JPH_HairGlobalPoseTransform_std430_0 = gGlobalPoseTransforms[strand_idx_0];
    var pos_0 : JPH_HairPosition_0;
    pos_0.mPosition_x_1 = gPositions[vtx_0].mPosition_x_1;
    pos_0.mPosition_y_1 = gPositions[vtx_0].mPosition_y_1;
    pos_0.mPosition_z_1 = gPositions[vtx_0].mPosition_z_1;
    pos_0.mRotation_x_1 = gPositions[vtx_0].mRotation_x_1;
    pos_0.mRotation_y_1 = gPositions[vtx_0].mRotation_y_1;
    pos_0.mRotation_z_1 = gPositions[vtx_0].mRotation_z_1;
    pos_0.mRotation_w_1 = gPositions[vtx_0].mRotation_w_1;
    var _S59 : JPH_HairPosition_std430_0 = gPreviousPositions[vtx_0];
    ApplyGlobalPose_0(&(pos_0), _S57, initial_bishop_0, &(_S58), _S55, _S56);
    var vel_0 : JPH_HairVelocity_0;
    ApplyCollisionAndUpdateVelocity_0(vtx_0, &(pos_0), &(_S59), _S55, _S56, &(vel_0));
    LimitVelocity_0(&(vel_0), _S55);
    gPositions[vtx_0].mPosition_x_1 = pos_0.mPosition_x_1;
    gPositions[vtx_0].mPosition_y_1 = pos_0.mPosition_y_1;
    gPositions[vtx_0].mPosition_z_1 = pos_0.mPosition_z_1;
    gPositions[vtx_0].mRotation_x_1 = pos_0.mRotation_x_1;
    gPositions[vtx_0].mRotation_y_1 = pos_0.mRotation_y_1;
    gPositions[vtx_0].mRotation_z_1 = pos_0.mRotation_z_1;
    gPositions[vtx_0].mRotation_w_1 = pos_0.mRotation_w_1;
    gVelocities[vtx_0].mVelocity_x_0 = vel_0.mVelocity_x_0;
    gVelocities[vtx_0].mVelocity_y_0 = vel_0.mVelocity_y_0;
    gVelocities[vtx_0].mVelocity_z_0 = vel_0.mVelocity_z_0;
    gVelocities[vtx_0].mAngularVelocity_x_1 = vel_0.mAngularVelocity_x_1;
    gVelocities[vtx_0].mAngularVelocity_y_1 = vel_0.mAngularVelocity_y_1;
    gVelocities[vtx_0].mAngularVelocity_z_1 = vel_0.mAngularVelocity_z_1;
    return;
}

