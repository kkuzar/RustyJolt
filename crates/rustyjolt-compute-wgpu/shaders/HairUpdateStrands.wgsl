// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairUpdateStrands.hlsl. Do not change it.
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
@binding(7) @group(0) var<storage, read> gStrandVertexCounts : array<u32>;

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

@binding(2) @group(0) var<storage, read> gVerticesFixed : array<u32>;

@binding(6) @group(0) var<storage, read> gInitialLengths : array<f32>;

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

@binding(10) @group(0) var<storage, read_write> gPositions : array<JPH_HairPosition_std430_0>;

@binding(4) @group(0) var<storage, read> gInitialPositions_mData_0 : array<f32>;

@binding(3) @group(0) var<storage, read> gStrandFractions : array<u32>;

@binding(5) @group(0) var<storage, read> gOmega0s : array<u32>;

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

fn JPH_HairPosition_mPosition_get_0( this_0 : JPH_HairPosition_0) -> vec3<f32>
{
    return vec3<f32>(this_0.mPosition_x_0, this_0.mPosition_y_0, this_0.mPosition_z_0);
}

fn JPH_Square_0( inValue_0 : f32) -> f32
{
    return inValue_0 * inValue_0;
}

fn ApplyLRA_0( inX0_0 : vec3<f32>,  inMaxDist_0 : f32,  ioV0_0 : ptr<function, JPH_HairPosition_0>)
{
    var delta_0 : vec3<f32> = JPH_HairPosition_mPosition_get_0((*ioV0_0)) - inX0_0;
    var delta_len_sq_0 : f32 = dot(delta_0, delta_0);
    if((delta_len_sq_0 > (JPH_Square_0(inMaxDist_0))))
    {
        var _S1 : vec3<f32> = inX0_0 + delta_0 * vec3<f32>(inMaxDist_0) / vec3<f32>(sqrt(delta_len_sq_0));
        (*ioV0_0).mPosition_x_0 = _S1.x;
        (*ioV0_0).mPosition_y_0 = _S1.y;
        (*ioV0_0).mPosition_z_0 = _S1.z;
    }
    return;
}

fn JPH_QuatDecompress_0( inValue_1 : u32) -> vec4<f32>
{
    var v3_0 : vec3<f32> = vec3<f32>(f32(i32((inValue_1 & (u32(511)))) - i32(255)), f32(i32((((inValue_1 >> (u32(9)))) & (u32(511)))) - i32(255)), f32((u32(i32((inValue_1 >> (u32(18))))) & (u32(511)))) - 255.0f) * vec3<f32>(0.0027729677967727184f);
    var v_0 : vec4<f32> = vec4<f32>(v3_0, sqrt(max(1.0f - dot(v3_0, v3_0), 0.0f)));
    var v_1 : vec4<f32>;
    if(((inValue_1 & (u32(2147483648)))) != u32(0))
    {
        v_1 = - v_0;
    }
    else
    {
        v_1 = v_0;
    }
    var max_element_0 : u32 = (((inValue_1 >> (u32(29)))) & (u32(3)));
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

fn JPH_HairPosition_mRotation_get_0( this_1 : JPH_HairPosition_0) -> vec4<f32>
{
    return vec4<f32>(this_1.mRotation_x_0, this_1.mRotation_y_0, this_1.mRotation_z_0, this_1.mRotation_w_0);
}

fn JPH_QuatRotateAxisZ_0( inRotation_0 : vec4<f32>) -> vec3<f32>
{
    var _S2 : f32 = inRotation_0.z;
    var _S3 : f32 = inRotation_0.w;
    return vec3<f32>((_S2 + _S2)) * inRotation_0.xyz + vec3<f32>((_S3 + _S3)) * vec3<f32>(inRotation_0.y, - inRotation_0.x, _S3) - vec3<f32>(0.0f, 0.0f, 1.0f);
}

fn JPH_QuatImaginaryMulQuat_0( inLHS_0 : vec3<f32>,  inRHS_0 : vec4<f32>) -> vec4<f32>
{
    var _S4 : f32 = inLHS_0.x;
    var _S5 : f32 = inRHS_0.w;
    var _S6 : f32 = inLHS_0.y;
    var _S7 : f32 = inRHS_0.z;
    var _S8 : f32 = inLHS_0.z;
    var _S9 : f32 = inRHS_0.y;
    var _S10 : f32 = - _S4;
    var _S11 : f32 = inRHS_0.x;
    return vec4<f32>(_S4 * _S5 + _S6 * _S7 - _S8 * _S9, _S10 * _S7 + _S6 * _S5 + _S8 * _S11, _S4 * _S9 - _S6 * _S11 + _S8 * _S5, _S10 * _S11 - _S6 * _S9 - _S8 * _S7);
}

fn JPH_QuatConjugate_0( inRotation_1 : vec4<f32>) -> vec4<f32>
{
    return vec4<f32>(- inRotation_1.x, - inRotation_1.y, - inRotation_1.z, inRotation_1.w);
}

fn JPH_QuatMulQuat_0( inLHS_1 : vec4<f32>,  inRHS_1 : vec4<f32>) -> vec4<f32>
{
    var _S12 : f32 = inLHS_1.w;
    var _S13 : f32 = inRHS_1.x;
    var _S14 : f32 = inLHS_1.x;
    var _S15 : f32 = inRHS_1.w;
    var _S16 : f32 = inLHS_1.y;
    var _S17 : f32 = inRHS_1.z;
    var _S18 : f32 = inLHS_1.z;
    var _S19 : f32 = inRHS_1.y;
    return vec4<f32>(_S12 * _S13 + _S14 * _S15 + _S16 * _S17 - _S18 * _S19, _S12 * _S19 - _S14 * _S17 + _S16 * _S15 + _S18 * _S13, _S12 * _S17 + _S14 * _S19 - _S16 * _S13 + _S18 * _S15, _S12 * _S15 - _S14 * _S13 - _S16 * _S19 - _S18 * _S17);
}

fn GetStrandVertexCount_0( _S20 : u32) -> u32
{
    return (((gStrandVertexCounts[(_S20 >> (u32(2)))] >> (((((_S20 & (u32(3)))) << (u32(3))))))) & (u32(255)));
}

fn GetStrandMaterialIndex_0( _S21 : u32) -> u32
{
    return (((gStrandMaterialIndex[(_S21 >> (u32(2)))] >> (((((_S21 & (u32(3)))) << (u32(3))))))) & (u32(255)));
}

fn IsVertexFixed_0( _S22 : u32) -> bool
{
    return ((gVerticesFixed[(_S22 >> (u32(5)))] & (((u32(1) << (((_S22 & (u32(31)))))))))) != u32(0);
}

fn GetVertexInvMass_0( _S23 : u32) -> f32
{
    var _S24 : f32;
    if(IsVertexFixed_0(_S23))
    {
        _S24 = 0.0f;
    }
    else
    {
        _S24 = 1.0f;
    }
    return _S24;
}

fn JPH_Float3Buffer_operatorx5Bx5D_get_0( _S25 : u32) -> vec3<f32>
{
    var i_0 : u32 = u32(3) * _S25;
    return vec3<f32>(gInitialPositions_mData_0[i_0], gInitialPositions_mData_0[i_0 + u32(1)], gInitialPositions_mData_0[i_0 + u32(2)]);
}

fn GetVertexStrandFraction_0( _S26 : u32) -> f32
{
    return f32((((gStrandFractions[(_S26 >> (u32(2)))] >> (((((_S26 & (u32(3)))) << (u32(3))))))) & (u32(255)))) * 0.0039215688593685627f;
}

fn ApplyStretchShear_0( _S27 : ptr<function, JPH_HairPosition_0>,  _S28 : ptr<function, JPH_HairPosition_0>,  _S29 : f32,  _S30 : f32,  _S31 : f32,  _S32 : u32)
{
    var rod_inv_mass_0 : f32 = min(_S30, _S31) / gMaterials[_S32].mInertiaMultiplier_0;
    var denom_0 : f32 = _S30 + _S31 + 4.0f * rod_inv_mass_0 + gMaterials[_S32].mStretchComplianceInvDeltaTimeSq_0;
    if((denom_0 >= 9.999999960041972e-13f))
    {
        var x0_0 : vec3<f32> = JPH_HairPosition_mPosition_get_0((*_S27));
        var x1_0 : vec3<f32> = JPH_HairPosition_mPosition_get_0((*_S28));
        var rotation1_0 : vec4<f32> = JPH_HairPosition_mRotation_get_0((*_S27));
        var delta_1 : vec3<f32> = (x1_0 - x0_0 - JPH_QuatRotateAxisZ_0(rotation1_0) * vec3<f32>(_S29)) / vec3<f32>(denom_0);
        var _S33 : vec3<f32> = x0_0 + vec3<f32>(_S30) * delta_1;
        (*_S27).mPosition_x_0 = _S33.x;
        (*_S27).mPosition_y_0 = _S33.y;
        (*_S27).mPosition_z_0 = _S33.z;
        var _S34 : vec3<f32> = x1_0 - vec3<f32>(_S31) * delta_1;
        (*_S28).mPosition_x_0 = _S34.x;
        (*_S28).mPosition_y_0 = _S34.y;
        (*_S28).mPosition_z_0 = _S34.z;
        var _S35 : vec4<f32> = normalize(rotation1_0 + vec4<f32>((2.0f * rod_inv_mass_0 / _S29)) * JPH_QuatImaginaryMulQuat_0(delta_1, vec4<f32>(- rotation1_0.y, rotation1_0.x, - rotation1_0.w, rotation1_0.z)));
        (*_S27).mRotation_x_0 = _S35.x;
        (*_S27).mRotation_y_0 = _S35.y;
        (*_S27).mRotation_z_0 = _S35.z;
        (*_S27).mRotation_w_0 = _S35.w;
    }
    return;
}

fn JPH_HairMaterial_mBendComplianceMultiplier_get_0( _S36 : u32) -> vec4<f32>
{
    return vec4<f32>(gMaterials[_S36].mBendComplianceMultiplier_x_0, gMaterials[_S36].mBendComplianceMultiplier_y_0, gMaterials[_S36].mBendComplianceMultiplier_z_0, gMaterials[_S36].mBendComplianceMultiplier_w_0);
}

fn ApplyBendTwist_0( _S37 : ptr<function, JPH_HairPosition_0>,  _S38 : ptr<function, JPH_HairPosition_0>,  _S39 : vec4<f32>,  _S40 : f32,  _S41 : f32,  _S42 : f32,  _S43 : f32,  _S44 : f32,  _S45 : f32,  _S46 : u32)
{
    var rod_inv_mass_1 : f32 = min(_S43, _S44) / (gMaterials[_S46].mInertiaMultiplier_0 * JPH_Square_0(_S40));
    var rod2_inv_mass_0 : f32 = min(_S44, _S45) / (gMaterials[_S46].mInertiaMultiplier_0 * JPH_Square_0(_S41));
    var fraction_0 : f32 = _S42 * 3.0f;
    var idx_0 : u32 = u32(fraction_0);
    var fraction_1 : f32 = fraction_0 - f32(idx_0);
    var _S47 : vec4<f32> = JPH_HairMaterial_mBendComplianceMultiplier_get_0(_S46);
    var denom_1 : f32 = rod_inv_mass_1 + rod2_inv_mass_0 + gMaterials[_S46].mBendComplianceInvDeltaTimeSq_0 * (_S47[idx_0] * (1.0f - fraction_1) + _S47[idx_0 + u32(1)] * fraction_1);
    if((denom_1 >= 9.999999960041972e-13f))
    {
        var rotation1_1 : vec4<f32> = JPH_HairPosition_mRotation_get_0((*_S37));
        var rotation2_0 : vec4<f32> = JPH_HairPosition_mRotation_get_0((*_S38));
        var omega_0 : vec4<f32> = JPH_QuatMulQuat_0(JPH_QuatConjugate_0(rotation1_1), rotation2_0);
        var omega_min_omega0_0 : vec4<f32> = omega_0 - _S39;
        var omega_plus_omega0_0 : vec4<f32> = omega_0 + _S39;
        var delta_omega_0 : vec4<f32>;
        var _S48 : vec4<f32>;
        if(((dot(omega_plus_omega0_0, omega_plus_omega0_0)) < (dot(omega_min_omega0_0, omega_min_omega0_0))))
        {
            _S48 = omega_plus_omega0_0;
        }
        else
        {
            _S48 = omega_min_omega0_0;
        }
        delta_omega_0 = _S48 / vec4<f32>(denom_1);
        delta_omega_0[i32(3)] = 0.0f;
        var rotation2_1 : vec4<f32> = rotation2_0 - vec4<f32>(rod2_inv_mass_0) * JPH_QuatMulQuat_0(rotation1_1, delta_omega_0);
        var _S49 : vec4<f32> = normalize(rotation1_1 + vec4<f32>(rod_inv_mass_1) * JPH_QuatMulQuat_0(rotation2_0, delta_omega_0));
        (*_S37).mRotation_x_0 = _S49.x;
        (*_S37).mRotation_y_0 = _S49.y;
        (*_S37).mRotation_z_0 = _S49.z;
        (*_S37).mRotation_w_0 = _S49.w;
        var _S50 : vec4<f32> = normalize(rotation2_1);
        (*_S38).mRotation_x_0 = _S50.x;
        (*_S38).mRotation_y_0 = _S50.y;
        (*_S38).mRotation_z_0 = _S50.z;
        (*_S38).mRotation_w_0 = _S50.w;
    }
    return;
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
    var _S51 : u32 = GetStrandVertexCount_0(strand_idx_0);
    var _S52 : u32 = GetStrandMaterialIndex_0(strand_idx_0);
    var _S53 : f32 = GetVertexInvMass_0(strand_idx_0);
    var length0_0 : f32 = gInitialLengths[strand_idx_0];
    var v0_0 : JPH_HairPosition_0;
    v0_0.mPosition_x_0 = gPositions[strand_idx_0].mPosition_x_0;
    v0_0.mPosition_y_0 = gPositions[strand_idx_0].mPosition_y_0;
    v0_0.mPosition_z_0 = gPositions[strand_idx_0].mPosition_z_0;
    v0_0.mRotation_x_0 = gPositions[strand_idx_0].mRotation_x_0;
    v0_0.mRotation_y_0 = gPositions[strand_idx_0].mRotation_y_0;
    v0_0.mRotation_z_0 = gPositions[strand_idx_0].mRotation_z_0;
    v0_0.mRotation_w_0 = gPositions[strand_idx_0].mRotation_w_0;
    var _S54 : vec3<f32> = JPH_Float3Buffer_operatorx5Bx5D_get_0(strand_idx_0);
    var vtx_idx_to_load_0 : u32 = strand_idx_0 + gContext.cNumStrands;
    var _S55 : f32 = GetVertexInvMass_0(vtx_idx_to_load_0);
    var _S56 : f32 = GetVertexStrandFraction_0(vtx_idx_to_load_0);
    var length1_0 : f32 = gInitialLengths[vtx_idx_to_load_0];
    var v1_0 : JPH_HairPosition_0;
    v1_0.mPosition_x_0 = gPositions[vtx_idx_to_load_0].mPosition_x_0;
    v1_0.mPosition_y_0 = gPositions[vtx_idx_to_load_0].mPosition_y_0;
    v1_0.mPosition_z_0 = gPositions[vtx_idx_to_load_0].mPosition_z_0;
    v1_0.mRotation_x_0 = gPositions[vtx_idx_to_load_0].mRotation_x_0;
    v1_0.mRotation_y_0 = gPositions[vtx_idx_to_load_0].mRotation_y_0;
    v1_0.mRotation_z_0 = gPositions[vtx_idx_to_load_0].mRotation_z_0;
    v1_0.mRotation_w_0 = gPositions[vtx_idx_to_load_0].mRotation_w_0;
    var _S57 : bool = bool(gMaterials[_S52].mEnableLRA_0);
    var _S58 : bool;
    if(_S57)
    {
        _S58 = (_S55 > 0.0f);
    }
    else
    {
        _S58 = false;
    }
    if(_S58)
    {
        ApplyLRA_0(_S54, length0_0, &(v1_0));
    }
    var max_dist_0 : f32 = length0_0 + length1_0;
    var length1_1 : f32 = length1_0;
    var inv_mass1_0 : f32 = _S55;
    var length0_1 : f32 = length0_0;
    var inv_mass0_0 : f32 = _S53;
    var strand_fraction1_0 : f32 = _S56;
    var vtx_0 : u32 = u32(2);
    var vtx_idx_to_load_1 : u32 = vtx_idx_to_load_0;
    var max_dist_1 : f32 = max_dist_0;
    var vtx_idx_to_retire_0 : u32 = strand_idx_0;
    loop
    {
        if((vtx_0 < _S51))
        {
        }
        else
        {
            break;
        }
        var omega0_0 : vec4<f32> = JPH_QuatDecompress_0(gOmega0s[vtx_idx_to_load_1]);
        var vtx_idx_to_load_2 : u32 = vtx_idx_to_load_1 + gContext.cNumStrands;
        var _S59 : f32 = GetVertexInvMass_0(vtx_idx_to_load_2);
        var _S60 : f32 = GetVertexStrandFraction_0(vtx_idx_to_load_2);
        var length2_0 : f32 = gInitialLengths[vtx_idx_to_load_2];
        var v2_0 : JPH_HairPosition_0;
        v2_0.mPosition_x_0 = gPositions[vtx_idx_to_load_2].mPosition_x_0;
        v2_0.mPosition_y_0 = gPositions[vtx_idx_to_load_2].mPosition_y_0;
        v2_0.mPosition_z_0 = gPositions[vtx_idx_to_load_2].mPosition_z_0;
        v2_0.mRotation_x_0 = gPositions[vtx_idx_to_load_2].mRotation_x_0;
        v2_0.mRotation_y_0 = gPositions[vtx_idx_to_load_2].mRotation_y_0;
        v2_0.mRotation_z_0 = gPositions[vtx_idx_to_load_2].mRotation_z_0;
        v2_0.mRotation_w_0 = gPositions[vtx_idx_to_load_2].mRotation_w_0;
        if(_S57)
        {
            _S58 = (_S59 > 0.0f);
        }
        else
        {
            _S58 = false;
        }
        if(_S58)
        {
            ApplyLRA_0(_S54, max_dist_1, &(v2_0));
        }
        var max_dist_2 : f32 = max_dist_1 + length2_0;
        ApplyStretchShear_0(&(v1_0), &(v2_0), length1_1, inv_mass1_0, _S59, _S52);
        ApplyStretchShear_0(&(v0_0), &(v1_0), length0_1, inv_mass0_0, inv_mass1_0, _S52);
        ApplyBendTwist_0(&(v0_0), &(v1_0), omega0_0, length0_1, length1_1, strand_fraction1_0, inv_mass0_0, inv_mass1_0, _S59, _S52);
        var _S61 : u32 = vtx_idx_to_retire_0;
        gPositions[_S61].mPosition_x_0 = v0_0.mPosition_x_0;
        gPositions[_S61].mPosition_y_0 = v0_0.mPosition_y_0;
        gPositions[_S61].mPosition_z_0 = v0_0.mPosition_z_0;
        gPositions[_S61].mRotation_x_0 = v0_0.mRotation_x_0;
        gPositions[_S61].mRotation_y_0 = v0_0.mRotation_y_0;
        gPositions[_S61].mRotation_z_0 = v0_0.mRotation_z_0;
        gPositions[_S61].mRotation_w_0 = v0_0.mRotation_w_0;
        var vtx_idx_to_retire_1 : u32 = vtx_idx_to_retire_0 + gContext.cNumStrands;
        v0_0 = v1_0;
        v1_0 = v2_0;
        var vtx_1 : u32 = vtx_0 + u32(1);
        length0_1 = length1_1;
        length1_1 = length2_0;
        inv_mass0_0 = inv_mass1_0;
        inv_mass1_0 = _S59;
        strand_fraction1_0 = _S60;
        vtx_0 = vtx_1;
        vtx_idx_to_load_1 = vtx_idx_to_load_2;
        max_dist_1 = max_dist_2;
        vtx_idx_to_retire_0 = vtx_idx_to_retire_1;
    }
    var _S62 : u32 = vtx_idx_to_retire_0;
    gPositions[_S62].mPosition_x_0 = v0_0.mPosition_x_0;
    gPositions[_S62].mPosition_y_0 = v0_0.mPosition_y_0;
    gPositions[_S62].mPosition_z_0 = v0_0.mPosition_z_0;
    gPositions[_S62].mRotation_x_0 = v0_0.mRotation_x_0;
    gPositions[_S62].mRotation_y_0 = v0_0.mRotation_y_0;
    gPositions[_S62].mRotation_z_0 = v0_0.mRotation_z_0;
    gPositions[_S62].mRotation_w_0 = v0_0.mRotation_w_0;
    var vtx_idx_to_retire_2 : u32 = vtx_idx_to_retire_0 + gContext.cNumStrands;
    var _S63 : vec4<f32> = JPH_HairPosition_mRotation_get_0(v0_0);
    v1_0.mRotation_x_0 = _S63.x;
    v1_0.mRotation_y_0 = _S63.y;
    v1_0.mRotation_z_0 = _S63.z;
    v1_0.mRotation_w_0 = _S63.w;
    gPositions[vtx_idx_to_retire_2].mPosition_x_0 = v1_0.mPosition_x_0;
    gPositions[vtx_idx_to_retire_2].mPosition_y_0 = v1_0.mPosition_y_0;
    gPositions[vtx_idx_to_retire_2].mPosition_z_0 = v1_0.mPosition_z_0;
    gPositions[vtx_idx_to_retire_2].mRotation_x_0 = v1_0.mRotation_x_0;
    gPositions[vtx_idx_to_retire_2].mRotation_y_0 = v1_0.mRotation_y_0;
    gPositions[vtx_idx_to_retire_2].mRotation_z_0 = v1_0.mRotation_z_0;
    gPositions[vtx_idx_to_retire_2].mRotation_w_0 = v1_0.mRotation_w_0;
    return;
}

