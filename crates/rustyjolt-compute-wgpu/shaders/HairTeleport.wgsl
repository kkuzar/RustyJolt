// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairTeleport.hlsl. Do not change it.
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
@binding(2) @group(0) var<storage, read> gInitialPositions_mData_0 : array<f32>;

@binding(3) @group(0) var<storage, read> gInitialBishops : array<u32>;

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

struct JPH_HairVelocity_std430_0
{
    @align(4) mVelocity_x_0 : f32,
    @align(4) mVelocity_y_0 : f32,
    @align(4) mVelocity_z_0 : f32,
    @align(4) mAngularVelocity_x_0 : f32,
    @align(4) mAngularVelocity_y_0 : f32,
    @align(4) mAngularVelocity_z_0 : f32,
};

@binding(5) @group(0) var<storage, read_write> gVelocities : array<JPH_HairVelocity_std430_0>;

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

fn JPH_Float3Buffer_operatorx5Bx5D_get_0( _S1 : u32) -> vec3<f32>
{
    var i_0 : u32 = u32(3) * _S1;
    return vec3<f32>(gInitialPositions_mData_0[i_0], gInitialPositions_mData_0[i_0 + u32(1)], gInitialPositions_mData_0[i_0 + u32(2)]);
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

struct JPH_HairVelocity_0
{
     mVelocity_x_0 : f32,
     mVelocity_y_0 : f32,
     mVelocity_z_0 : f32,
     mAngularVelocity_x_0 : f32,
     mAngularVelocity_y_0 : f32,
     mAngularVelocity_z_0 : f32,
};

@compute
@workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var vtx_0 : u32 = tid_0.x;
    if((vtx_0 >= (gContext.cNumVertices)))
    {
        return;
    }
    var _S2 : vec3<f32> = JPH_Float3Buffer_operatorx5Bx5D_get_0(vtx_0);
    var pos_0 : JPH_HairPosition_0;
    pos_0.mPosition_x_0 = _S2.x;
    pos_0.mPosition_y_0 = _S2.y;
    pos_0.mPosition_z_0 = _S2.z;
    var _S3 : vec4<f32> = JPH_QuatDecompress_0(gInitialBishops[vtx_0]);
    pos_0.mRotation_x_0 = _S3.x;
    pos_0.mRotation_y_0 = _S3.y;
    pos_0.mRotation_z_0 = _S3.z;
    pos_0.mRotation_w_0 = _S3.w;
    gPositions[vtx_0].mPosition_x_0 = pos_0.mPosition_x_0;
    gPositions[vtx_0].mPosition_y_0 = pos_0.mPosition_y_0;
    gPositions[vtx_0].mPosition_z_0 = pos_0.mPosition_z_0;
    gPositions[vtx_0].mRotation_x_0 = pos_0.mRotation_x_0;
    gPositions[vtx_0].mRotation_y_0 = pos_0.mRotation_y_0;
    gPositions[vtx_0].mRotation_z_0 = pos_0.mRotation_z_0;
    gPositions[vtx_0].mRotation_w_0 = pos_0.mRotation_w_0;
    var vel_0 : JPH_HairVelocity_0;
    vel_0.mVelocity_x_0 = 0.0f;
    vel_0.mVelocity_y_0 = 0.0f;
    vel_0.mVelocity_z_0 = 0.0f;
    vel_0.mAngularVelocity_x_0 = 0.0f;
    vel_0.mAngularVelocity_y_0 = 0.0f;
    vel_0.mAngularVelocity_z_0 = 0.0f;
    gVelocities[vtx_0].mVelocity_x_0 = vel_0.mVelocity_x_0;
    gVelocities[vtx_0].mVelocity_y_0 = vel_0.mVelocity_y_0;
    gVelocities[vtx_0].mVelocity_z_0 = vel_0.mVelocity_z_0;
    gVelocities[vtx_0].mAngularVelocity_x_0 = vel_0.mAngularVelocity_x_0;
    gVelocities[vtx_0].mAngularVelocity_y_0 = vel_0.mAngularVelocity_y_0;
    gVelocities[vtx_0].mAngularVelocity_z_0 = vel_0.mAngularVelocity_z_0;
    return;
}

