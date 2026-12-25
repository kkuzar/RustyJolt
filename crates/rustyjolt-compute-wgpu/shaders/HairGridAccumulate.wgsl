// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairGridAccumulate.hlsl. Do not change it.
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

struct JPH_HairVelocity_std430_0
{
    @align(4) mVelocity_x_0 : f32,
    @align(4) mVelocity_y_0 : f32,
    @align(4) mVelocity_z_0 : f32,
    @align(4) mAngularVelocity_x_0 : f32,
    @align(4) mAngularVelocity_y_0 : f32,
    @align(4) mAngularVelocity_z_0 : f32,
};

@binding(4) @group(0) var<storage, read> gVelocities : array<JPH_HairVelocity_std430_0>;

@binding(5) @group(0) var<storage, read_write> gVelocityAndDensity : array<atomic<i32>>;

fn JPH_HairPosition_mPosition_get_0( this_0 : ptr<function, JPH_HairPosition_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_0).mPosition_x_0, (*this_0).mPosition_y_0, (*this_0).mPosition_z_0);
}

fn GridPositionToIndexAndFraction_0( inPosition_0 : vec3<f32>,  outIndex_0 : ptr<function, vec3<u32>>,  outFraction_0 : ptr<function, vec3<f32>>)
{
    var _S1 : vec3<f32> = min(max(inPosition_0 - gContext.cGridOffset, vec3<f32>(0.0f, 0.0f, 0.0f)) * gContext.cGridScale, gContext.cGridSizeMin1);
    var _S2 : vec3<u32> = min(vec3<u32>(_S1), gContext.cGridSizeMin2);
    (*outIndex_0) = _S2;
    (*outFraction_0) = _S1 - vec3<f32>(_S2);
    return;
}

fn JPH_HairVelocity_mVelocity_get_0( this_1 : ptr<function, JPH_HairVelocity_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_1).mVelocity_x_0, (*this_1).mVelocity_y_0, (*this_1).mVelocity_z_0);
}

fn GridIndexToBufferIndex_0( inIndex_0 : vec3<u32>) -> u32
{
    return inIndex_0.x + inIndex_0.y * gContext.cGridStride.y + inIndex_0.z * gContext.cGridStride.z;
}

fn AtomicAddVelocityAndDensity_0( inIndex_1 : u32,  inValue_0 : vec4<i32>)
{
    var index_0 : u32 = u32(4) * inIndex_1;
    var _S3 : i32 = atomicAdd(&(gVelocityAndDensity[index_0]), inValue_0.x);
    var _S4 : i32 = atomicAdd(&(gVelocityAndDensity[index_0 + u32(1)]), inValue_0.y);
    var _S5 : i32 = atomicAdd(&(gVelocityAndDensity[index_0 + u32(2)]), inValue_0.z);
    var _S6 : i32 = atomicAdd(&(gVelocityAndDensity[index_0 + u32(3)]), inValue_0.w);
    return;
}

fn IsVertexFixed_0( _S7 : u32) -> bool
{
    return ((gVerticesFixed[(_S7 >> (u32(5)))] & (((u32(1) << (((_S7 & (u32(31)))))))))) != u32(0);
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
    var _S8 : JPH_HairPosition_std430_0 = gPositions[vtx_0];
    var _S9 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S8));
    var index_1 : vec3<u32>;
    var ma_0 : vec3<f32>;
    GridPositionToIndexAndFraction_0(_S9, &(index_1), &(ma_0));
    var a_0 : vec3<f32> = vec3<f32>(1.0f, 1.0f, 1.0f) - ma_0;
    var _S10 : JPH_HairVelocity_std430_0 = gVelocities[vtx_0];
    var _S11 : vec3<f32> = JPH_HairVelocity_mVelocity_get_0(&(_S10));
    var velocity_and_density_0 : vec4<f32> = vec4<f32>(_S11, 1.0f) * vec4<f32>(1024.0f);
    var stride_0 : vec3<u32> = gContext.cGridStride;
    var adr_000_0 : u32 = GridIndexToBufferIndex_0(index_1);
    var adr_100_0 : u32 = adr_000_0 + u32(1);
    var adr_010_0 : u32 = adr_000_0 + gContext.cGridStride.y;
    var adr_110_0 : u32 = adr_010_0 + u32(1);
    var _S12 : f32 = a_0.x;
    var _S13 : f32 = a_0.y;
    var _S14 : f32 = _S12 * _S13;
    var _S15 : f32 = a_0.z;
    AtomicAddVelocityAndDensity_0(adr_000_0, vec4<i32>(round(vec4<f32>((_S14 * _S15)) * velocity_and_density_0)));
    AtomicAddVelocityAndDensity_0(adr_100_0, vec4<i32>(round(vec4<f32>((ma_0.x * _S13 * _S15)) * velocity_and_density_0)));
    AtomicAddVelocityAndDensity_0(adr_010_0, vec4<i32>(round(vec4<f32>((_S12 * ma_0.y * _S15)) * velocity_and_density_0)));
    AtomicAddVelocityAndDensity_0(adr_110_0, vec4<i32>(round(vec4<f32>((ma_0.x * ma_0.y * _S15)) * velocity_and_density_0)));
    var _S16 : u32 = stride_0.z;
    AtomicAddVelocityAndDensity_0(adr_000_0 + _S16, vec4<i32>(round(vec4<f32>((_S14 * ma_0.z)) * velocity_and_density_0)));
    AtomicAddVelocityAndDensity_0(adr_100_0 + _S16, vec4<i32>(round(vec4<f32>((ma_0.x * _S13 * ma_0.z)) * velocity_and_density_0)));
    AtomicAddVelocityAndDensity_0(adr_010_0 + _S16, vec4<i32>(round(vec4<f32>((_S12 * ma_0.y * ma_0.z)) * velocity_and_density_0)));
    AtomicAddVelocityAndDensity_0(adr_110_0 + _S16, vec4<i32>(round(vec4<f32>((ma_0.x * ma_0.y * ma_0.z)) * velocity_and_density_0)));
    return;
}

