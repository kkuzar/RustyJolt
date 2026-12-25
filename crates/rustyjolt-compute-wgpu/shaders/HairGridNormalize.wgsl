// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairGridNormalize.hlsl. Do not change it.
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
@binding(2) @group(0) var<storage, read_write> gVelocityAndDensity : array<vec4<i32>>;

@compute
@workgroup_size(32, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var index_0 : u32 = tid_0.x;
    if((index_0 >= (gContext.cNumGridPoints)))
    {
        return;
    }
    var _S1 : vec4<f32> = vec4<f32>(gVelocityAndDensity[index_0]) * vec4<f32>(0.0009765625f);
    var v_0 : vec4<f32> = _S1;
    var density_0 : f32 = _S1.w;
    if((density_0 > 9.999999960041972e-13f))
    {
        v_0[i32(0)] = v_0[i32(0)] / density_0;
        v_0[i32(1)] = v_0[i32(1)] / density_0;
        v_0[i32(2)] = v_0[i32(2)] / density_0;
    }
    gVelocityAndDensity[index_0] = (bitcast<vec4<i32>>((v_0)));
    return;
}

