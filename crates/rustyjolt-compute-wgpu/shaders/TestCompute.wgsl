// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/TestCompute.hlsl. Do not change it.
// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT
struct SLANG_ParameterGroup_gContext_std140_0
{
    @align(16) cFloat3Value : vec3<f32>,
    @align(4) cUIntValue : u32,
    @align(16) cFloat3Value2 : vec3<f32>,
    @align(4) cUIntValue2 : u32,
    @align(16) cNumElements : u32,
};

@binding(0) @group(0) var<uniform> gContext : SLANG_ParameterGroup_gContext_std140_0;
@binding(3) @group(0) var<storage, read_write> gData : array<u32>;

@binding(2) @group(0) var<storage, read> gOptionalData : array<u32>;

@binding(1) @group(0) var<storage, read> gUploadData : array<u32>;

@compute
@workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var _S1 : u32 = tid_0.x;
    if((_S1 >= (gContext.cNumElements)))
    {
        return;
    }
    if((gContext.cUIntValue2) == u32(0))
    {
        gData[_S1] = gOptionalData[_S1] + u32(i32(gContext.cFloat3Value2.y)) + gUploadData[i32(0)];
    }
    else
    {
        gData[_S1] = (gData[_S1] + gContext.cUIntValue) * gContext.cUIntValue2;
    }
    return;
}

