// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The functions of several hair shaders, straight from HairCommon.h and HairApplyGlobalPose.h. Their only call of the C
// library is sqrt, which is exact.

#include "Oracle.h"
#include <atomic> // HLSLToCPP.h does not include it
#include <Jolt/Compute/CPU/HLSLToCPP.h> // Last: it defines macros like xyz

namespace HairShadersCommonOracle {

using namespace JPH::HLSLToCPP;

using JPH_float = float;
using JPH_float3 = float3;
using JPH_float4 = float4;
using JPH_uint = uint32;
using JPH_uint3 = uint3;
using JPH_Quat = JPH::HLSLToCPP::Quat;
using JPH_Plane = JPH::HLSLToCPP::Plane;
using JPH_Mat44 = JPH::HLSLToCPP::Mat44;

// The headers are compiled as C++, with these macros instead of those of ShaderCore.h
#define JPH_SHADER_OVERRIDE_MACROS
#define JPH_SHADER_GENERATE_WRAPPER
#undef JPH_SHADER_CONSTANT
#undef JPH_SHADER_CONSTANTS_BEGIN
#undef JPH_SHADER_CONSTANTS_MEMBER
#undef JPH_SHADER_CONSTANTS_END
#undef JPH_SHADER_STRUCT_BEGIN
#undef JPH_SHADER_STRUCT_MEMBER
#undef JPH_SHADER_STRUCT_END
#define JPH_SHADER_CONSTANT(type, name, value)	static constexpr type name = value;
#define JPH_SHADER_CONSTANTS_BEGIN(type, name)	struct type {
#define JPH_SHADER_CONSTANTS_MEMBER(type, name)	type c##name;
#define JPH_SHADER_CONSTANTS_END(type)			};
#define JPH_SHADER_STRUCT_BEGIN(name)			struct name {
#define JPH_SHADER_STRUCT_MEMBER(type, name)	type m##name;
#define JPH_SHADER_STRUCT_END(name)				};
#define JPH_SHADER_BUFFER(type)					const type *
#define JPH_IN(type)							const type &
#define JPH_OUT(type)							type &
#define JPH_IN_OUT(type)						type &

// The constants that HairCommon.h reads
static float3 cGridOffset, cGridScale, cGridSizeMin1;
static uint3 cGridSizeMin2, cGridStride;

#include <Jolt/Shaders/HairStructs.h>
#include <Jolt/Shaders/HairCommon.h>
#include <Jolt/Shaders/HairApplyGlobalPose.h>

// Records a float instead of the random word that was drawn for it. A NaN becomes the canonical one, also for C++.
static float sRecord(In &i, float inV)
{
	i.mWords.pop_back();
	sPush(i.mWords, inV);
	return BitCast<float>(i.mWords.back());
}

// Mostly in [-1, 1]; one in 16 is a zero, a limit, a NaN or an infinity
static float F(In &i)
{
	static const float cSpecial[] = { 0.0f, -0.0f, 1.0f, -1.0f, 0.5f, FLT_MIN, 1.0e-45f, 1.0e20f, -1.0e20f, FLT_MAX, INFINITY, -INFINITY, std::numeric_limits<float>::quiet_NaN() };
	uint32 r = i.Bits();
	float unit = float(r >> 8) * 0x1p-24f;
	switch (r & 15)
	{
	case 0:		return sRecord(i, cSpecial[(r >> 4) % std::size(cSpecial)]);
	default:	return sRecord(i, 2.0f * unit - 1.0f);
	}
}

// One of a few values, so that equal values meet
static float P(In &i)
{
	static const float cValues[] = { 0.0f, -0.0f, 0.5f, 1.0f, -1.0f };
	uint32 r = i.Bits();
	return (r & 1) != 0? sRecord(i, cValues[(r >> 1) % std::size(cValues)]) : sRecord(i, float(r >> 8) * 0x1p-23f - 1.0f);
}

static float3 V3(In &i) { float x = F(i), y = F(i), z = F(i); return float3(x, y, z); }
static float4 V4(In &i) { float x = F(i), y = F(i), z = F(i), w = F(i); return float4(x, y, z, w); }
static float4 P4(In &i) { float x = P(i), y = P(i), z = P(i), w = P(i); return float4(x, y, z, w); }
static uint3 U3(In &i) { uint32 x = i.Bits(), y = i.Bits(), z = i.Bits(); return uint3(x, y, z); }
static float3 R3(In &i, float inMin, float inMax) { float x = i.Range(inMin, inMax), y = i.Range(inMin, inMax), z = i.Range(inMin, inMax); return float3(x, y, z); }
static uint32 sIndex(In &i, uint32 inEnd) { uint32 r = i.Bits() % inEnd; i.mWords.back() = r; return r; }

static void Put(Out &o, const float3 &v) { o(v.x, v.y, v.z); }
static void Put(Out &o, const float4 &v) { o(v.x, v.y, v.z, v.w); }

static Register sHairShadersCommon("phys.hair_shaders_common", {
	{ "bits", [](In &i, Out &o)
		{
			uint32 words[4];
			for (uint32 &w : words)
				w = i.Bits();
			for (int k = 0; k < 8; ++k)
			{
				uint32 vertex = sIndex(i, 128), strand = sIndex(i, 16);
				o(IsVertexFixed(words, vertex), GetVertexInvMass(words, vertex), GetVertexStrandFraction(words, strand));
				o(uint32(GetStrandVertexCount(words, strand)), uint32(GetStrandMaterialIndex(words, strand)));
			}
		} },
	{ "gradient_sampler_sample", [](In &i, Out &o)
		{
			for (int k = 0; k < 8; ++k)
			{
				float4 sampler = k < 4? V4(i) : P4(i);
				float fraction = k < 4? F(i) : P(i);
				o(GradientSamplerSample(sampler, fraction));
			}
		} },
	{ "grid", [](In &i, Out &o)
		{
			for (int k = 0; k < 8; ++k)
			{
				// Only positions and grids for which the conversion to uint is defined: no NaN, no negative scale
				static const float cScale[] = { 0.0f, -0.0f, 1.0f, 2.0f };
				cGridOffset = R3(i, -2, 2);
				float scale[3], size[3];
				for (float &s : scale)
				{
					uint32 r = i.Bits();
					s = sRecord(i, (r & 1) != 0? cScale[(r >> 1) % 4] : float(r >> 8) * 0x1p-21f);
				}
				for (float &s : size)
				{
					uint32 r = i.Bits();
					s = sRecord(i, (r & 1) != 0? float((r >> 1) % 32) : float(r >> 8) * 0x1p-19f);
				}
				cGridScale = float3(scale[0], scale[1], scale[2]);
				cGridSizeMin1 = float3(size[0], size[1], size[2]);
				uint32 x = sIndex(i, 32), y = sIndex(i, 32), z = sIndex(i, 32);
				cGridSizeMin2 = uint3(x, y, z);
				cGridStride = U3(i);
				float position[3];
				for (int c = 0; c < 3; ++c)
				{
					uint32 r = i.Bits();
					float offset = c == 0? cGridOffset.x : (c == 1? cGridOffset.y : cGridOffset.z);
					position[c] = sRecord(i, (r & 3) == 0? offset + float(int((r >> 2) % 40) - 4) : float(r >> 8) * 0x1p-19f - 16.0f);
				}
				uint3 index;
				float3 fraction;
				GridPositionToIndexAndFraction(float3(position[0], position[1], position[2]), index, fraction);
				o(index.x, index.y, index.z);
				Put(o, fraction);
				o(uint32(GridIndexToBufferIndex(index)));
				o(uint32(GridIndexToBufferIndex(U3(i))));
			}
		} },
	{ "apply_global_pose", [](In &i, Out &o)
		{
			for (int k = 0; k < 4; ++k)
			{
				JPH_HairPosition pos;
				JPH_HairGlobalPoseTransform transform;
				JPH_HairMaterial material { };
				pos.mPosition = V3(i);
				pos.mRotation = k == 0? P4(i) : V4(i);
				float3 rest_position = V3(i);
				float4 rest_orientation = V4(i);
				transform.mPosition = V3(i);
				transform.mRotation = V4(i);
				material.mSkinGlobalPose = P4(i);
				material.mGlobalPose = k < 2? P4(i) : V4(i);
				ApplyGlobalPose(pos, rest_position, rest_orientation, transform, material, P(i));
				Put(o, pos.mPosition);
				Put(o, pos.mRotation);
			}
		} },
});

} // HairShadersCommonOracle
