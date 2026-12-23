// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The types and functions of the shaders, straight from the C++ headers of the CPU backend. All of them are scalar, and
// their only calls of the C library are sqrt and round, which are exact. So every system records the same bits and no
// input has to be left out, also not on NEON.

#include "Oracle.h"
#include <atomic> // HLSLToCPP.h does not include it
#include <Jolt/Compute/CPU/HLSLToCPP.h> // Last: it defines macros like xyz

namespace ComputeMathOracle {

using namespace JPH::HLSLToCPP;
using JPH_Quat = JPH::HLSLToCPP::Quat;
using JPH_Plane = JPH::HLSLToCPP::Plane;
using JPH_Mat44 = JPH::HLSLToCPP::Mat44;

#include <Jolt/Shaders/ShaderMath.h>
#include <Jolt/Shaders/ShaderMat44.h>
#include <Jolt/Shaders/ShaderQuat.h>
#include <Jolt/Shaders/ShaderPlane.h>
#include <Jolt/Shaders/ShaderVec3.h>

// Records a float instead of the random word that was drawn for it. A NaN becomes the canonical one, also for C++, because
// asint shows its payload.
static float sRecord(In &i, float inV)
{
	i.mWords.pop_back();
	sPush(i.mWords, inV);
	return BitCast<float>(i.mWords.back());
}

// Any float: often zeros, ties, denormals, extremes, infinity and NaN
static float F(In &i)
{
	static const float cSpecial[] = { 0.0f, -0.0f, 1.0f, -1.0f, 0.5f, -0.5f, 2.0f, -2.0f, FLT_MIN, -FLT_MIN, 0.5f * FLT_MIN, 1.0e-45f, -1.0e-45f,
		1.0e-20f, 1.0e10f, -1.0e10f, 1.0e19f, FLT_EPSILON, 1.0f + FLT_EPSILON, FLT_MAX, -FLT_MAX, INFINITY, -INFINITY, std::numeric_limits<float>::quiet_NaN() };
	uint32 r = i.Bits();
	float unit = float(r >> 8) * 0x1p-24f;
	switch (r & 7)
	{
	case 0:		return sRecord(i, cSpecial[(r >> 3) % std::size(cSpecial)]);
	case 1:		return sRecord(i, 2000.0f * unit - 1000.0f);
	case 2:		i.mWords.pop_back(); return sRecord(i, BitCast<float>(i.Bits())); // Any bits
	default:	return sRecord(i, 2.0f * unit - 1.0f);
	}
}

// A float that fits in an int after rounding; often a tie or next to one
static float R(In &i)
{
	static const float cSpecial[] = { 0.0f, -0.0f, 0.5f, -0.5f, 1.5f, -1.5f, 2.5f, -2.5f, 0.49999997f, -0.49999997f, 8388607.5f, -8388607.5f, 8388609.0f, 2147483520.0f, -2147483648.0f, 1.0e-45f };
	uint32 r = i.Bits();
	switch (r & 3)
	{
	case 0:		return sRecord(i, cSpecial[(r >> 2) % std::size(cSpecial)]);
	case 1:		return sRecord(i, float(int(r >> 2) % 1000) + 0.5f);
	default:	return sRecord(i, float(int(r)) * 0x1p-8f);
	}
}

// A compressed quaternion or unit vector: any bits, or one with components that are 0 or at a limit
static uint32 C(In &i)
{
	uint32 r = i.Bits();
	if ((r & 3) != 0)
	{
		i.mWords.pop_back();
		return i.Bits();
	}
	static const uint32 cSpecial[] = { 0, 0x1fffffffU, 255U | (255U << 9) | (255U << 18), 8191U | (8191U << 14), 510U, 16382U };
	uint32 v = cSpecial[(r >> 2) % std::size(cSpecial)] | (r & 0xe0000000U); // Sign and largest component
	i.mWords.back() = v;
	return v;
}

// A component of a diagonal, so that the choices of JPH_QuatFromMat33 meet ties and a trace of 0
static float D(In &i)
{
	static const float cValues[] = { -1.0f, -0.5f, -0.0f, 0.0f, 0.5f, 1.0f, -2.0f, std::numeric_limits<float>::quiet_NaN() };
	uint32 r = i.Bits();
	return sRecord(i, cValues[r % std::size(cValues)]);
}

// 0, -0, 1 or -1, so that the sign of a sum that is 0 shows
static float Z(In &i)
{
	static const float cValues[] = { 0.0f, -0.0f, 1.0f, -1.0f };
	uint32 r = i.Bits();
	return sRecord(i, cValues[r % std::size(cValues)]);
}

static float3 Z3(In &i) { float x = Z(i), y = Z(i), z = Z(i); return float3(x, y, z); }
static float4 Z4(In &i) { float x = Z(i), y = Z(i), z = Z(i), w = Z(i); return float4(x, y, z, w); }
static float2 V2(In &i) { float x = F(i), y = F(i); return float2(x, y); }
static float3 V3(In &i) { float x = F(i), y = F(i), z = F(i); return float3(x, y, z); }
static float4 V4(In &i) { float x = F(i), y = F(i), z = F(i), w = F(i); return float4(x, y, z, w); }
static JPH_Mat44 M(In &i) { float4 a = V4(i), b = V4(i), c = V4(i), d = V4(i); return JPH_Mat44(a, b, c, d); }

static void Put(Out &o, const float2 &v) { o(v.x, v.y); }
static void Put(Out &o, const float3 &v) { o(v.x, v.y, v.z); }
static void Put(Out &o, const float4 &v) { o(v.x, v.y, v.z, v.w); }
static void Put(Out &o, const int4 &v) { o(v.x, v.y, v.z, v.w); }

// All operators and functions that the float vectors have in common
template <class V>
static void sVector(Out &o, const V &a, const V &b, float s)
{
	Put(o, a + b); Put(o, a - b); Put(o, a * b); Put(o, a / b);
	Put(o, a * s); Put(o, s * a); Put(o, a / s); Put(o, -a);
	V c = a;
	c += b; Put(o, c);
	c -= a; Put(o, c);
	c *= a; Put(o, c);
	c /= b; Put(o, c);
	c *= s; Put(o, c);
	c /= s; Put(o, c);
	o(dot(a, b), length(a));
	Put(o, normalize(a));
	Put(o, min(a, b));
	Put(o, max(a, b));
}

static Register sComputeMath("compute.math", {
	{ "float2", [](In &i, Out &o) { float2 a = V2(i), b = V2(i); float s = F(i); sVector(o, a, b, s); } },
	{ "float3", [](In &i, Out &o) { float3 a = V3(i), b = V3(i); float s = F(i); sVector(o, a, b, s); Put(o, cross(a, b)); Put(o, a.yzx); Put(o, a.zxy); Put(o, a.xzy); } },
	{ "float4", [](In &i, Out &o) { float4 a = V4(i), b = V4(i); float s = F(i); sVector(o, a, b, s); Put(o, a.xyz); Put(o, a.yzx); Put(o, float4(a.xyz, s)); Put(o, asint(a)); } },
	{ "round", [](In &i, Out &o) { float x = R(i), y = R(i), z = R(i), w = R(i); float4 v(x, y, z, w); Put(o, round(v)); Put(o, int4(v)); Put(o, int4(round(v))); } },
	{ "uint3", [](In &i, Out &o)
		{
			uint32 ax = i.Bits(), ay = i.Bits(), az = i.Bits(), bx = i.Bits(), by = i.Bits(), bz = i.Bits();
			uint3 a(ax, ay, az), b(bx, by, bz);
			uint3 m = min(a, b);
			o(m.x, m.y, m.z);
			Put(o, float3(a));
			// Only floats that fit in an uint
			float x = i.Range(-0.99f, 0.99f), y = i.Range(0.0f, 4.0e9f), z = i.Range(0.0f, 100.0f);
			uint3 c = uint3(float3(x, y, z));
			o(c.x, c.y, c.z);
		} },
	{ "int4", [](In &i, Out &o) { int x = int(i.Bits()), y = int(i.Bits()), z = int(i.Bits()), w = int(i.Bits()); Put(o, float4(int4(x, y, z, w))); } },
	{ "closest_point_on_line", [](In &i, Out &o) { float3 a = V3(i), ab = V3(i); Put(o, JPH_GetClosestPointOnLine(a, ab)); } },
	{ "closest_point_on_segment", [](In &i, Out &o)
		{
			float x = i.Range(-1, 1), y = i.Range(-1, 1), z = i.Range(-1, 1), u = i.Range(-1, 1), v = i.Range(-1, 1), w = i.Range(-1, 1);
			Put(o, JPH_GetClosestPointOnLine(float3(x, y, z), float3(u, v, w)));
		} },
	{ "mat44", [](In &i, Out &o) { JPH_Mat44 m = M(i); float3 v = V3(i); Put(o, JPH_Mat44Mul3x4Vec3(m, v)); Put(o, JPH_Mat44Mul3x3Vec3(m, v)); } },
	{ "plane", [](In &i, Out &o)
		{
			float3 point = V3(i), normal = V3(i);
			float4 plane = V4(i);
			Put(o, JPH_PlaneFromPointAndNormal(point, normal));
			Put(o, JPH_PlaneGetNormal(plane));
			o(JPH_PlaneSignedDistance(plane, point));
		} },
	{ "quat_mul_vec3", [](In &i, Out &o) { float4 q = V4(i); float3 v = V3(i); Put(o, JPH_QuatMulVec3(q, v)); } },
	{ "quat_mul_quat", [](In &i, Out &o) { float4 a = V4(i), b = V4(i); Put(o, JPH_QuatMulQuat(a, b)); } },
	{ "quat_imaginary_mul_quat", [](In &i, Out &o) { float3 a = V3(i); float4 b = V4(i); Put(o, JPH_QuatImaginaryMulQuat(a, b)); } },
	{ "quat_rotate_axis_z", [](In &i, Out &o) { float4 q = V4(i); Put(o, JPH_QuatRotateAxisZ(q)); Put(o, JPH_QuatConjugate(q)); } },
	{ "rotation", [](In &i, Out &o)
		{
			JPH::Quat a = i.Rot(), b = i.Rot();
			JPH::Vec3 v = i.V3(-10.0f, 10.0f);
			float4 qa(a.GetX(), a.GetY(), a.GetZ(), a.GetW()), qb(b.GetX(), b.GetY(), b.GetZ(), b.GetW());
			float3 p(v.GetX(), v.GetY(), v.GetZ());
			Put(o, JPH_QuatMulVec3(qa, p));
			Put(o, JPH_QuatMulQuat(qa, qb));
			Put(o, JPH_QuatImaginaryMulQuat(p, qa));
			Put(o, JPH_QuatRotateAxisZ(qa));
			Put(o, JPH_QuatFromMat33(JPH_QuatMulVec3(qa, float3(1, 0, 0)), JPH_QuatMulVec3(qa, float3(0, 1, 0)), JPH_QuatMulVec3(qa, float3(0, 0, 1))));
		} },
	{ "quat_from_mat33", [](In &i, Out &o) { float3 a = V3(i), b = V3(i), c = V3(i); Put(o, JPH_QuatFromMat33(a, b, c)); } },
	{ "quat_from_mat33_ties", [](In &i, Out &o)
		{
			// Equal diagonals choose the branch, others make the order of the subtractions visible
			for (int k = 0; k < 16; ++k)
			{
				// Small diagonals, too: then adding 1 to one of them drops bits
				float max = k < 6? 0.5f : 0.01f, min = k < 6? -1.0f : -0.1f;
				float ax = k < 4? D(i) : i.Range(min, max), ay = i.Range(-1, 1), az = i.Range(-1, 1);
				float bx = i.Range(-1, 1), by = k < 4? D(i) : i.Range(min, max), bz = i.Range(-1, 1);
				float cx = i.Range(-1, 1), cy = i.Range(-1, 1), cz = k < 4? D(i) : i.Range(min, max);
				Put(o, JPH_QuatFromMat33(float3(ax, ay, az), float3(bx, by, bz), float3(cx, cy, cz)));
			}
		} },
	{ "signed_zeros", [](In &i, Out &o)
		{
			for (int k = 0; k < 4; ++k)
			{
				float3 a = Z3(i), b = Z3(i);
				float4 q = Z4(i), r = Z4(i);
				Put(o, cross(a, b));
				Put(o, JPH_GetClosestPointOnLine(a, b));
				Put(o, JPH_PlaneFromPointAndNormal(a, b));
				Put(o, JPH_QuatMulVec3(q, a));
				Put(o, JPH_QuatMulQuat(q, r));
				Put(o, JPH_QuatImaginaryMulQuat(a, q));
				Put(o, JPH_QuatRotateAxisZ(q));
			}
		} },
	{ "quat_decompress", [](In &i, Out &o) { Put(o, JPH_QuatDecompress(C(i))); } },
	{ "vec3_decompress_unit", [](In &i, Out &o) { Put(o, JPH_Vec3DecompressUnit(C(i))); } },
});

} // ComputeMathOracle
