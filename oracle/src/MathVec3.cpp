// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

static Register sVec3("math.vec3", {
	{ "arithmetic", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(); float s = i.F(); o(a + b, a - b, a * b, a / b, a * s, s * a, a / s, -a, (a / b).IsNaN()); } },
	{ "assign", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(); float s = i.F(); a += b; o(a); a *= b; o(a); a -= b; o(a); a *= s; o(a); a /= s; o(a); } },
	{ "fused", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(), c = i.V3(), d = i.V3(); o(Vec3::sFusedMultiplyAdd(a, b, c), Vec3::sDifferenceOfProducts(a, b, c, d)); } },
	{ "min_max", [](In &i, Out &o) {
		Vec3 a = i.V3(cNoNegativeZero), b = i.V3(cNoNegativeZero), c = i.V3(cNoNegativeZero);
		o(Vec3::sMin(a, b), Vec3::sMax(a, b), Vec3::sClamp(c, a, b), a.Abs(), a.ReduceMin(), a.ReduceMax()); } },
	{ "compare", [](In &i, Out &o) {
		Vec3 a = i.V3(), b = i.V3();
		o(Vec3::sEquals(a, b), Vec3::sLess(a, b), Vec3::sLessOrEqual(a, b), Vec3::sGreater(a, b), Vec3::sGreaterOrEqual(a, b));
		o(a == b, a.GetLowestComponentIndex(), a.GetHighestComponentIndex()); } },
	{ "bits", [](In &i, Out &o) {
		Vec3 a = i.V3(), b = i.V3(); UVec4 c = i.U4();
		o(Vec3::sSelect(a, b, c), Vec3::sOr(a, b), Vec3::sXor(a, b), Vec3::sAnd(a, b), a.GetSign(), a.FlipSign<-1, 1, -1>(), a.FlipSign<1, -1, 1>(), a.ReinterpretAsInt()); } },
	{ "reduce", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(); o(a.ReduceSum(), a.Dot(b), a.DotV(b), a.DotV4(b), a.LengthSq(), a.Length(), a.IsClose(b, 1.0f), a.IsNearZero(1.0f), a.IsNormalized(0.5f)); } },
	{ "cross", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(); o(a.Cross(b), a.CrossPrecise(b)); } },
	{ "normalized", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(); o(a.Normalized(), a.NormalizedOr(b), a.Reciprocal(), a.Sqrt()); } },
	{ "perpendicular", [](In &i, Out &o) { o(i.V3().GetNormalizedPerpendicular()); } },
	// See to_int of Vec4
	{ "to_int", [](In &i, Out &o) { o(i.V3([](float v) { return v > -1.0f && v < 2147483648.0f; }).ToInt()); } },
	{ "unit_spherical", [](In &i, Out &o) { float a = i.F(cAngle), b = i.F(cAngle); o(Vec3::sUnitSpherical(a, b)); } },
	{ "random", [](In &i, Out &o) { RandomBits r { i }; o(Vec3::sRandom(r)); } },
	{ "unit_sphere", [](In &i, Out &o) { o(Vec3::sUnitSphere[uint(i.Int(0, 1025))]); } },
	{ "compress", [](In &i, Out &o) { Vec3 v = i.Dir(); uint32 b = i.Bits(); o(v.CompressUnitVector(), Vec3::sDecompressUnitVector(b)); } },
	{ "access", [](In &i, Out &o) {
		Vec3 a = i.V3(); Vec4 b = i.V4(); Float3 f; a.StoreFloat3(&f);
		o(a.Swizzle<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), a.Swizzle<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X>(), a.SplatX(), a.SplatY(), a.SplatZ(), Vec3(b), Vec3(f)); } },
});
