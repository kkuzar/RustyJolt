// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

static Register sVec4("math.vec4", {
	{ "arithmetic", [](In &i, Out &o) { Vec4 a = i.V4(), b = i.V4(); float s = i.F(); o(a + b, a - b, a * b, a / b, a * s, s * a, a / s, -a, (a / b).IsNaN()); } },
	{ "assign", [](In &i, Out &o) { Vec4 a = i.V4(), b = i.V4(); float s = i.F(); a += b; o(a); a *= b; o(a); a -= b; o(a); a *= s; o(a); a /= s; o(a); } },
	{ "fused", [](In &i, Out &o) { Vec4 a = i.V4(), b = i.V4(), c = i.V4(), d = i.V4(); o(Vec4::sFusedMultiplyAdd(a, b, c), Vec4::sDifferenceOfProducts(a, b, c, d)); } },
	{ "min_max", [](In &i, Out &o) {
		Vec4 a = i.V4(cNoNegativeZero), b = i.V4(cNoNegativeZero), c = i.V4(cNoNegativeZero);
		o(Vec4::sMin(a, b), Vec4::sMax(a, b), Vec4::sClamp(c, a, b), a.Abs(), a.ReduceMin(), a.ReduceMax()); } },
	{ "compare", [](In &i, Out &o) {
		Vec4 a = i.V4(), b = i.V4();
		o(Vec4::sEquals(a, b), Vec4::sLess(a, b), Vec4::sLessOrEqual(a, b), Vec4::sGreater(a, b), Vec4::sGreaterOrEqual(a, b));
		o(a == b, a.GetLowestComponentIndex(), a.GetHighestComponentIndex()); } },
	{ "bits", [](In &i, Out &o) {
		Vec4 a = i.V4(), b = i.V4(); UVec4 c = i.U4();
		o(Vec4::sSelect(a, b, c), Vec4::sOr(a, b), Vec4::sXor(a, b), Vec4::sAnd(a, b), a.GetSign(), a.GetSignBits(), a.FlipSign<-1, 1, -1, 1>(), a.FlipSign<1, -1, 1, -1>(), a.ReinterpretAsInt()); } },
	{ "sort", [](In &i, Out &o) { Vec4 a = i.V4(), b = a; UVec4 c = i.U4(), d = c; Vec4::sSort4(a, c); Vec4::sSort4Reverse(b, d); o(a, c, b, d); } },
	{ "reduce", [](In &i, Out &o) { Vec4 a = i.V4(), b = i.V4(); o(a.ReduceSum(), a.Dot(b), a.DotV(b), a.LengthSq(), a.Length(), a.IsClose(b, 1.0f), a.IsNearZero(1.0f), a.IsNormalized(0.5f)); } },
	{ "normalized", [](In &i, Out &o) { Vec4 a = i.V4(); o(a.Normalized(), a.Reciprocal(), a.Sqrt()); } },
	// Out of range SSE gives 0x80000000 but NEON saturates, and NEON gives 0 for a negative number
	{ "to_int", [](In &i, Out &o) { o(i.V4([](float v) { return v > -1.0f && v < 2147483648.0f; }).ToInt()); } },
	{ "sin_cos", [](In &i, Out &o) { Vec4 s, c; i.V4(cAngle).SinCos(s, c); o(s, c); } },
	{ "tan", [](In &i, Out &o) { o(i.V4(cAngle).Tan()); } },
	{ "asin_acos", [](In &i, Out &o) { Vec4 a = i.V4(), b = i.V4(-1.01f, 1.01f); o(a.ASin(), a.ACos(), b.ASin(), b.ACos()); } },
	{ "atan", [](In &i, Out &o) { Vec4 a = i.V4(), b = i.V4(); o(a.ATan(), Vec4::sATan2(a, b)); } },
	{ "compress", [](In &i, Out &o) { Quat q = i.Rot(); uint32 b = i.Bits(); o(q.GetXYZW().CompressUnitVector(), Vec4::sDecompressUnitVector(b)); } },
	{ "access", [](In &i, Out &o) {
		Vec4 a = i.V4(); Vec3 b = i.V3();
		o(a.Swizzle<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), a.Swizzle<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>(), a.SplatX(), a.SplatY(), a.SplatZ(), a.SplatW(), a.SplatX3(), a.SplatY3(), a.SplatZ3(), a.SplatW3());
		o(Vec4(b), Vec4(b, a.GetW())); } },
	{ "gather", [](In &i, Out &o) {
		float v[8]; for (float &f : v) f = i.F();
		uint32 x = i.Int(0, 7), y = i.Int(0, 7), z = i.Int(0, 7), w = i.Int(0, 7);
		o(Vec4::sGatherFloat4<4>(v, UVec4(x, y, z, w)), Vec4::sGatherFloat4<1>(v, UVec4(4 * x, 4 * y, 4 * z, 4 * w))); } },
});
