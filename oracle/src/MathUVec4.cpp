// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

static Register sUVec4("math.uvec4", {
	{ "arithmetic", [](In &i, Out &o) { UVec4 a = i.U4(), b = i.U4(); o(a + b, a - b, a * b, a.Dot(b), a.DotV(b), UVec4::sMin(a, b), UVec4::sMax(a, b), UVec4::sEquals(a, b), a == b); } },
	{ "bits", [](In &i, Out &o) { UVec4 a = i.U4(), b = i.U4(), c = i.U4(); o(UVec4::sOr(a, b), UVec4::sXor(a, b), UVec4::sAnd(a, b), UVec4::sNot(a), UVec4::sSelect(a, b, c)); } },
	{ "trues", [](In &i, Out &o) { UVec4 a = i.U4(); o(a.GetTrues(), a.CountTrues(), a.TestAnyTrue(), a.TestAnyXYZTrue(), a.TestAllTrue(), a.TestAllXYZTrue()); } },
	{ "sort", [](In &i, Out &o) { UVec4 a = i.U4(), b = i.U4(); o(UVec4::sSort4True(a, b)); } },
	{ "shift", [](In &i, Out &o) {
		UVec4 a = i.U4();
		o(a.LogicalShiftLeft<1>(), a.LogicalShiftLeft<31>(), a.LogicalShiftRight<7>(), a.LogicalShiftRight<31>(), a.ArithmeticShiftRight<7>(), a.ArithmeticShiftRight<31>()); } },
	{ "expand", [](In &i, Out &o) { UVec4 a = i.U4(); o(a.Expand4Uint16Lo(), a.Expand4Uint16Hi(), a.Expand4Byte0(), a.Expand4Byte4(), a.Expand4Byte8(), a.Expand4Byte12()); } },
	// With a set highest bit SSE converts to a negative number, but NEON to a positive number
	{ "to_float", [](In &i, Out &o) { o(i.U4Positive().ToFloat()); } },
	{ "reinterpret", [](In &i, Out &o) { o(i.U4().ReinterpretAsFloat()); } },
	{ "access", [](In &i, Out &o) {
		UVec4 a = i.U4(); int n = i.Int(0, 4);
		o(a.Swizzle<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), a.Swizzle<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>(), a.SplatX(), a.SplatY(), a.SplatZ(), a.SplatW(), a.ShiftComponents4Minus(n)); } },
	{ "gather", [](In &i, Out &o) {
		uint32 v[8]; for (uint32 &u : v) u = i.Bits();
		uint32 x = i.Int(0, 7), y = i.Int(0, 7), z = i.Int(0, 7), w = i.Int(0, 7);
		o(UVec4::sGatherInt4<4>(v, UVec4(x, y, z, w)), UVec4::sGatherInt4<1>(v, UVec4(4 * x, 4 * y, 4 * z, 4 * w)), UVec4::sLoadInt(v)); } },
});
