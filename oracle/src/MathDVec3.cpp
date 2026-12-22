// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

static Register sDVec3("math.dvec3", {
	{ "arithmetic", [](In &i, Out &o) { DVec3 a = i.D3(), b = i.D3(); double s = i.D(); o(a + b, a - b, a * b, a / b, a * s, s * a, a / s, -a, (a / b).IsNaN()); } },
	{ "assign", [](In &i, Out &o) { DVec3 a = i.D3(), b = i.D3(); double s = i.D(); Vec3 c = i.V3(); a += b; o(a); a *= b; o(a); a -= b; o(a); a *= s; o(a); a /= s; o(a); a += c; o(a); a -= c; o(a); } },
	{ "mixed", [](In &i, Out &o) { DVec3 a = i.D3(); Vec3 b = i.V3(); Vec4 c = i.V4(); o(a + b, a - b, DVec3(b), DVec3(c), DVec3::sFusedMultiplyAdd(a, DVec3(b), DVec3(c))); } },
	{ "min_max", [](In &i, Out &o) { DVec3 a = i.D3(cNoNegativeZero), b = i.D3(cNoNegativeZero), c = i.D3(cNoNegativeZero); o(DVec3::sMin(a, b), DVec3::sMax(a, b), DVec3::sClamp(c, a, b), a.Abs()); } },
	{ "compare", [](In &i, Out &o) {
		DVec3 a = i.D3(), b = i.D3();
		for (DVec3 c : { DVec3::sEquals(a, b), DVec3::sLess(a, b), DVec3::sLessOrEqual(a, b), DVec3::sGreater(a, b), DVec3::sGreaterOrEqual(a, b) })
			o(c, c.GetTrues(), c.TestAnyTrue(), c.TestAllTrue());
		o(a == b); } },
	{ "bits", [](In &i, Out &o) { DVec3 a = i.D3(), b = i.D3(), c = i.D3(); o(DVec3::sSelect(a, b, c), DVec3::sOr(a, b), DVec3::sXor(a, b), DVec3::sAnd(a, b), a.GetSign(), a.GetTrues()); } },
	{ "reduce", [](In &i, Out &o) { DVec3 a = i.D3(), b = i.D3(); o(a.Dot(b), a.LengthSq(), a.Length(), a.IsClose(b, 1.0), a.IsNearZero(1.0), a.IsNormalized(0.5)); } },
	{ "cross", [](In &i, Out &o) { DVec3 a = i.D3(), b = i.D3(); o(a.Cross(b)); } },
	{ "normalized", [](In &i, Out &o) { DVec3 a = i.D3(); o(a.Normalized(), a.Reciprocal(), a.Sqrt()); } },
	{ "round", [](In &i, Out &o) { DVec3 a = i.D3(); o(a.PrepareRoundToZero(), a.PrepareRoundToInf(), a.ToVec3RoundDown(), a.ToVec3RoundUp(), Vec3(a)); } },
});
