// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Math/FindRoot.h>
#include <Jolt/Math/Trigonometry.h>

static Register sScalar("math.scalar", {
	{ "center_angle_around_zero", [](In &i, Out &o) { o(CenterAngleAroundZero(i.Range(-20, 20))); } },
	{ "difference_of_products", [](In &i, Out &o) { float a = i.F(), b = i.F(), c = i.F(), d = i.F(); o(DifferenceOfProducts(a, b, c, d)); } },
	{ "clamp", [](In &i, Out &o) { float v = i.F(), a = i.F(), b = i.F(); o(Clamp(v, a, b)); } },
	{ "sin_cos", [](In &i, Out &o) { float a = i.F(cAngle); o(Sin(a), Cos(a)); } },
	{ "tan", [](In &i, Out &o) { o(Tan(i.F(cAngle))); } },
	{ "inverse", [](In &i, Out &o) { float a = i.Range(-1.5f, 1.5f); o(ASin(a), ACos(a), ACosApproximate(a)); } },
	{ "mul_rsqrt", [](In &i, Out &o) { float a = i.F(), b = i.Range(FLT_MIN, 1000); o(MulRSqrtApproximate(a, b)); } },
	{ "sign", [](In &i, Out &o) { float a = i.F(); o(Sign(a), Square(a), Cubed(a), DegreesToRadians(a), RadiansToDegrees(a)); } },
	{ "find_root", [](In &i, Out &o) { float a = i.F(), b = i.F(), c = i.F(), x1 = 0, x2 = 0; int n = FindRoot(a, b, c, x1, x2); o(n, x1, x2); } },
	{ "atan", [](In &i, Out &o) { float a = i.F(), b = i.F(); o(ATan(a), ATan2(a, b)); } },
});
