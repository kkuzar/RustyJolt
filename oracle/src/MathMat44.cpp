// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

static Mat44 sM(In &i)	{ Vec4 x = i.V4(), y = i.V4(), z = i.V4(), w = i.V4(); return Mat44(x, y, z, w); }

/// The bottom row of the 3x3 part is zero
static Mat44 sR(In &i)	{ Vec3 x = i.V3(), y = i.V3(), z = i.V3(), w = i.V3(); return Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(z, 0), w); }

static Register sMat44("math.mat44", {
	{ "rotation_xyz", [](In &i, Out &o) { float a = i.F(cAngle); o(Mat44::sRotationX(a), Mat44::sRotationY(a), Mat44::sRotationZ(a)); } },
	{ "rotation", [](In &i, Out &o) { o(Mat44::sRotation(i.Rot())); } },
	{ "rotation_axis_angle", [](In &i, Out &o) { Vec3 a = i.Dir(); float s = i.F(cAngle); o(Mat44::sRotation(a, s)); } },
	{ "rotation_translation", [](In &i, Out &o) { Quat q = i.Rot(); Vec3 t = i.V3(); o(Mat44::sRotationTranslation(q, t), Mat44::sInverseRotationTranslation(q, t)); } },
	{ "construct", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(); float s = i.F(); o(Mat44::sTranslation(a), Mat44::sScale(a), Mat44::sScale(s), Mat44::sOuterProduct(a, b)); } },
	// For a component of +0 SSE gives 0, but NEON -0
	{ "cross_product", [](In &i, Out &o) { o(Mat44::sCrossProduct(i.V3([](float v) { return v != 0.0f || std::signbit(v); }))); } },
	{ "quat_multiply", [](In &i, Out &o) { Quat q(i.V4()); o(Mat44::sQuatLeftMultiply(q), Mat44::sQuatRightMultiply(q)); } },
	{ "look_at", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(), c = i.V3(); o(Mat44::sLookAt(a, b, c)); } },
	{ "perspective", [](In &i, Out &o) { float a = i.Range(0.1f, 3), b = i.Range(0.5f, 2), c = i.Range(0.01f, 1), d = i.Range(10, 1000); o(Mat44::sPerspective(a, b, c, d)); } },
	{ "multiply", [](In &i, Out &o) { Mat44 a = sM(i), b = sM(i); o(a * b); } },
	{ "multiply_vector", [](In &i, Out &o) { Mat44 a = sM(i); Vec3 b = i.V3(); Vec4 c = i.V4(); o(a * b, a * c, a.Multiply3x3(b), a.Multiply3x3Transposed(b)); } },
	{ "multiply_3x3", [](In &i, Out &o) { Mat44 a = sR(i), b = sR(i); o(a.Multiply3x3(b), a.Multiply3x3LeftTransposed(b), a.Multiply3x3RightTransposed(b)); } },
	{ "arithmetic", [](In &i, Out &o) { Mat44 a = sM(i), b = sM(i); float s = i.F(); o(a + b, a - b, -a, a * s, a == b, a.IsClose(b, 1.0f)); } },
	{ "transposed", [](In &i, Out &o) { Mat44 a = sM(i); o(a.Transposed(), a.Transposed3x3(), a.GetRotationSafe(), a.GetDiagonal3(), a.GetDiagonal4()); } },
	{ "inversed", [](In &i, Out &o) { o(sM(i).Inversed()); } },
	{ "inversed_transform", [](In &i, Out &o) { Mat44 a = i.Transform(1000); o(a.Inversed(), a.InversedRotationTranslation(), a.Inversed3x3()); } },
	{ "inversed_3x3", [](In &i, Out &o) { Mat44 a = sM(i), b = Mat44::sZero(); bool r = b.SetInversed3x3(a); o(a.GetDeterminant3x3(), a.Adjointed3x3(), a.Inversed3x3(), r, b); } },
	{ "quaternion", [](In &i, Out &o) { Quat q = i.Rot(); o(Mat44::sRotation(q).GetQuaternion(), sM(i).GetQuaternion()); } },
	{ "direction_preserving", [](In &i, Out &o) { Mat44 a = sR(i); o(a.GetDirectionPreservingMatrix(), a.GetRotation()); } },
	{ "translated_scaled", [](In &i, Out &o) { Mat44 a = sM(i); Vec3 b = i.V3(); o(a.PreTranslated(b), a.PostTranslated(b), a.PreScaled(b), a.PostScaled(b)); } },
	{ "decompose", [](In &i, Out &o) { Mat44 a = sM(i); Vec3 s; Mat44 m = a.Decompose(s); o(m, s); } },
});
