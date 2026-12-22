// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

static Mat44 sM(In &i)		{ Vec4 x = i.V4(), y = i.V4(), z = i.V4(), w = i.V4(); return Mat44(x, y, z, w); }
static DMat44 sDM(In &i)	{ Vec4 x = i.V4(), y = i.V4(), z = i.V4(); DVec3 w = i.D3(); return DMat44(x, y, z, w); }

static Register sDMat44("math.dmat44", {
	{ "rotation_translation", [](In &i, Out &o) { Quat q = i.Rot(); DVec3 t = i.D3(); o(DMat44::sRotation(q), DMat44::sRotationTranslation(q, t), DMat44::sInverseRotationTranslation(q, t)); } },
	{ "construct", [](In &i, Out &o) { Mat44 a = sM(i); DVec3 b = i.D3(); Vec3 c = i.V3(); o(DMat44(a), DMat44(a, b), DMat44::sTranslation(b), DMat44::sScale(c)); } },
	{ "to_mat44", [](In &i, Out &o) { DMat44 a = sDM(i); o(a.ToMat44(), a.GetRotation(), a.Transposed3x3(), a.GetQuaternion(), a.GetDirectionPreservingMatrix()); } },
	{ "multiply", [](In &i, Out &o) { DMat44 a = sDM(i), b = sDM(i); o(a * b, a == b, a.IsClose(b, 1.0f)); } },
	{ "multiply_mat44", [](In &i, Out &o) { DMat44 a = sDM(i); Mat44 b = sM(i); o(a * b); } },
	{ "multiply_vector", [](In &i, Out &o) { DMat44 a = sDM(i); Vec3 b = i.V3(); DVec3 c = i.D3(); o(a * b, a * c, a.Multiply3x3(b), a.Multiply3x3(c), a.Multiply3x3Transposed(b)); } },
	{ "inversed", [](In &i, Out &o) { DMat44 a = sDM(i); o(a.Inversed(), a.InversedRotationTranslation()); } },
	{ "translated_scaled", [](In &i, Out &o) { DMat44 a = sDM(i); Vec3 b = i.V3(); DVec3 c = i.D3(); o(a.PreTranslated(b), a.PreTranslated(c), a.PostTranslated(b), a.PostTranslated(c), a.PreScaled(b), a.PostScaled(b)); } },
	{ "decompose", [](In &i, Out &o) { DMat44 a = sDM(i); Vec3 s; DMat44 m = a.Decompose(s); o(m, s); } },
});
