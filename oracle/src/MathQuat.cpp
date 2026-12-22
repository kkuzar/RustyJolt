// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

static Quat sQ(In &i)	{ return Quat(i.V4()); }

static Register sQuat("math.quat", {
	{ "multiply", [](In &i, Out &o) { Quat a = sQ(i), b = sQ(i); o(a * b); } },
	{ "multiply_imaginary", [](In &i, Out &o) { Vec3 a = i.V3(); Quat b = sQ(i); o(Quat::sMultiplyImaginary(a, b)); } },
	{ "arithmetic", [](In &i, Out &o) { Quat a = sQ(i), b = sQ(i); float s = i.F(); o(a + b, a - b, -a, a * s, s * a, a / s, a.LERP(b, s)); } },
	{ "unary", [](In &i, Out &o) { Quat a = sQ(i), b = sQ(i); o(a.Dot(b), a.LengthSq(), a.Length(), a.Normalized(), a.Conjugated(), a.Inversed(), a.EnsureWPositive(), a.GetPerpendicular(), a.IsClose(b), a.IsNormalized(0.5f), a == b); } },
	{ "rotation", [](In &i, Out &o) { Vec3 a = i.Dir(); float s = i.F(cAngle); o(Quat::sRotation(a, s)); } },
	{ "axis_angle", [](In &i, Out &o) { Quat q = i.Rot(); float dt = i.Range(0.01f, 1); Vec3 axis; float angle; q.GetAxisAngle(axis, angle); o(axis, angle, q.GetAngularVelocity(dt)); } },
	{ "axis_angle_small", [](In &i, Out &o) {
		Quat q = Quat(Vec4(i.V3(-0.02f, 0.02f), 1)).Normalized(); float dt = i.Range(0.01f, 1); Vec3 axis; float angle; q.GetAxisAngle(axis, angle); o(axis, angle, q.GetAngularVelocity(dt)); } },
	{ "from_to", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(), c = i.Dir(), d = i.Dir(); o(Quat::sFromTo(a, b), Quat::sFromTo(c, d), Quat::sFromTo(c, -c), Quat::sFromTo(a, a)); } },
	{ "random", [](In &i, Out &o) { RandomBits r { i }; o(Quat::sRandom(r)); } },
	{ "euler", [](In &i, Out &o) { Vec3 a = i.V3(cAngle); Quat q = i.Rot(); o(Quat::sEulerAngles(a), q.GetEulerAngles()); } },
	{ "rotate", [](In &i, Out &o) { Quat q = i.Rot(); Vec3 v = i.V3(); o(q * v, q.InverseRotate(v), q.RotateAxisX(), q.RotateAxisY(), q.RotateAxisZ()); } },
	{ "twist", [](In &i, Out &o) { Quat q = i.Rot(); Vec3 a = i.Dir(); Quat s, t; q.GetSwingTwist(s, t); o(q.GetTwist(a), q.GetRotationAngle(a), s, t); } },
	{ "twist_any", [](In &i, Out &o) { Quat q = sQ(i); Vec3 a = i.Dir(); Quat s, t; q.GetSwingTwist(s, t); o(q.GetTwist(a), q.GetRotationAngle(a), s, t); } },
	{ "slerp", [](In &i, Out &o) { Quat a = i.Rot(), b = i.Rot(); Vec4 d = i.V4(-0.01f, 0.01f); float s = i.Range(0, 1); o(a.SLERP(b, s), a.SLERP(Quat(a.GetXYZW() + d).Normalized(), s)); } },
	{ "storage", [](In &i, Out &o) {
		Quat a = i.Rot(); Float3 f[2] = { { 0, 0, 0 }, { 0, 0, 0 } }; a.StoreFloat3(f);
		o(f[0].x, f[0].y, f[0].z, Quat::sLoadFloat3Unsafe(f[0]), a.CompressUnitQuat(), Quat::sDecompressUnitQuat(i.Bits())); } },
});
