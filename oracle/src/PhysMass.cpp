// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/MassProperties.h>
#include <Jolt/Physics/Collision/Shape/PolyhedronSubmergedVolumeCalculator.h>
#include <Jolt/Physics/Collision/Shape/ScaleHelpers.h>
#include <sstream>

// Out finds this because its argument is of this namespace
namespace JPH
{
	using ::sPush;
	static void sPush(Words &w, const MassProperties &v)	{ sPush(w, v.mMass); sPush(w, v.mInertia); }
}

/// Records only the result of inDraw, and not what it draws
template <class D>
static auto sRecord(In &i, const D &inDraw)
{
	size_t n = i.mWords.size();
	auto v = inDraw();
	i.mWords.resize(n);
	sPush(i.mWords, v);
	return v;
}

/// Any matrix; as in an inertia tensor the bottom row is 0, 0, 0, 1
static Mat44 sMatrix(In &i)
{
	return sRecord(i, [&i]() { Vec3 x = i.V3(), y = i.V3(), z = i.V3(); return Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(z, 0), Vec4(0, 0, 0, 1)); });
}

/// The rotated inertia of three moments, one in three times with equal values
static Mat44 sInertia(In &i)
{
	Mat44 r = Mat44::sRotation(i.Rot());
	float x = i.Range(0.1f, 10), y = i.Int(0, 2) == 0? x : i.Range(0.1f, 10), z = i.Int(0, 2) == 0? y : i.Range(0.1f, 10);
	return r.Multiply3x3(Mat44::sScale(Vec3(x, y, z))).Multiply3x3RightTransposed(r);
}

static MassProperties sMass(In &i)
{
	return sRecord(i, [&i]() {
		MassProperties m;
		bool any = i.Int(0, 1) == 0;
		m.mMass = any? i.F() : i.Range(0, 100);
		m.mInertia = any? sMatrix(i) : sInertia(i);
		return m; });
}

/// The assertion at the end of DecomposePrincipalMomentsOfInertia, which this build does not have
static bool sIsPrecise(const MassProperties &inMass, Mat44Arg inRotation, Vec3Arg inDiagonal)
{
	Mat44 m = inRotation * Mat44::sScale(inDiagonal) * inRotation.Inversed();
	for (int c = 0; c < 3; ++c)
		if (!m.GetColumn3(c).IsClose(inMass.mInertia.GetColumn3(c), inMass.mInertia.GetColumn3(c).LengthSq() * 1.0e-10f))
			return false;
	return true;
}

static void sDecompose(In &i, Out &o)
{
	for (size_t n = i.mWords.size();; i.mWords.resize(n))
	{
		MassProperties m = sRecord(i, [&i]() {
			MassProperties v;
			v.mMass = 1.0f;
			int kind = i.Int(0, 5);
			if (kind == 0) // Diagonal with ties and zeros
			{
				float x = float(i.Int(0, 2)), y = float(i.Int(0, 2)), z = float(i.Int(0, 2));
				v.mInertia = Mat44::sScale(Vec3(x, y, z));
			}
			else
				v.mInertia = sInertia(i);
			if (kind == 1) // NaN never converges
				v.mInertia(0, 1) = v.mInertia(1, 0) = NAN;
			return v; });
		Mat44 rotation;
		Vec3 diagonal;
		if (!m.DecomposePrincipalMomentsOfInertia(rotation, diagonal))
			o(false);
		else if (sIsPrecise(m, rotation, diagonal))
			o(true, rotation, diagonal);
		else
			continue;
		return;
	}
}

static Register sMassProperties("phys.mass_properties", {
	{ "decompose", sDecompose },
	{ "solid_box", [](In &i, Out &o) {
		MassProperties m; o(m); Vec3 s = sRecord(i, [&i]() { return i.Int(0, 2) == 0? i.V3() : i.V3(0, 10); }); float d = i.Range(0, 2000);
		m.SetMassAndInertiaOfSolidBox(s, d); o(m, MassProperties::sGetEquivalentSolidBoxSize(m.mMass, m.mInertia.GetDiagonal3()));
		float n = i.F(); Vec3 v = i.V3(); o(MassProperties::sGetEquivalentSolidBoxSize(n, v)); } },
	{ "scale_to_mass", [](In &i, Out &o) { MassProperties m = sMass(i); m.ScaleToMass(i.F()); o(m); } },
	{ "rotate", [](In &i, Out &o) { MassProperties m = sMass(i); m.Rotate(sRecord(i, [&i]() { return i.Int(0, 2) == 0? sMatrix(i) : Mat44::sRotation(i.Rot()); })); o(m); } },
	{ "translate", [](In &i, Out &o) { MassProperties m = sMass(i); m.Translate(i.V3()); o(m); } },
	{ "scale", [](In &i, Out &o) { MassProperties m = sMass(i); m.Scale(i.V3()); o(m); } },
	{ "equal", [](In &i, Out &o) {
		MassProperties a = sMass(i), b = sRecord(i, [&i, &a]() {
			MassProperties v = a; int n = i.Int(0, 33);
			if (n == 0) v.mMass += 1.0f; else if (n <= 16) v.mInertia((n - 1) % 4, (n - 1) / 4) += 1.0f;
			return v; });
		o(a == b, a != b); } },
	{ "binary_state", [](In &i, Out &o) {
		MassProperties m = sMass(i), r;
		std::stringstream data;
		StreamOutWrapper out(data); m.SaveBinaryState(out);
		std::string bytes = data.str();
		for (size_t b = 0; b < bytes.size(); b += 4) { float f; memcpy(&f, bytes.data() + b, 4); o(f); }
		StreamInWrapper in(data); r.RestoreBinaryState(in); o(r); } },
});

/// Any scale, a scale around the tolerances, or an ordinary scale. Without -0, see cNoNegativeZero.
static Vec3 sScale(In &i)
{
	return sRecord(i, [&i]() {
		switch (i.Int(0, 5))
		{
		case 0:		return i.V3(cNoNegativeZero);
		case 1:		return i.V3(-2.0e-6f, 2.0e-6f);
		case 2:		return Vec3::sOne() + i.V3(-1.0e-4f, 1.0e-4f);
		case 3:		{ float s = i.Range(-3, 3); return Vec3::sReplicate(s) + i.V3(-1.0e-4f, 1.0e-4f); }
		case 4:		{ float s = i.Range(-3, 3); Vec3 v = Vec3::sReplicate(s); v.SetY(i.Range(-3, 3)); return v; }
		default:	return i.V3(-3, 3);
		} });
}

static Register sScaleHelpers("phys.scale_helpers", {
	{ "properties", [](In &i, Out &o) {
		using namespace ScaleHelpers;
		Vec3 s = sScale(i); float r = i.Range(0, 0.1f);
		o(IsNotScaled(s), IsUniformScale(s), IsUniformScaleXZ(s), ScaleConvexRadius(r, s), IsInsideOut(s), IsZeroScale(s)); } },
	{ "make", [](In &i, Out &o) { using namespace ScaleHelpers; Vec3 s = sScale(i); o(MakeNonZeroScale(s), MakeUniformScale(s), MakeUniformScaleXZ(s)); } },
	{ "rotated", [](In &i, Out &o) {
		// Half of the rotations are multiples of 90 degrees, which allow every scale
		Quat q = sRecord(i, [&i]() {
			if (i.Int(0, 1) == 0)
				return i.Rot();
			Vec3 axis = Vec3::sZero();
			axis.SetComponent(uint(i.Int(0, 2)), 1.0f);
			return Quat::sRotation(axis, 0.5f * JPH_PI * float(i.Int(-2, 2))); });
		Vec3 s = sScale(i);
		o(ScaleHelpers::CanScaleBeRotated(q, s), ScaleHelpers::RotateScale(q, s)); } },
});

/// Three in four times an ordinary transform; else only a scale, so that points can be exactly on or very near the surface
static void sSubmerged(In &i, Out &o, const Array<Vec3> &inPoints, const Array<std::array<int, 3>> &inFaces, bool inRandomPoints)
{
	int kind = i.Int(0, 7);
	i.mWords.clear();
	Mat44 transform = sRecord(i, [&]() {
		if (kind == 0)
			return Mat44::sScale(1.0e-7f);
		if (kind == 1)
		{
			float x = float(i.Int(-1, 2)), y = float(i.Int(-1, 2)), z = float(i.Int(-1, 2));
			return Mat44::sScale(Vec3(x, y, z));
		}
		Mat44 t = i.Transform(1);
		return t * Mat44::sScale(i.V3(0.1f, 3)); });
	Array<Vec3> points = inPoints;
	for (Vec3 &p : points)
		p = sRecord(i, [&]() { return inRandomPoints? i.V3(-2, 2) : p; });
	Vec4 plane = sRecord(i, [&]() {
		Vec3 n = i.Dir();
		float c = kind == 0? 0.0f : kind == 1? float(i.Int(-1, 1)) : i.Range(-2, 2);
		return Vec4(n, c); });

	Array<PolyhedronSubmergedVolumeCalculator::Point> buffer(points.size());
	PolyhedronSubmergedVolumeCalculator c(transform, points.data(), sizeof(Vec3), int(points.size()), Plane(plane), buffer.data() JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
	int reference = c.GetReferencePointIdx();
	o(c.AreAllAbove(), c.AreAllBelow(), reference);
	float volume;
	Vec3 center;
	if (!c.AreAllAbove())
		for (const std::array<int, 3> &f : inFaces)
			if (f[0] != reference && f[1] != reference && f[2] != reference)
			{
				c.AddFace(f[0], f[1], f[2]);
				c.GetResult(volume, center);
				o(volume, center);
			}
	c.GetResult(volume, center);
	o(volume, center);
	for (const PolyhedronSubmergedVolumeCalculator::Point &p : buffer)
		o(p.mPosition, p.mDistanceToSurface, p.mAboveSurface);
}

/// The box of ConvexShape::GetSubmergedVolume
static void sSubmergedBox(In &i, Out &o)
{
	Array<Vec3> points;
	for (int p = 0; p < 8; ++p)
		points.push_back(Vec3(p & 1? 1.0f : -1.0f, p & 2? 1.0f : -1.0f, p & 4? 1.0f : -1.0f));
	Array<std::array<int, 3>> faces;
	for (std::array<int, 4> f : { std::array<int, 4>{ 0, 2, 3, 1 }, { 4, 6, 2, 0 }, { 4, 5, 7, 6 }, { 1, 3, 7, 5 }, { 2, 6, 7, 3 }, { 0, 1, 5, 4 } })
	{
		faces.push_back({ f[0], f[1], f[2] });
		faces.push_back({ f[0], f[2], f[3] });
	}
	sSubmerged(i, o, points, faces, false);
}

static Register sSubmergedModule("phys.submerged", {
	{ "box", sSubmergedBox },
	{ "tetrahedron", [](In &i, Out &o) { sSubmerged(i, o, Array<Vec3>(4, Vec3::sZero()), { { 0, 1, 2 }, { 0, 3, 1 }, { 0, 2, 3 }, { 1, 3, 2 } }, true); } },
	{ "no_points", [](In &i, Out &o) { sSubmerged(i, o, {}, {}, false); } },
});
