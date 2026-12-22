// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StaticArray.h>
#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/Sphere.h>

// Out finds these because their argument is of this namespace
namespace JPH
{
	using ::sPush;
	static void sPush(Words &w, const AABox &v)		{ sPush(w, v.mMin); sPush(w, v.mMax); }
	static void sPush(Words &w, const Plane &v)		{ Float4 f; v.StoreFloat4(&f); sPush(w, Vec4::sLoadFloat4(&f)); }
	static void sPush(Words &w, const Sphere &v)	{ sPush(w, v.GetCenter()); sPush(w, v.GetRadius()); }
	static void sPush(Words &w, const IndexedTriangleNoMaterial &v) { for (uint32 i : v.mIdx) sPush(w, i); }
	static void sPush(Words &w, const IndexedTriangle &v) { sPush(w, static_cast<const IndexedTriangleNoMaterial &>(v)); sPush(w, v.mMaterialIndex); sPush(w, v.mUserData); }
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

/// Without -0, see cNoNegativeZero
static Vec3 sV3(In &i)			{ return i.V3(cNoNegativeZero); }

/// Mostly an ordinary box, sometimes empty, a point, flat or with any corners
static AABox sBox(In &i)
{
	return sRecord(i, [&i]() {
		int kind = i.Int(0, 9);
		Vec3 a = kind == 0? sV3(i) : i.V3(-10, 10), b = kind == 0? sV3(i) : i.V3(-10, 10);
		if (kind == 1)
			return AABox();
		if (kind == 2)
			b = a;
		if (kind == 3)
			b.SetComponent(i.Int(0, 2), 0.0f), a.SetComponent(i.Int(0, 2), 0.0f);
		return kind == 0? AABox(a, b) : AABox::sFromTwoPoints(a, b);
	});
}

static bool sNoZero(Vec3Arg v)	{ return !Vec3::sEquals(v, Vec3::sZero()).TestAnyXYZTrue(); }

static Plane sPlane(In &i)		{ return sRecord(i, [&i]() { Vec3 n = i.Int(0, 3) == 0? i.V3() : i.Dir(); return Plane(n, i.Range(-10, 10)); }); }
static Sphere sSphere(In &i)	{ return sRecord(i, [&i]() { Vec3 c = i.Int(0, 3) == 0? i.V3() : i.V3(-5, 5); return Sphere(c, i.Range(0, 5)); }); }

static VertexList sVertices(In &i) { VertexList l; for (int v = 0; v < 4; ++v) { Float3 f; sV3(i).StoreFloat3(&f); l.push_back(f); } return l; }
static IndexedTriangle sIndexedTriangle(In &i)
{
	return sRecord(i, [&i]() { uint32 a = i.Int(0, 3), b = i.Int(0, 3), c = i.Int(0, 3), m = i.Bits(), u = i.Bits(); return IndexedTriangle(a, b, c, m, u); });
}

static Register sAABox("geom.aabox", {
	{ "construct", [](In &i, Out &o) {
		Vec3 a = sV3(i), b = sV3(i); float r = i.F(); DVec3 c = i.D3(), d = i.D3();
		o(AABox(), AABox::sBiggest(), AABox::sFromTwoPoints(a, b), AABox(a, r), AABox(c, d)); } },
	{ "encapsulate", [](In &i, Out &o) {
		AABox a = sBox(i), b = sBox(i); Vec3 p = sV3(i), t1 = sV3(i), t2 = sV3(i), t3 = sV3(i);
		o(a.Intersect(b)); AABox c = a; c.Encapsulate(p); o(c); c = a; c.Encapsulate(b); o(c); c = a; c.Encapsulate(Triangle(t1, t2, t3)); o(c); } },
	{ "indexed_triangle", [](In &i, Out &o) { AABox a = sBox(i); VertexList v = sVertices(i); IndexedTriangle t = sIndexedTriangle(i); a.Encapsulate(v, t); o(a, AABox::sFromTriangle(v, t)); } },
	{ "properties", [](In &i, Out &o) { AABox a = sBox(i), b = sBox(i); o(a.IsValid(), a.GetCenter(), a.GetExtent(), a.GetSize(), a.GetSurfaceArea(), a.GetVolume(), a == b, a != b); } },
	{ "expand", [](In &i, Out &o) { AABox a = sBox(i), b = a; float l = i.Range(0, 10); Vec3 v = i.V3(); a.EnsureMinimalEdgeLength(l); b.ExpandBy(v); o(a, b); } },
	{ "contains", [](In &i, Out &o) {
		AABox a = sBox(i), b = sBox(i); Vec3 p = i.V3(-10, 10); DVec3 d = i.D3();
		AABox c = a.Intersect(b), e(p, p); e.Encapsulate(a);
		o(a.Contains(p), a.Contains(d), a.Contains(b), a.Contains(c), e.Contains(a), e.Contains(p), a.Overlaps(b), a.Overlaps(c), a.Overlaps(e), AABox().Overlaps(a)); } },
	{ "overlaps_plane", [](In &i, Out &o) { AABox a = sBox(i); Plane p = sPlane(i); o(a.Overlaps(p)); } },
	{ "translate", [](In &i, Out &o) { AABox a = sBox(i), b = a; Vec3 v = i.V3(); DVec3 d = i.D3(); a.Translate(v); b.Translate(d); o(a, b); } },
	{ "transformed", [](In &i, Out &o) {
		AABox a = sBox(i); Mat44 m = i.Transform(100); Vec3 x = i.V3(), y = i.V3(), z = i.V3(), t = sV3(i); DVec3 d = i.D3();
		o(a.Transformed(m), a.Transformed(Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(z, 0), t)), a.Transformed(DMat44(m, d))); } },
	{ "scaled", [](In &i, Out &o) {
		// The minimum of 0 and -0 is different on NEON
		for (size_t n = i.mWords.size();; i.mWords.resize(n))
		{
			AABox a = sBox(i); Vec3 s = i.V3(); AABox b = a.Scaled(s);
			if (cIsReference || (sNoZero(b.mMin) && sNoZero(b.mMax))) { o(b); return; }
		} } },
	{ "support", [](In &i, Out &o) { AABox a = sBox(i); Vec3 d = i.V3(); StaticArray<Vec3, 4> f; a.GetSupportingFace(d, f); o(a.GetSupport(d), f[0], f[1], f[2], f[3]); } },
	{ "closest_point", [](In &i, Out &o) { AABox a = sBox(i); Vec3 p = sV3(i), q = i.V3(-10, 10); o(a.GetClosestPoint(p), a.GetSqDistanceTo(p), a.GetClosestPoint(q), a.GetSqDistanceTo(q)); } },
});

static Register sSphereModule("geom.sphere", {
	{ "support", [](In &i, Out &o) { Sphere a = sSphere(i); Vec3 d = i.V3(); o(a.GetSupport(d)); } },
	{ "overlaps", [](In &i, Out &o) { Sphere a = sSphere(i), b = sSphere(i); AABox c = sBox(i); o(a.Overlaps(b), a.Overlaps(c)); } },
	{ "encapsulate_point", [](In &i, Out &o) { Sphere a = sSphere(i), b = a; Vec3 p = i.V3(), q = i.V3(-8, 8); a.EncapsulatePoint(p); b.EncapsulatePoint(q); o(a, b); } },
});

static Register sTriangle("geom.triangle", {
	{ "centroid", [](In &i, Out &o) { Vec3 a = i.V3(), b = i.V3(), c = i.V3(); o(Triangle(a, b, c).GetCentroid()); } },
	{ "indexed", [](In &i, Out &o) {
		VertexList v = sVertices(i); IndexedTriangle a = sIndexedTriangle(i), b = sIndexedTriangle(i);
		const IndexedTriangleNoMaterial &n = a;
		o(a == b, a.IsEquivalent(b), a.IsOpposite(b), a.IsDegenerate(v), a.GetCentroid(v), a.GetHash(), n.GetHash(), a.GetLowestIndexFirst());
		a.Rotate(); o(a); } },
});

static Register sPlaneModule("geom.plane", {
	{ "construct", [](In &i, Out &o) {
		Vec3 a = i.V3(), b = i.V3(), c = i.V3(); DVec3 d = i.D3(); float f = i.F();
		Plane p(a, f); o(p, p.GetNormal(), p.GetConstant()); p.SetNormal(b); o(p); p.SetConstant(1.0f); o(p);
		o(Plane::sFromPointAndNormal(a, b), Plane::sFromPointAndNormal(d, b), Plane::sFromPointsCCW(a, b, c)); } },
	{ "transform", [](In &i, Out &o) { Plane p = sPlane(i); float f = i.F(); Mat44 m = i.Transform(100); Vec3 s = i.V3(); o(p.Offset(f), p.GetTransformed(m), p.Scaled(s)); } },
	{ "distance", [](In &i, Out &o) { Plane p = sPlane(i); Vec3 v = i.V3(); o(p.SignedDistance(v), p.ProjectPointOnPlane(v)); } },
	{ "intersect", [](In &i, Out &o) {
		Plane a = sPlane(i), b = sPlane(i), c = sPlane(i); Vec3 v = Vec3::sZero(), w = Vec3::sZero();
		bool r = Plane::sIntersectPlanes(a, b, c, v), s = Plane::sIntersectPlanes(a, b, a, w); o(r, v, s, w); } },
});
