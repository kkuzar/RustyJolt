// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StaticArray.h>
#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/AABox4.h>
#include <Jolt/Geometry/ClipPoly.h>
#include <Jolt/Geometry/Ellipse.h>
#include <Jolt/Geometry/Indexify.h>
#include <Jolt/Geometry/MortonCode.h>
#include <Jolt/Geometry/OrientedBox.h>
#include <Jolt/Geometry/RayAABox.h>
#include <Jolt/Geometry/RayCapsule.h>
#include <Jolt/Geometry/RayTriangle.h>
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
	static void sPush(Words &w, const OrientedBox &v) { sPush(w, v.mOrientation); sPush(w, v.mHalfExtents); }
	static void sPush(Words &w, const Array<Vec3> &v) { sPush(w, uint32(v.size())); for (Vec3 p : v) sPush(w, p); }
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

/// The minimum of 0 and -0 is different on NEON. There this calls inFunction until no result is 0 or -0.
template <class F>
static void sWithoutZeros(In &i, Out &o, const F &inFunction)
{
	size_t n = i.mWords.size();
	auto is_zero = [](uint32 inWord) { return (inWord << 1) == 0; };
	do
	{
		i.mWords.resize(n);
		o.mWords.clear();
		inFunction(i, o);
	} while (!cIsReference && std::any_of(o.mWords.begin(), o.mWords.end(), is_zero));
}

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
	{ "real", [](In &i, Out &o) { AABox a = sBox(i), b = a; Quat q = i.Rot(); RVec3 t(i.D3()); Vec3 n = i.V3(); b.Translate(t); o(b, a.Transformed(RMat44::sRotationTranslation(q, t)), Plane::sFromPointAndNormal(t, n)); } },
	{ "overlaps_plane", [](In &i, Out &o) { AABox a = sBox(i); Plane p = sPlane(i); o(a.Overlaps(p)); } },
	{ "translate", [](In &i, Out &o) { AABox a = sBox(i), b = a; Vec3 v = i.V3(); DVec3 d = i.D3(); a.Translate(v); b.Translate(d); o(a, b); } },
	{ "transformed", [](In &i, Out &o) {
		AABox a = sBox(i); Mat44 m = i.Transform(100); Vec3 x = i.V3(), y = i.V3(), z = i.V3(), t = sV3(i); DVec3 d = i.D3();
		o(a.Transformed(m), a.Transformed(Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(z, 0), t)), a.Transformed(DMat44(m, d))); } },
	{ "scaled", [](In &i, Out &o) {
		sWithoutZeros(i, o, [](In &i, Out &o) { AABox a = sBox(i); Vec3 s = i.V3(); o(a.Scaled(s)); }); } },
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

/// 4 boxes as X, Y and Z of min and then of max
struct Boxes
{
	explicit	Boxes(In &i)
	{
		for (int b = 0; b < 4; ++b)
		{
			AABox box = sBox(i);
			for (int c = 0; c < 3; ++c)
				v[c][b] = box.mMin[c], v[c + 3][b] = box.mMax[c];
		}
	}

	Vec4		operator [] (int c) const		{ return Vec4(v[c][0], v[c][1], v[c][2], v[c][3]); }

	float		v[6][4];
};
#define BOXES b[0], b[1], b[2], b[3], b[4], b[5]

static OrientedBox sOrientedBox(In &i)
{
	return sRecord(i, [&i]() { Mat44 m = i.Transform(10); Vec3 e = i.V3(0, 8); return OrientedBox(m, e); });
}

static Register sAABox4("geom.aabox4", {
	{ "vs_box", [](In &i, Out &o) { AABox a = sBox(i); Boxes b(i); o(AABox4VsBox(a, BOXES)); } },
	{ "scale", [](In &i, Out &o) { sWithoutZeros(i, o, [](In &i, Out &o) { Vec3 s = i.V3(); Boxes b(i); Vec4 r[6]; AABox4Scale(s, BOXES, r[0], r[1], r[2], r[3], r[4], r[5]); o(r[0], r[1], r[2], r[3], r[4], r[5]); }); } },
	{ "enlarge", [](In &i, Out &o) { Vec3 e = i.V3(); Boxes b(i); Vec4 r[6]; for (int c = 0; c < 6; ++c) r[c] = b[c]; AABox4EnlargeWithExtent(e, r[0], r[1], r[2], r[3], r[4], r[5]); o(r[0], r[1], r[2], r[3], r[4], r[5]); } },
	{ "vs_point", [](In &i, Out &o) { Vec3 p = i.V3(-10, 10), q = i.V3(); Boxes b(i); o(AABox4VsPoint(p, BOXES), AABox4VsPoint(q, BOXES)); } },
	{ "vs_oriented_box", [](In &i, Out &o) { OrientedBox a = sOrientedBox(i); float e = i.Range(0, 0.1f); Boxes b(i); o(AABox4VsBox(a, BOXES), AABox4VsBox(a, BOXES, e)); } },
	{ "vs_sphere", [](In &i, Out &o) { Vec3 p = i.V3(-15, 15), q = sV3(i); float r = i.Range(0, 100); Boxes b(i); o(AABox4DistanceSqToPoint(p, BOXES), AABox4DistanceSqToPoint(q, BOXES), AABox4VsSphere(p, r, BOXES), AABox4VsSphere(q, r, BOXES)); } },
});

static Register sOrientedBoxModule("geom.oriented_box", {
	{ "construct", [](In &i, Out &o) { Mat44 m = i.Transform(100); AABox a = sBox(i); o(OrientedBox(m, a)); } },
	{ "overlaps", [](In &i, Out &o) {
		OrientedBox a = sOrientedBox(i), b = sOrientedBox(i); AABox c = sBox(i); float e = i.Range(0, 0.1f);
		OrientedBox d(b.mOrientation, 0.2f * b.mHalfExtents), f(Mat44::sTranslation(b.mOrientation.GetTranslation()), a.mHalfExtents);
		o(a.Overlaps(b), a.Overlaps(b, e), a.Overlaps(d), f.Overlaps(a), a.Overlaps(c), a.Overlaps(c, e), d.Overlaps(c)); } },
});

/// Any direction, a unit vector or a ray along an axis
static Vec3 sDirection(In &i)	{ return sRecord(i, [&i]() { return i.Int(0, 1) == 0? i.V3() : i.Dir(); }); }

/// An origin, mostly near the boxes
static Vec3 sOrigin(In &i)		{ return sRecord(i, [&i]() { return i.Int(0, 3) == 0? i.V3() : i.V3(-12, 12); }); }

static Register sRay("geom.ray", {
	{ "inv_direction", [](In &i, Out &o) { RayInvDirection r(i.V3()); o(r.mInvDirection, r.mIsParallel.GetX(), r.mIsParallel.GetY(), r.mIsParallel.GetZ()); } },
	{ "aabox", [](In &i, Out &o) { sWithoutZeros(i, o, [](In &i, Out &o) {
		Vec3 p = sOrigin(i), d = sDirection(i); AABox b = sBox(i); RayInvDirection r(d); float l, h; RayAABox(p, r, b.mMin, b.mMax, l, h); o(RayAABox(p, r, b.mMin, b.mMax), l, h); }); } },
	{ "aabox_hits", [](In &i, Out &o) {
		Vec3 p = sOrigin(i), d = sDirection(i); AABox b = sBox(i); float c = i.Range(-1, 20);
		o(RayAABoxHits(p, RayInvDirection(d), b.mMin, b.mMax, c), RayAABoxHits(p, RayInvDirection(d), b.mMin, b.mMax, FLT_MAX), RayAABoxHits(p, d, b.mMin, b.mMax)); } },
	{ "aabox4", [](In &i, Out &o) { sWithoutZeros(i, o, [](In &i, Out &o) { Vec3 p = sOrigin(i), d = sDirection(i); Boxes b(i); o(RayAABox4(p, RayInvDirection(d), BOXES)); }); } },
	{ "triangle", [](In &i, Out &o) {
		// The second ray goes to a point near the triangle
		Vec3 p = sOrigin(i), d = i.V3(), a = i.V3(-5, 5), b = i.V3(-5, 5), c = i.V3(-5, 5), w = i.V3(-0.2f, 1), x = i.V3(), y = i.V3(), z = i.V3();
		Vec3 e = a + w.GetX() * (b - a) + w.GetY() * (c - a) - p;
		o(RayTriangle(p, d, a, b, c), RayTriangle(p, e, a, b, c), RayTriangle(p, e, a, c, b), RayTriangle(p, d, x, y, z), RayTriangle(p, a - p, a, b, c)); } },
	{ "triangle4", [](In &i, Out &o) {
		// The result depends on the sign bit of the determinant, which the CPU chooses for NaN: then draw again
		auto nan_det = [](Vec3Arg inDirection, const Vec4 *inV) {
			Vec4 a[3], b[3], n[3], x[3] = { inDirection.SplatX(), inDirection.SplatY(), inDirection.SplatZ() };
			for (int c = 0; c < 3; ++c) a[c] = inV[c + 3] - inV[c], b[c] = inV[c + 6] - inV[c];
			for (int c = 0; c < 3; ++c) { int j = (c + 1) % 3, k = (c + 2) % 3; n[c] = Vec4::sDifferenceOfProducts(x[j], b[k], x[k], b[j]); }
			return (a[0] * n[0] + a[1] * n[1] + a[2] * n[2]).IsNaN();
		};
		Vec3 p, d, e; Vec4 v[9], w[9];
		size_t n = i.mWords.size();
		do
		{
			i.mWords.resize(n);
			p = sOrigin(i); d = i.V3();
			for (Vec4 &c : v) c = i.V4(-5, 5);
			for (Vec4 &c : w) c = i.V4();
			e = (1.0f / 3.0f) * Vec3((v[0] + v[3] + v[6]).GetX(), (v[1] + v[4] + v[7]).GetX(), (v[2] + v[5] + v[8]).GetX()) - p;
		} while (nan_det(d, v) || nan_det(e, v) || nan_det(d, w));
		o(RayTriangle4(p, d, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]), RayTriangle4(p, e, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]), RayTriangle4(p, d, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8])); } },
	{ "sphere", [](In &i, Out &o) {
		Vec3 p = sOrigin(i), d = sDirection(i), c = sOrigin(i); float r = i.Range(0, 5);
		for (Vec3 dir : { d, c - p, p - c, Vec3::sZero() })
		{
			float l = 0, h = 0;
			int n = RaySphere(p, dir, c, r, l, h);
			o(RaySphere(p, dir, c, r), n, l, h);
		} } },
	{ "cylinder", [](In &i, Out &o) {
		Vec3 p = sOrigin(i), d = sDirection(i), c = i.V3(-3, 3); float h = i.Range(0, 5), r = i.Range(0, 5);
		for (Vec3 dir : { d, c - p, Vec3(0, -p.GetY(), 0) })
			for (Vec3 org : { p, 0.2f * p })
				o(RayCylinder(org, dir, r), RayCylinder(org, dir, h, r), RayCapsule(org, dir, h, r)); } },
});

using Polygon = StaticArray<Vec3, 128>;

/// Any points, or a convex polygon with integer or with other coordinates
static Polygon sPolygon(In &i)
{
	Array<Vec3> points = sRecord(i, [&i]() {
		static const float cHexagon[][2] = { { 2, 0 }, { 1, -2 }, { -1, -2 }, { -2, 0 }, { -1, 2 }, { 1, 2 } };
		int kind = i.Int(0, 3), n = i.Int(3, 6), ox = i.Int(-2, 2), oz = i.Int(-2, 2);
		Mat44 m = kind == 3? i.Transform(1) : Mat44::sIdentity();
		Array<Vec3> p;
		for (int v = 0; v < n; ++v)
			p.push_back(kind == 0? i.V3(-3, 3) : m * Vec3(cHexagon[v][0] + float(ox), 0, cHexagon[v][1] + float(oz)));
		return p;
	});
	Polygon p;
	for (Vec3 v : points)
		p.push_back(v);
	return p;
}

static void sResult(Out &o, const Polygon &inPolygon) { o(uint32(inPolygon.size())); for (Vec3 v : inPolygon) o(v); }

/// Mostly along the normal of the polygons
static Vec3 sProjection(In &i)	{ return sRecord(i, [&i]() { int kind = i.Int(0, 3); return kind == 0? i.Dir() : kind == 1? i.V3(-1, 1) : Vec3(0, kind == 2? 1.0f : -2.0f, 0); }); }

static Register sClipPoly("geom.clip_poly", {
	{ "vs_plane", [](In &i, Out &o) { Polygon p = sPolygon(i), r; Vec3 a = i.V3(-1, 1), n = i.V3(); ClipPolyVsPlane(p, a, n, r); sResult(o, r); r.clear(); ClipPolyVsPlane(p, Vec3::sZero(), n, r); sResult(o, r); } },
	{ "vs_poly", [](In &i, Out &o) { Polygon p = sPolygon(i), q = sPolygon(i), r; Vec3 d = sProjection(i); ClipPolyVsPoly(p, q, d, r); sResult(o, r); ClipPolyVsPoly(p, q, -d, r); sResult(o, r); } },
	{ "vs_edge", [](In &i, Out &o) { Polygon p = sPolygon(i), r; Vec3 a = i.V3(-3, 3), b = i.V3(-3, 3), d = sProjection(i); ClipPolyVsEdge(p, a, b, d, r); sResult(o, r); r.clear(); ClipPolyVsEdge(p, Vec3(-3, 1, 0), Vec3(1, 1, 0), d, r); sResult(o, r); } },
	{ "vs_aabox", [](In &i, Out &o) { Polygon p = sPolygon(i), r; AABox a = sBox(i), b(Vec3(-1, -1, -2), Vec3(1, 0.5f, 1)); ClipPolyVsAABox(p, a, r); sResult(o, r); ClipPolyVsAABox(p, b, r); sResult(o, r); } },
});

/// Triangles whose vertices are often almost equal. The Rust test makes the same ones.
static TriangleList sTriangles(std::mt19937 &ioRandom, uint32 inCount, int inKind)
{
	static const float cGrid[] = { 0.25f, 2.0e-4f, 1.0e-3f, 0.0f };
	static const float cJitter[] = { 0.0f, 1.0e-5f, 1.0e-4f };
	float grid = cGrid[inKind % 4], jitter = cJitter[inKind / 4];
	TriangleList triangles;
	for (uint32 t = 0; t < inCount; ++t)
	{
		Triangle triangle;
		for (Float3 &v : triangle.mV)
			for (float *c : { &v.x, &v.y, &v.z })
			{
				uint32 r = ioRandom();
				*c = float(r % 6) * grid + float((r >> 8) % 16) * jitter;
			}
		triangle.mMaterialIndex = t;
		triangle.mUserData = ioRandom();
		triangles.push_back(triangle);
	}
	return triangles;
}

static Register sMisc("geom.misc", {
	{ "ellipse", [](In &i, Out &o) {
		float a = i.Range(0.1f, 4), b = i.Range(0.1f, 4); Float2 p(i.F(), 0), q(i.Range(-9, 9), 0); p.y = i.F(); q.y = i.Range(-9, 9);
		Ellipse e(a, b);
		for (Float2 f : { p, q }) { Float2 c = e.GetClosestPoint(f), n = e.GetNormal(f); o(e.IsInside(f), c.x, c.y, n.x, n.y); } } },
	{ "expand_bits", [](In &i, Out &o) { float v = i.Range(0, 1); o(MortonCode::sExpandBits(v), MortonCode::sExpandBits(0.0f), MortonCode::sExpandBits(1.0f)); } },
	{ "morton_code", [](In &i, Out &o) { Vec3 a = i.V3(-9, 0), b = i.V3(1, 9), p = AABox(a, b).GetClosestPoint(i.V3(-10, 10)); sPush(i.mWords, p); o(MortonCode::sGetMortonCode(p, AABox(a, b)), MortonCode::sGetMortonCode(a, AABox(a, b)), MortonCode::sGetMortonCode(b, AABox(a, b))); } },
	{ "indexify", [](In &i, Out &o) {
		std::mt19937 random(i.Bits());
		int kind = i.Int(0, 11);
		for (uint32 count : { 0, 1, 2, 3, 10, 30, 100 })
			for (float distance : { 1.0e-4f, 0.0f, 2.0e-4f })
			{
				TriangleList triangles = sTriangles(random, count, kind), back;
				VertexList vertices;
				IndexedTriangleList indexed;
				Indexify(triangles, vertices, indexed, distance);
				Deindexify(vertices, indexed, back);
				uint64 hash = 0;
				for (const Float3 &v : vertices)
					for (int c = 0; c < 3; ++c)
						HashCombine(hash, BitCast<uint32>(v[c]));
				for (const IndexedTriangle &t : indexed)
					HashCombine(hash, t.GetHash());
				for (const Triangle &t : back)
				{
					for (const Float3 &v : t.mV)
						HashCombine(hash, BitCast<uint32>(v.y));
					HashCombine(hash, t.mUserData + t.mMaterialIndex);
				}
				o(uint32(vertices.size()), uint32(indexed.size()), hash);
			} } },
});
