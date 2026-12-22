// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/HashCombine.h>
#include <Jolt/Geometry/ConvexHullBuilder.h>
#include <Jolt/Geometry/ConvexHullBuilder2D.h>
#include <climits>

using Points = Array<Vec3>;

static float sTolerance(In &i)
{
	static const float cTolerance[] = { 1.0e-3f, 1.0e-3f, 0.0f, 0.1f };
	return cTolerance[i.Int(0, 3)];
}

/// A limit of the number of vertices in half of the hulls
static int sLimit(In &i)					{ int limit = i.Int(4, 16); return i.Int(0, 1) == 0? INT_MAX : limit; }

static void sRecord(In &i, const Points &inPoints, int inMaxVertices, float inTolerance)
{
	sPush(i.mWords, inMaxVertices);
	sPush(i.mWords, inTolerance);
	sPush(i.mWords, uint32(inPoints.size()));
	for (Vec3 p : inPoints)
		sPush(i.mWords, p);
}

static void sBuildAndRecord(In &i, Out &o, const Points &inPoints, int inMaxVertices, float inTolerance)
{
	sRecord(i, inPoints, inMaxVertices, inTolerance);

	ConvexHullBuilder builder(inPoints);
	const char *error = "";
	ConvexHullBuilder::EResult result = builder.Initialize(inMaxVertices, inTolerance, error);
	const ConvexHullBuilder::Faces &faces = builder.GetFaces();
	o(int(result), HashString(error));
	if (result != ConvexHullBuilder::EResult::Success && result != ConvexHullBuilder::EResult::MaxVerticesReached)
		return;

	// The faces are stored as FNV-1a hashes, so that the file stays small
	Out indices, planes;
	for (const ConvexHullBuilder::Face *f : faces)
	{
		const ConvexHullBuilder::Edge *e = f->mFirstEdge;
		do
		{
			indices(e->mStartIdx);
			e = e->mNextEdge;
		} while (e != f->mFirstEdge);
		indices(-1);
		planes(f->mNormal, f->mCentroid);
	}
	o(uint32(faces.size()), builder.GetNumVerticesUsed());
	for (const Words &w : { indices.mWords, planes.mWords })
	{
		uint32 hash = 0x811c9dc5;
		for (uint32 v : w)
			hash = (hash ^ v) * 0x01000193;
		o(hash);
	}

	Vec3 center_of_mass;
	float volume;
	builder.GetCenterOfMassAndVolume(center_of_mass, volume);
	o(center_of_mass, volume);

	ConvexHullBuilder::Face *error_face;
	float max_error, coplanar_distance;
	int error_idx;
	builder.DetermineMaxError(error_face, max_error, error_idx, coplanar_distance);
	o(error_face == nullptr? -1 : int(std::find(faces.begin(), faces.end(), error_face) - faces.begin()), max_error, error_idx, coplanar_distance);
}

/// Records the points instead of the numbers from which they were made
static void sBuild(In &i, Out &o, const Points &inPoints, int inMaxVertices, float inTolerance)
{
	i.mWords.clear();
	sBuildAndRecord(i, o, inPoints, inMaxVertices, inTolerance);
}

static Points sSphere(In &i, int inCount)
{
	Points points;
	for (int p = 0; p < inCount; ++p)
		points.push_back(i.Dir());
	return points;
}

static Register sConvexHull("geom.convex_hull", {
	{ "cloud", [](In &i, Out &o) {
		Points points;
		for (int n = i.Int(4, 40); n > 0; --n)
			points.push_back(i.V3(-1, 1));
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
	// One in four points is one of 6 points, so there are duplicates
	{ "sphere", [](In &i, Out &o) { Points points = sSphere(i, i.Int(4, 60)); sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
	// More than 255 faces
	{ "large", [](In &i, Out &o) {
		Points points;
		while (points.size() < 135)
		{
			Vec3 v = i.V3(-1, 1);
			if (v.LengthSq() > 0.1f)
				points.push_back(v.Normalized());
		}
		sBuild(i, o, points, INT_MAX, 0.0f); } },
	{ "limit", [](In &i, Out &o) {
		bool flat = i.Int(0, 3) == 0;
		Points points = sSphere(i, i.Int(4, 40));
		if (flat)
			for (Vec3 &v : points)
				v.SetZ(0);
		int limit = i.Int(0, 20);
		sBuild(i, o, points, limit, 1.0e-3f); } },
	// A rotated box with points on its corners, edges and faces
	{ "box", [](In &i, Out &o) {
		Mat44 m = i.Transform(2.0f);
		Vec3 extent = i.V3(0.01f, 2.0f);
		Points points;
		for (int n = i.Int(8, 40); n > 0; --n)
		{
			Vec3 v;
			for (int c = 0; c < 3; ++c)
				v.SetComponent(c, i.Int(0, 3) == 0? i.Range(-1, 1) : i.Int(0, 1) == 0? -1.0f : 1.0f);
			points.push_back(m * (extent * v));
		}
		int limit = sLimit(i);
		sBuild(i, o, points, limit, sTolerance(i)); } },
	{ "cylinder", [](In &i, Out &o) {
		Mat44 m = i.Transform(2.0f);
		int n = i.Int(3, 24);
		float half_height = i.Int(0, 3) == 0? 1.0e-3f : i.Range(0.01f, 2.0f), top = i.Int(0, 2) == 0? 0.0f : i.Range(0.1f, 1.0f);
		Points points;
		for (int p = 0; p < n; ++p)
		{
			float angle = 2.0f * JPH_PI * float(p) / float(n);
			points.push_back(m * Vec3(Cos(angle), -half_height, Sin(angle)));
			points.push_back(m * Vec3(top * Cos(angle), half_height, top * Sin(angle)));
		}
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
	{ "coplanar", [](In &i, Out &o) {
		static const float cNoise[] = { 0.0f, 1.0e-7f, 1.0e-6f, 5.0e-6f, 1.0e-4f, 2.0e-3f };
		Mat44 m = i.Transform(2.0f);
		float noise = cNoise[i.Int(0, 5)];
		Points points;
		for (int n = i.Int(3, 40); n > 0; --n)
		{
			Vec3 v = i.V3(-1, 1);
			points.push_back(m * (v * Vec3(1, 1, noise)));
		}
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
	// Points of a small grid: duplicates, collinear and coplanar points
	{ "grid", [](In &i, Out &o) {
		int size = i.Int(1, 3);
		Points points;
		for (int n = i.Int(4, 40); n > 0; --n)
		{
			int x = i.Int(0, size), y = i.Int(0, size), z = i.Int(0, size);
			points.push_back(Vec3(float(x), float(y), float(z)));
		}
		int limit = sLimit(i);
		sBuild(i, o, points, limit, sTolerance(i)); } },
	// At most 6 points, on a line or at the same position
	{ "degenerate", [](In &i, Out &o) {
		Vec3 start = i.V3(-1, 1), direction = i.Dir();
		int kind = i.Int(0, 3);
		float noise = kind == 1? 1.0e-3f : kind == 2? 1.0f : 0.0f;
		Points points;
		for (int n = i.Int(0, 6); n > 0; --n)
		{
			float distance = kind == 0? 0.0f : i.Range(-1, 1);
			points.push_back(start + distance * direction + noise * i.Dir());
		}
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
	// Points close to other points and close to lines between other points, as in TestRandomHull
	{ "close", [](In &i, Out &o) {
		Points points;
		for (int n = i.Int(1, 12); n > 0; --n)
		{
			float scale = i.Range(0.1f, 2.0f);
			Vec3 p1 = scale * i.Dir();
			points.push_back(p1);
			float distance2 = i.Range(0, 2.0e-3f);
			points.push_back(p1 + distance2 * i.Dir());
			float fraction = i.Range(0, 1);
			Vec3 p3 = fraction * p1 + (1.0f - fraction) * points[i.Int(0, int(points.size()) - 1)];
			points.push_back(p3);
			float distance4 = i.Range(0, 2.0e-3f);
			points.push_back(p3 + distance4 * i.Dir());
		}
		int limit = sLimit(i);
		sBuild(i, o, points, limit, sTolerance(i)); } },
	// Overflow gives NaN, for which the maximum of NEON is not that of SSE4.1
	{ "scale", [](In &i, Out &o) {
		static const float cScale[] = { 1.0e-42f, 1.0e-30f, 1.0e-10f, 1.0e-4f, 1.0e4f, 1.0e7f, 1.0e9f, 1.0e10f, 1.0e15f, 1.0e19f, 1.0e30f, FLT_MAX };
		float scale = cScale[i.Int(0, cIsReference? 11 : 5)];
		Points points;
		for (int n = i.Int(4, 30); n > 0; --n)
			points.push_back(scale * i.V3(-1, 1));
		if (i.Int(0, 1) == 0)
			points.push_back(i.V3(-1, 1));
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
	// Thin slabs, for which the order of the merges and the tolerances matter. Each record has 4 hulls. About one in 6000
	// such hulls crashes C++, because it uses a deleted edge, so the slabs come from 256 seeds that are known to work.
	{ "slab", [](In &i, Out &o) {
		In random(uint32(i.Int(0, 255)));
		i.mWords.clear();
		for (int kind = 0; kind < 4; ++kind)
		{
			Vec3 axis_x = random.V3(-1, 1), axis_y = random.V3(-1, 1), axis_z = random.V3(-1, 1);
			Points points;
			for (int n = random.Int(20, 70); n > 0; --n)
			{
				Vec3 v = random.V3(-1, 1);
				float x = v.GetX(), y = v.GetY(), z = v.GetZ();
				switch (kind)
				{
				case 0: // A flat paraboloid
					points.push_back(Vec3(x, y, (x * x + y * y) * 1.0e-5f + z * 1.0e-8f));
					break;
				case 1: // Close to coplanar
					points.push_back(Vec3(x, round(y * 2.0f) * 1.0e-6f, z * 1.0e-6f));
					break;
				default: // A skewed thin box with many points on its corners, edges and faces
					for (int c = 0; c < 3; ++c)
						if (abs(v[c]) > 0.3f)
							v.SetComponent(c, Sign(v[c]));
					points.push_back(axis_x * v.GetX() + axis_y * (v.GetY() * 1.0e-3f) + axis_z * (v.GetZ() * 1.0e-4f));
					break;
				}
			}
			int limit = random.Int(4, 15);
			sBuildAndRecord(i, o, points, kind == 3? limit : INT_MAX, 0.0f);
		} } },
	// Two faces touch at an edge and also at a vertex. C++ then keeps a pointer to a deleted edge but does not use it.
	{ "touching", [](In &i, Out &o) {
		Points points {
			Vec3(0.00439999998f, 2.20000002e-05f, 1.29999999e-05f), Vec3(-0.00429999968f, -1.89999992e-05f, -3.60000013e-05f), Vec3(-0.000499999966f, 6.49999929e-05f, -7.89999976e-05f),
			Vec3(0.00779999979f, 2.3999999e-05f, -3.40000006e-05f), Vec3(0.0046000001f, 6.69999936e-05f, -4.6000001e-05f), Vec3(-0.00889999978f, 4.1999996e-05f, -7.40000032e-05f),
			Vec3(-0.00930000003f, 7.10000022e-05f, -9.60000034e-05f), Vec3(0.0074f, -2.30000005e-05f, 4.40000003e-05f), Vec3(0.00889999978f, 5.79999978e-05f, -3.99999999e-06f),
			Vec3(-0.000899999985f, -4.1999996e-05f, -6.09999988e-05f), Vec3(-0.00889999978f, -5.99999985e-05f, 4.99999987e-05f), Vec3(-0.0083999997f, -2.79999986e-05f, 7.49999963e-05f),
			Vec3(-0.00820000004f, -3.99999999e-06f, 6.80000012e-05f), Vec3(-0.00649999967f, 4.29999964e-05f, 5.99999985e-05f), Vec3(-0.00969999935f, -2.79999986e-05f, -8.9000001e-05f),
		};
		sBuild(i, o, points, i.Int(0, 1) == 0? INT_MAX : i.Int(8, 14), 1.0e-5f); } },
	// The result depends on the order of the coplanar list after a point is taken from it
	{ "coplanar_order", [](In &i, Out &o) {
		Points points {
			Vec3(0.5f, -0.5f, 4.8310244e-06f), Vec3(0.5f, -1.0f, 8.86709404e-06f), Vec3(-0.5f, -0.5f, 5.07465347e-06f), Vec3(-1.0f, 1.0f, 5.21815309e-06f),
			Vec3(0.0f, 0.5f, -8.89264174e-06f), Vec3(-1.0f, 0.0f, 7.26217604e-06f), Vec3(-0.5f, -0.5f, -3.85610929e-06f),
		};
		sBuild(i, o, points, INT_MAX, 0.1f); } },
	{ "hull_2d", [](In &i, Out &o) {
		int size = i.Int(0, 3);
		Points points;
		for (int n = i.Int(3, 40); n > 0; --n)
		{
			Vec3 v = i.V3(-1, 1);
			points.push_back(size == 0? Vec3(v.GetX(), v.GetY(), 0) : Vec3(round(v.GetX() * float(size)), round(v.GetY() * float(size)), 0));
		}
		int limit = i.Int(0, 3) == 0? i.Int(0, 10) : INT_MAX;
		float tolerance = sTolerance(i);
		i.mWords.clear();
		sRecord(i, points, limit, tolerance);
		Array<int> edges;
		ConvexHullBuilder2D builder(points);
		o(int(builder.Initialize(0, 1, 2, limit, tolerance, edges)));
		for (int e : edges)
			o(e); } },
});
