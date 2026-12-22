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

/// Records the points instead of the numbers from which they were made
static void sRecord(In &i, const Points &inPoints, int inMaxVertices, float inTolerance)
{
	i.mWords.clear();
	sPush(i.mWords, inMaxVertices);
	sPush(i.mWords, inTolerance);
	sPush(i.mWords, uint32(inPoints.size()));
	for (Vec3 p : inPoints)
		sPush(i.mWords, p);
}

static void sBuild(In &i, Out &o, const Points &inPoints, int inMaxVertices, float inTolerance)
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
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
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
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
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
		sBuild(i, o, points, INT_MAX, sTolerance(i)); } },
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
		sRecord(i, points, limit, tolerance);
		Array<int> edges;
		ConvexHullBuilder2D builder(points);
		o(int(builder.Initialize(0, 1, 2, limit, tolerance, edges)));
		for (int e : edges)
			o(e); } },
});
