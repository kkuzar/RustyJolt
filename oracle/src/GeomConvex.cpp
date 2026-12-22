// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/EPAPenetrationDepth.h>
#include <Jolt/Geometry/Sphere.h>

/// A convex object of a random type
struct Shape
{
	/// Half of the objects have coordinates that are multiples of 0.5: these touch exactly, are parallel, flat or
	/// have no size, and contain 0 and -0
	explicit		Shape(In &i)
	{
		In raw(i.Bits());
		mType = raw.Int(0, 5);
		bool grid = raw.Int(0, 1) == 0;
		auto point = [&]() {
			if (!grid)
				return raw.V3(-1, 1);
			int x = raw.Int(-2, 2), y = raw.Int(-2, 2), z = raw.Int(-2, 2);
			Vec3 v = 0.5f * Vec3(float(x), float(y), float(z));
			return raw.Int(0, 1) == 0? v : -v;
		};
		mRadius = grid? 0.5f * float(raw.Int(0, 3)) : raw.Range(0, 1);
		static constexpr int cNumPoints[] = { 1, 2, 3, 1, 4, 8 };
		for (int p = 0; p < cNumPoints[mType]; ++p)
			mPoints.push_back(point());
		if (mType == 1) // Box
		{
			AABox box = AABox::sFromTwoPoints(mPoints[0], mPoints[1]);
			mPoints[0] = box.mMin;
			mPoints[1] = box.mMax;
		}
		else if (mType == 4) // Flat or a line
			mPoints[3] = mPoints[0] + (mPoints[1] - mPoints[0]) + (mPoints[2] - mPoints[0]);

		sPush(i.mWords, mType);
		sPush(i.mWords, mRadius);
		for (Vec3 p : mPoints)
			sPush(i.mWords, p);
	}

	Vec3			GetSupport(Vec3Arg inDirection) const
	{
		switch (mType)
		{
		case 0:		return Sphere(mPoints[0], mRadius).GetSupport(inDirection);
		case 1:		return AABox(mPoints[0], mPoints[1]).GetSupport(inDirection);
		case 2:		return TriangleConvexSupport(mPoints[0], mPoints[1], mPoints[2]).GetSupport(inDirection);
		case 3:		return PointConvexSupport { mPoints[0] }.GetSupport(inDirection);
		default:	return PolygonConvexSupport(mPoints).GetSupport(inDirection);
		}
	}

	int				mType;
	float			mRadius;
	StaticArray<Vec3, 8> mPoints;
};

/// Object B is transformed, sometimes only over a small distance, a multiple of 0.5 or not at all
static Mat44 sTransform(In &i)
{
	int type = i.Int(0, 3);
	if (type == 0)
		return Mat44::sIdentity();
	Quat q = type == 1? Quat::sIdentity() : i.Rot();
	if (type == 1)
	{
		int x = i.Int(-3, 3), y = i.Int(-3, 3), z = i.Int(-3, 3);
		return Mat44::sTranslation(0.5f * Vec3(float(x), float(y), float(z)));
	}
	float range = type == 2? 1.5f : 1.0e-3f;
	return Mat44::sRotationTranslation(q, i.V3(-range, range));
}

static void sSimplex(Out &o, const GJKClosestPoint &inGJK, bool inPQ)
{
	Vec3 y[4], p[4], q[4];
	uint n;
	inGJK.GetClosestPointsSimplex(y, p, q, n);
	o(n);
	for (uint i = 0; i < n; ++i)
	{
		o(y[i]);
		if (inPQ)
			o(p[i], q[i]);
	}
}

static void sClosestPoints(Out &o, GJKClosestPoint &ioGJK, const Shape &inA, const TransformedConvexObject<Shape> &inB, float inMaxDistSq, Vec3 &ioV)
{
	Vec3 pa, pb;
	float d = ioGJK.GetClosestPoints(inA, inB, 1.0e-4f, inMaxDistSq, ioV, pa, pb);
	o(d, ioV);
	sSimplex(o, ioGJK, true);
	if (d > 0.0f && d < FLT_MAX) // Else the points have no value
		o(pa, pb);
}

static constexpr int cNumCases = 6;

static Register sGJK("geom.gjk", {
	{ "all", [](In &i, Out &o) {
		GJKClosestPoint gjk;
		for (int c = 0; c < cNumCases; ++c)
		{
			Shape a(i), b(i);
			TransformedConvexObject transformed_b(sTransform(i), b);

			Vec3 v = Vec3::sZero();
			o(gjk.Intersects(a, transformed_b, 1.0e-4f, v), v);
			sSimplex(o, gjk, false);

			// The second time from the result of the first
			v = i.Dir();
			sClosestPoints(o, gjk, a, transformed_b, FLT_MAX, v);
			if (v.IsNearZero())
				v = Vec3::sAxisY();
			sClosestPoints(o, gjk, a, transformed_b, 0.25f, v);

			Vec3 origin = i.V3(-2, 2), direction = i.V3(-4, 4);
			float lambda = 1.0f + FLT_EPSILON;
			bool hit = gjk.CastRay(origin, direction, 1.0e-4f, b, lambda);
			o(hit, lambda);
			if (hit)
				sSimplex(o, gjk, false);

			Mat44 start = Mat44::sTranslation(-direction) * transformed_b.mTransform;
			lambda = 1.0f + FLT_EPSILON;
			hit = gjk.CastShape(start, direction, 1.0e-4f, b, a, lambda);
			o(hit, lambda);
		} } },
	// A thin triangle for which the cast needs more than 32000 steps, the same in each record
	{ "cast_ray_many_steps", [](In &i, Out &o) {
		Vec3 origin(-1.25775375e-06f, 0.00167339598f, -147.431183f), direction(0.170620844f, -0.000526364776f, -0.00689226296f);
		Vec3 v1(0.0259514954f, 0.000786291261f, 6.48587894f), v2(0.0107118841f, -0.000195177839f, -185.212021f), v3(-0.00140670012f, 0.0165602546f, -0.0796139091f);
		for (Vec3 v : { origin, direction, v1, v2, v3 })
			sPush(i.mWords, v);
		float lambda = 1.0f;
		bool hit = GJKClosestPoint().CastRay(origin, direction, 1.0e-4f, TriangleConvexSupport(v1, v2, v3), lambda);
		o(hit, lambda);
		} },
});

static Register sEPA("geom.epa", {
	{ "penetration", [](In &i, Out &o) {
		EPAPenetrationDepth epa;
		for (int c = 0; c < cNumCases; ++c)
		{
			Shape a(i), b(i);
			TransformedConvexObject transformed_b(sTransform(i), b);
			float radius_a = 0.1f * float(i.Int(0, 2)), radius_b = 0.05f * float(i.Int(0, 1));
			float tolerance = i.Int(0, 1) == 0? 1.0e-4f : FLT_EPSILON;
			AddConvexRadius add_a(a, radius_a);
			AddConvexRadius add_b(transformed_b, radius_b);

			Vec3 v = i.Dir(), pa, pb;
			EPAPenetrationDepth::EStatus status = epa.GetPenetrationDepthStepGJK(a, radius_a, transformed_b, radius_b, 1.0e-4f, v, pa, pb);
			o(int(status), v);
			if (status == EPAPenetrationDepth::EStatus::Colliding)
				o(pa, pb);
			else if (status == EPAPenetrationDepth::EStatus::Indeterminate)
			{
				bool hit = epa.GetPenetrationDepthStepEPA(add_a, add_b, tolerance, v, pa, pb);
				o(hit, v);
				if (hit)
					o(pa, pb);
			}

			v = Vec3::sAxisX();
			bool hit = epa.GetPenetrationDepth(a, add_a, radius_a, transformed_b, add_b, radius_b, 1.0e-2f, tolerance, v, pa, pb);
			o(hit, v);
			if (hit)
				o(pa, pb);
		} } },
	{ "cast_shape", [](In &i, Out &o) {
		EPAPenetrationDepth epa;
		for (int c = 0; c < cNumCases; ++c)
		{
			Shape a(i), b(i);
			Mat44 start = sTransform(i);
			// Half of the casts start further away
			Vec3 direction = i.V3(-4, 4);
			if (i.Int(0, 1) == 0)
				start.SetTranslation(start.GetTranslation() - direction);
			float radius_a = 0.1f * float(i.Int(0, 2)), radius_b = 0.05f * float(i.Int(0, 1));
			bool deepest = i.Int(0, 3) != 0;

			float lambda = 1.0f + FLT_EPSILON;
			Vec3 pa, pb, normal;
			bool hit = epa.CastShape(start, direction, 1.0e-4f, 1.0e-4f, a, b, radius_a, radius_b, deepest, lambda, pa, pb, normal);
			o(hit);
			if (hit)
				o(lambda, pa, pb, normal);
		} } },
});
