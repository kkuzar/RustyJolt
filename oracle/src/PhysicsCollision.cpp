// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyPair.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/SubShapeIDPair.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

/// Often equal, sometimes at the limits
static BodyID sBodyID(In &i)
{
	int kind = i.Int(0, 7);
	if (kind == 0)
		return BodyID();
	uint32 index = kind == 1? i.Bits() & BodyID::cMaxBodyIndex : uint32(i.Int(0, 1));
	return BodyID(index, uint8(kind == 2? i.Int(0, 255) : 0));
}

static SubShapeID sSubShapeID(In &i)
{
	SubShapeID id;
	id.SetValue(i.Int(0, 3) == 0? i.Bits() : uint32(i.Int(0, 1)));
	return id;
}

static void sBodyIDs(In &i, Out &o)
{
	BodyID a = sBodyID(i), b = sBodyID(i), c = sBodyID(i), d = sBodyID(i);
	o(a.GetIndex(), uint32(a.GetSequenceNumber()), a.GetIndexAndSequenceNumber(), a.IsInvalid(), a == b, a < b, a > b, Hash<BodyID>()(a));
	BodyPair p(a, b), q(c, d);
	o(p == q, p < q, q < p, p.GetHash(), Hash<BodyPair>()(q));
}

static void sSubShapeIDs(In &i, Out &o)
{
	SubShapeIDCreator creator;
	uint bits[8];
	for (uint &b : bits)
	{
		// C++ cannot push 0 bits after 32 bits
		uint left = SubShapeID::MaxBits - creator.GetNumBitsWritten();
		b = left == 0? 0 : uint(i.Int(0, i.Int(0, 3) == 0? int(left) : min(int(left), 7)));
		uint32 value = uint32(i.Bits() & ((uint64(1) << b) - 1));
		if (left != 0)
			creator = creator.PushID(value, b);
		o(creator.GetID().GetValue(), creator.GetNumBitsWritten());
	}
	SubShapeID id = creator.GetID();
	for (uint b : bits)
	{
		SubShapeID remainder;
		o(id.PopID(b, remainder), remainder.GetValue(), remainder.IsEmpty());
		id = remainder;
	}
}

static void sSubShapeIDPairs(In &i, Out &o)
{
	auto draw = [&i]() {
		BodyID b1 = sBodyID(i);
		SubShapeID s1 = sSubShapeID(i);
		BodyID b2 = sBodyID(i);
		SubShapeID s2 = sSubShapeID(i);
		return SubShapeIDPair(b1, s1, b2, s2);
	};
	SubShapeIDPair a = draw(), b = draw();
	o(a == b, a < b, b < a, a.GetHash(), Hash<SubShapeIDPair>()(b));
}

static void sHit(Out &o, const BroadPhaseCastResult &inHit)	{ o(inHit.mBodyID.GetIndex()); }
static void sHit(Out &o, const CollideShapeResult &inHit)	{ o(inHit.mBodyID2.GetIndex()); }

/// Gives the same hits to all collectors. The index of the body of a hit is its number, to see the order of equal hits.
template <class Result, class Traits, class MakeHit>
static void sCollectors(In &i, Out &o, const MakeHit &inMakeHit)
{
	using Collector = CollisionCollector<Result, Traits>;
	AllHitCollisionCollector<Collector> all;
	ClosestHitCollisionCollector<Collector> closest;
	ClosestHitPerBodyCollisionCollector<Collector> per_body;
	AnyHitCollisionCollector<Collector> any;
	Collector *collectors[] = { &all, &closest, &per_body, &any };

	auto state = [&]() {
		for (const Collector *c : collectors)
			o(c->GetEarlyOutFraction(), c->GetPositiveEarlyOutFraction(), c->ShouldEarlyOut());
	};

	uint32 number = 0;
	for (int bodies = i.Int(0, 6); bodies > 0; --bodies)
	{
		for (Collector *c : collectors)
			c->OnBody(Body::sFixedToWorld);
		for (int hits = i.Int(0, 16); hits > 0; --hits)
		{
			int v = i.Int(-1, 5);
			Result hit = inMakeHit(v == 5? -0.0f : 0.25f * float(v), number++);
			for (Collector *c : collectors)
				if (!c->ShouldEarlyOut())
					c->AddHit(hit);
		}
		state();
		for (Collector *c : collectors)
			c->OnBodyEnd();
	}
	state();

	o(all.HadHit(), closest.HadHit(), per_body.HadHit(), any.HadHit());
	if (closest.HadHit())
		sHit(o, closest.mHit);
	if (any.HadHit())
		sHit(o, any.mHit);
	for (const Result &hit : per_body.mHits)
		sHit(o, hit);
	all.Sort();
	per_body.Sort();
	for (const Result &hit : all.mHits)
		sHit(o, hit);
	for (const Result &hit : per_body.mHits)
		sHit(o, hit);

	for (Collector *c : collectors)
		c->Reset();
	state();
	o(all.HadHit(), closest.HadHit(), per_body.HadHit(), any.HadHit());
}

static BroadPhaseCastResult sCastHit(float inFraction, uint32 inNumber)
{
	BroadPhaseCastResult hit;
	hit.mFraction = inFraction;
	hit.mBodyID = BodyID(inNumber);
	return hit;
}

static CollideShapeResult sCollideHit(float inFraction, uint32 inNumber)
{
	return CollideShapeResult(Vec3::sZero(), Vec3::sZero(), Vec3::sZero(), -inFraction, SubShapeID(), SubShapeID(), BodyID(inNumber));
}

template <class Ray>
static void sRay(Out &o, const Ray &inRay)
{
	o(inRay.mOrigin, inRay.mDirection);
}

static void sRays(In &i, Out &o)
{
	Mat44 transform = i.Transform(100.0f);
	Vec3 origin = i.V3(), direction = i.V3(), translation = i.V3();
	float fraction = i.F();
	RayCast ray(origin, direction);
	sRay(o, ray.Transformed(transform));
	sRay(o, ray.Translated(translation));
	o(ray.GetPointOnRay(fraction));

	RVec3 r_origin(i.D3()), r_translation(i.D3());
	RRayCast r_ray(r_origin, direction);
	sRay(o, r_ray.Transformed(RMat44(transform)));
	sRay(o, r_ray.Translated(r_translation));
	o(r_ray.GetPointOnRay(fraction));
	sRay(o, RayCast(r_ray));
	sRay(o, RRayCast(ray));
}

static void sResult(Out &o, const CollideShapeResult &inR)
{
	o(inR.mContactPointOn1, inR.mContactPointOn2, inR.mPenetrationAxis, inR.mPenetrationDepth, inR.mSubShapeID1.GetValue(), inR.mSubShapeID2.GetValue(), inR.mBodyID2.GetIndexAndSequenceNumber());
	for (const CollideShapeResult::Face *face : { &inR.mShape1Face, &inR.mShape2Face })
	{
		o(uint32(face->size()));
		for (Vec3 v : *face)
			o(v);
	}
}

static void sFaces(In &i, CollideShapeResult &ioResult)
{
	for (CollideShapeResult::Face *face : { &ioResult.mShape1Face, &ioResult.mShape2Face })
		for (int n = i.Int(0, 3); n > 0; --n)
			face->push_back(i.V3());
}

static void sCollideShapeResult(In &i, Out &o)
{
	Vec3 p1 = i.V3(), p2 = i.V3(), axis = i.V3();
	float depth = i.F();
	SubShapeID s1 = sSubShapeID(i), s2 = sSubShapeID(i);
	CollideShapeResult result(p1, p2, axis, depth, s1, s2, sBodyID(i));
	sFaces(i, result);
	o(result.GetEarlyOutFraction());
	sResult(o, result.Reversed());
}

static void sShapeCastResult(In &i, Out &o)
{
	float fraction = i.F();
	Vec3 p1 = i.V3(), p2 = i.V3(), axis = i.V3(), direction = i.V3();
	bool back = i.Int(0, 1) != 0;
	SubShapeID s1 = sSubShapeID(i), s2 = sSubShapeID(i);
	ShapeCastResult result(fraction, p1, p2, axis, back, s1, s2, sBodyID(i));
	sFaces(i, result);
	ShapeCastResult reversed = result.Reversed(direction);
	o(result.GetEarlyOutFraction(), reversed.GetEarlyOutFraction(), reversed.mFraction, reversed.mIsBackFaceHit);
	sResult(o, result);
	sResult(o, reversed);
}

static void sDefaults(In &, Out &o)
{
	RayCastSettings ray;
	CollideShapeSettings collide;
	ShapeCastSettings cast;
	o(int(ray.mBackFaceModeTriangles), int(ray.mBackFaceModeConvex), ray.mTreatConvexAsSolid);
	for (const CollideSettingsBase *base : { static_cast<const CollideSettingsBase *>(&collide), static_cast<const CollideSettingsBase *>(&cast) })
		o(int(base->mActiveEdgeMode), int(base->mCollectFacesMode), base->mCollisionTolerance, base->mPenetrationTolerance, base->mActiveEdgeMovementDirection);
	o(collide.mMaxSeparationDistance, int(collide.mBackFaceMode), collide.mInternalEdgeRemovalVertexToleranceSq);
	o(cast.mExtraConvexRadius, int(cast.mBackFaceModeTriangles), int(cast.mBackFaceModeConvex), cast.mUseShrunkenShapeAndConvexRadius, cast.mReturnDeepestPoint);
	o(BroadPhaseCastResult().mFraction, RayCastResult().mFraction, RayCastResult().mBodyID.IsInvalid(), RayCastResult().mSubShapeID2.IsEmpty(), CollidePointResult().GetEarlyOutFraction());
}

static Register sCollision("physics.collision", {
	{ "body_ids", sBodyIDs },
	{ "sub_shape_ids", sSubShapeIDs },
	{ "sub_shape_id_pairs", sSubShapeIDPairs },
	{ "cast_ray_collectors", [](In &i, Out &o) { sCollectors<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>(i, o, sCastHit); } },
	{ "cast_shape_collectors", [](In &i, Out &o) { sCollectors<BroadPhaseCastResult, CollisionCollectorTraitsCastShape>(i, o, sCastHit); } },
	{ "collide_shape_collectors", [](In &i, Out &o) { sCollectors<CollideShapeResult, CollisionCollectorTraitsCollideShape>(i, o, sCollideHit); } },
	{ "rays", sRays },
	{ "collide_shape_result", sCollideShapeResult },
	{ "shape_cast_result", sShapeCastResult },
	{ "defaults", sDefaults },
});
