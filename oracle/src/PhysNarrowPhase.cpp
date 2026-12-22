// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace {

class Layers : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer & 1)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

/// mt19937 with ranges that do not depend on the standard library
struct Random
{
	explicit	Random(uint32 inSeed)											: mBits(inSeed) { }

	uint32		operator () ()													{ return uint32(mBits()); }
	float		Range(float inMin, float inMax)									{ return inMin + (inMax - inMin) * (float(mBits() >> 8) * 0x1p-24f); }
	Vec3		Range3(float inMin, float inMax)								{ float x = Range(inMin, inMax), y = Range(inMin, inMax), z = Range(inMin, inMax); return Vec3(x, y, z); }
	Quat		Rotation()														{ Vec3 v = Range3(-1, 1); return Quat(v.GetX(), v.GetY(), v.GetZ(), 1.0f).Normalized(); }

	/// The list of shapes. Add new ones at the end, also in narrow_phase.rs.
	RefConst<Shape> NewShape()
	{
		switch ((*this)() % 2)
		{
		case 0:		return new SphereShape(Range(0.4f, 1.2f));
		default:	return new BoxShape(Range3(0.3f, 1.5f));
		}
	}

	std::mt19937 mBits;
};

/// All filters in one, with a log of the calls. A number selects what does not collide.
class Filter : public BroadPhaseLayerFilter, public ObjectLayerFilter, public BodyFilter, public ShapeFilter
{
public:
				Filter(Out &o, uint32 inExcluded)								: mOut(o), mExcluded(inExcluded) { }

	bool		ShouldCollide(BroadPhaseLayer inLayer) const override			{ return uint32(BroadPhaseLayer::Type(inLayer)) != mExcluded % 8; }
	bool		ShouldCollide(ObjectLayer inLayer) const override				{ return uint32(inLayer) != (mExcluded >> 3) % 8; }
	bool		ShouldCollide(const BodyID &inID) const override				{ mOut(1U, inID.GetIndex()); return inID.GetIndex() % 8 != (mExcluded >> 6) % 16; }
	bool		ShouldCollideLocked(const Body &inBody) const override			{ mOut(2U, inBody.GetID().GetIndex()); return inBody.GetID().GetIndex() % 8 != (mExcluded >> 10) % 16; }
	bool		ShouldCollide(const Shape *inShape2, const SubShapeID &inID2) const override
	{
		mOut(3U, uint32(inShape2->GetSubType()), inID2.GetValue(), mBodyID2.GetIndex());
		return mBodyID2.GetIndex() % 8 != (mExcluded >> 14) % 16;
	}
	bool		ShouldCollide(const Shape *inShape1, const SubShapeID &inID1, const Shape *inShape2, const SubShapeID &inID2) const override
	{
		mOut(4U, uint32(inShape1->GetSubType()), inID1.GetValue());
		return ShouldCollide(inShape2, inID2);
	}

	Out &		mOut;
	uint32		mExcluded;
};

void sPut(Out &o, const CollideShapeResult &inR)
{
	o(inR.mContactPointOn1, inR.mContactPointOn2, inR.mPenetrationAxis, inR.mPenetrationDepth, inR.mSubShapeID1.GetValue(), inR.mSubShapeID2.GetValue(), inR.mBodyID2.GetIndexAndSequenceNumber());
	for (const CollideShapeResult::Face *face : { &inR.mShape1Face, &inR.mShape2Face })
	{
		o(uint32(face->size()));
		for (Vec3 v : *face)
			o(v);
	}
}

/// Writes all calls. The mode is: 0 all hits, 1 the closest hit, 2 any hit, 3 the closest hit of each body
template <class Base>
class Log : public Base
{
public:
				Log(Out &o, uint32 inMode)										: mOut(o), mMode(inMode) { }

	void		OnBody(const Body &inBody) override								{ mOut(5U, inBody.GetID().GetIndex()); mFraction = this->GetEarlyOutFraction(); }
	void		OnBodyEnd() override											{ mOut(6U); if (mMode == 3) this->ResetEarlyOutFraction(mFraction); }

	void		AddHit(const typename Base::ResultType &inHit) override
	{
		mOut(7U, this->GetContext()->mBodyID.GetIndex());
		float fraction = 0.0f;
		using R = typename Base::ResultType;
		if constexpr (std::is_same_v<R, RayCastResult>)
		{
			mOut(inHit.mBodyID.GetIndex(), inHit.mFraction, inHit.mSubShapeID2.GetValue());
			fraction = inHit.GetEarlyOutFraction();
		}
		else if constexpr (std::is_same_v<R, CollidePointResult>)
			mOut(inHit.mBodyID.GetIndex(), inHit.mSubShapeID2.GetValue());
		else if constexpr (std::is_same_v<R, TransformedShape>)
			mOut(inHit.mShapePositionCOM, inHit.mShapeRotation, inHit.GetShapeScale(), inHit.mBodyID.GetIndex(), inHit.mSubShapeIDCreator.GetID().GetValue(), uint32(inHit.mShape->GetSubType()));
		else
		{
			if constexpr (std::is_same_v<R, ShapeCastResult>)
				mOut(inHit.mFraction, inHit.mIsBackFaceHit);
			sPut(mOut, inHit);
			fraction = inHit.GetEarlyOutFraction();
		}
		if (mMode == 2)
			this->ForceEarlyOut();
		else if (mMode != 0)
			this->ResetEarlyOutFraction(min(this->GetEarlyOutFraction(), fraction));
	}

	Out &		mOut;
	uint32		mMode;
	float		mFraction = 0;
};

/// 24 bodies that overlap, and the arguments of the queries
struct World
{
				World(In &i, Out &o)											: mRandom(i.Bits()), mFilter(o, mRandom()), mOut(o)
	{
		mSystem.Init(32, 0, 64, 64, mLayers, mObjectVsBroadPhase, mObjectVsObject);
		BodyInterface &bodies = mSystem.GetBodyInterface();
		uint32 r = mRandom();
		if (r % 4 == 0)
			mBase = RVec3(1000, 0, -1000);
		for (int b = 0; b < 24; ++b)
		{
			uint32 s = mRandom();
			RefConst<Shape> shape = mRandom.NewShape();
			RVec3 position = mBase + mRandom.Range3(-4, 4);
			Quat rotation = mRandom.Rotation();
			BodyID id = bodies.CreateBody(BodyCreationSettings(shape, position, rotation, EMotionType(s % 3), ObjectLayer((s >> 2) % 6)))->GetID();
			if ((s >> 5) % 8 != 0)
				bodies.AddBody(id, EActivation::DontActivate);
		}
		if ((r >> 2) % 2 != 0)
			mSystem.OptimizeBroadPhase();
		mMode = (r >> 3) % 4;
		mBaseOffset = (r >> 5) % 2 != 0? mBase : RVec3::sZero();
		mReset = (r >> 6) % 4 == 0;
		mCollideFaces = (r >> 8) % 2 != 0? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
		mBackFaces = (r >> 9) % 2 != 0? EBackFaceMode::CollideWithBackFaces : EBackFaceMode::IgnoreBackFaces;
		mFlags = r >> 10;

		mShape = mRandom.NewShape();
		Vec3 scale = mRandom.Range3(0.5f, 2.0f);
		mScale = mShape->MakeScaleValid(scale);
		mPosition = mBase + mRandom.Range3(-4, 4);
		mTransform = RMat44::sRotationTranslation(mRandom.Rotation(), mPosition);
		mDirection = mRandom.Range3(-12, 12);
	}

	template <class C>
	void		Start(C &ioCollector, float inFraction) const					{ if (mReset) ioCollector.ResetEarlyOutFraction(inFraction); }

	Random		mRandom;
	Filter		mFilter;
	Out &		mOut;
	Layers		mLayers;
	ObjectVsBroadPhaseLayerFilter mObjectVsBroadPhase;
	ObjectLayerPairFilter mObjectVsObject;
	PhysicsSystem mSystem;
	RVec3		mBase = RVec3::sZero(), mBaseOffset, mPosition;
	uint32		mMode, mFlags;
	bool		mReset;
	ECollectFacesMode mCollideFaces;
	EBackFaceMode mBackFaces;
	RefConst<Shape> mShape;
	Vec3		mScale, mDirection;
	RMat44		mTransform;
};

void sCastRay(In &i, Out &o)
{
	World w(i, o);
	const Filter &f = w.mFilter;
	RayCastResult hit;
	if (w.mReset)
		hit.mFraction = 0.3f;
	w.mSystem.GetNarrowPhaseQuery().CastRay(RRayCast(w.mPosition, w.mDirection), hit, f, f, f);
	// The result of the function is also true without a hit, when the fraction was less than 1
	bool is_hit = !hit.mBodyID.IsInvalid();
	o(is_hit);
	if (is_hit)
		o(hit.mBodyID.GetIndex(), hit.mFraction, hit.mSubShapeID2.GetValue());
}

void sCastRayAll(In &i, Out &o)
{
	World w(i, o);
	const Filter &f = w.mFilter;
	RayCastSettings settings;
	settings.SetBackFaceMode(w.mBackFaces);
	settings.mTreatConvexAsSolid = w.mFlags % 2 != 0;
	Log<CastRayCollector> log(o, w.mMode);
	w.Start(log, 0.3f);
	w.mSystem.GetNarrowPhaseQuery().CastRay(RRayCast(w.mPosition, w.mDirection), settings, log, f, f, f, f);
}

void sCollidePoint(In &i, Out &o)
{
	World w(i, o);
	const Filter &f = w.mFilter;
	Log<CollidePointCollector> log(o, w.mMode);
	w.mSystem.GetNarrowPhaseQuery().CollidePoint(w.mPosition, log, f, f, f, f);
}

void sCollideShape(In &i, Out &o, bool inRemoveEdges)
{
	World w(i, o);
	const Filter &f = w.mFilter;
	CollideShapeSettings settings;
	settings.mBackFaceMode = w.mBackFaces;
	settings.mCollectFacesMode = w.mCollideFaces;
	settings.mMaxSeparationDistance = w.mFlags % 2 != 0? 0.5f : 0.0f;
	Log<CollideShapeCollector> log(o, w.mMode);
	w.Start(log, -0.1f);
	const NarrowPhaseQuery &query = w.mSystem.GetNarrowPhaseQuery();
	if (inRemoveEdges)
		query.CollideShapeWithInternalEdgeRemoval(w.mShape, w.mScale, w.mTransform, settings, w.mBaseOffset, log, f, f, f, f);
	else
		query.CollideShape(w.mShape, w.mScale, w.mTransform, settings, w.mBaseOffset, log, f, f, f, f);
}

void sCastShape(In &i, Out &o)
{
	World w(i, o);
	const Filter &f = w.mFilter;
	ShapeCastSettings settings;
	settings.SetBackFaceMode(w.mBackFaces);
	settings.mCollectFacesMode = w.mCollideFaces;
	settings.mExtraConvexRadius = w.mFlags % 4 == 0? 0.2f : 0.0f;
	settings.mUseShrunkenShapeAndConvexRadius = (w.mFlags >> 2) % 2 != 0;
	settings.mReturnDeepestPoint = (w.mFlags >> 3) % 2 != 0;
	Log<CastShapeCollector> log(o, w.mMode);
	w.Start(log, 0.3f);
	w.mSystem.GetNarrowPhaseQuery().CastShape(RShapeCast(w.mShape, w.mScale, w.mTransform, w.mDirection), settings, w.mBaseOffset, log, f, f, f, f);
}

void sCollectTransformedShapes(In &i, Out &o)
{
	World w(i, o);
	const Filter &f = w.mFilter;
	Log<TransformedShapeCollector> log(o, w.mMode);
	w.mSystem.GetNarrowPhaseQuery().CollectTransformedShapes(AABox(Vec3(w.mPosition), 1.5f), log, f, f, f, f);
}

Register sNarrowPhase("phys.narrow_phase", {
	{ "cast_ray", sCastRay },
	{ "cast_ray_all", sCastRayAll },
	{ "collide_point", sCollidePoint },
	{ "collide_shape", [](In &i, Out &o) { sCollideShape(i, o, false); } },
	{ "collide_shape_with_internal_edge_removal", [](In &i, Out &o) { sCollideShape(i, o, true); } },
	{ "cast_shape", sCastShape },
	{ "collect_transformed_shapes", sCollectTransformedShapes },
});

} // namespace
