// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Geometry/OrientedBox.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Body/BodyPair.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/AABoxCast.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseBruteForce.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuadTree.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

namespace {

class Layers : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 4; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer & 3)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

/// All filters in one: a number selects what does not collide
class Filter : public BroadPhaseLayerFilter, public ObjectLayerFilter, public ObjectVsBroadPhaseLayerFilter, public ObjectLayerPairFilter
{
public:
	explicit	Filter(uint32 inExcluded)										: mExcluded(inExcluded) { }

	bool		ShouldCollide(BroadPhaseLayer inLayer) const override			{ return uint32(BroadPhaseLayer::Type(inLayer)) != mExcluded % 6; }
	bool		ShouldCollide(ObjectLayer inLayer) const override				{ return uint32(inLayer) != mExcluded % 11; }
	bool		ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2) const override { return (inLayer1 + uint32(BroadPhaseLayer::Type(inLayer2))) % 5 != mExcluded % 7; }
	bool		ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const override { return uint32(inLayer1 + inLayer2) % 7 != mExcluded % 9; }

	uint32		mExcluded;
};

/// Hashes which pairs it was asked, in their order
class GroupCalls : public GroupFilter
{
public:
	bool		CanCollide(const CollisionGroup &inGroup1, const CollisionGroup &inGroup2) const override
	{
		HashCombine(mHash, inGroup1.GetSubGroupID());
		HashCombine(mHash, inGroup2.GetSubGroupID());
		++mCount;
		return (inGroup1.GetSubGroupID() + 2 * inGroup2.GetSubGroupID()) % 5 != 0;
	}

	mutable uint64 mHash = 0;
	mutable uint32 mCount = 0;
};

/// Hashes the hits in their order. With a limit it stops after so many hits.
template <class Base>
class Hits : public Base
{
public:
				Hits(uint64 &ioHash, uint32 inLimit, bool inClosest)			: mHash(ioHash), mLimit(inLimit), mClosest(inClosest) { }
				~Hits()															{ HashCombine(mHash, mCount); }

	void		AddHit(const typename Base::ResultType &inHit) override
	{
		if constexpr (std::is_same_v<typename Base::ResultType, BodyID>)
			HashCombine(mHash, inHit.GetIndexAndSequenceNumber());
		else if constexpr (std::is_same_v<typename Base::ResultType, BodyPair>)
		{
			HashCombine(mHash, inHit.mBodyA.GetIndexAndSequenceNumber());
			HashCombine(mHash, inHit.mBodyB.GetIndexAndSequenceNumber());
		}
		else
		{
			HashCombine(mHash, inHit.mBodyID.GetIndexAndSequenceNumber());
			HashCombine(mHash, BitCast<uint32>(inHit.mFraction));
			if (mClosest)
				this->UpdateEarlyOutFraction(min(this->GetEarlyOutFraction(), inHit.mFraction));
		}
		if (++mCount == mLimit)
			this->ForceEarlyOut();
	}

	uint64 &	mHash;
	uint32		mLimit;
	bool		mClosest;
	uint32		mCount = 0;
};

struct World
{
				World(uint32 inSeed, uint32 inMaxBodies, bool inBruteForce) : mRandom(inSeed)
	{
		mBodies.Init(inMaxBodies, 1, mLayers);
		if (inBruteForce)
			mBroadPhase = std::make_unique<BroadPhaseBruteForce>();
		else
			mBroadPhase = std::make_unique<BroadPhaseQuadTree>();
		mBroadPhase->Init(&mBodies, mLayers);
		for (uint32 b = 0; b < inMaxBodies; ++b)
		{
			uint32 r = mRandom();
			BodyCreationSettings settings(new BoxShape(Vec3(0.5f + float(r % 4), 1.0f, 2.0f)), RandomPosition(), Quat::sIdentity(), EMotionType((r >> 2) % 3), ObjectLayer((r >> 4) % 8));
			settings.mIsSensor = (r >> 7) % 8 == 0;
			settings.mCollideKinematicVsNonDynamic = (r >> 10) % 8 == 0;
			Body *body = mBodies.AllocateBody(settings);
			mBodies.AddBody(body);
			mOutside.push_back(body->GetID());
		}
	}

	/// Gives two thirds of the bodies a group filter
	void		AddGroupFilter()
	{
		mGroupCalls = new GroupCalls;
		for (uint32 b = 0; b < mBodies.GetMaxBodies(); ++b)
			if (b % 3 != 0)
				mBodies.GetBody(mOutside[b]).SetCollisionGroup(CollisionGroup(mGroupCalls, 0, b));
	}

	float		Range(float inMin, float inMax)									{ return inMin + (inMax - inMin) * (float(mRandom() >> 8) * 0x1p-24f); }
	Vec3		Range3(float inMin, float inMax)								{ float x = Range(inMin, inMax), y = Range(inMin, inMax), z = Range(inMin, inMax); return Vec3(x, y, z); }

	/// Half of them on a grid, so that there are equal centers
	RVec3		RandomPosition()
	{
		uint32 r = mRandom();
		if (r % 2 == 0)
			return RVec3(Vec3(float((r >> 1) % 5), float((r >> 5) % 5), float((r >> 9) % 5)) * 4.0f);
		return RVec3(Range3(0, 40));
	}

	Array<BodyID> Take(Array<BodyID> &ioFrom)
	{
		Array<BodyID> taken;
		uint32 r = mRandom();
		for (uint32 n = min(1 + (r % 2 == 0? 0 : (r >> 1) % (mBodies.GetMaxBodies() / 8 + 1)), uint32(ioFrom.size())); n > 0; --n)
		{
			uint32 at = mRandom() % uint32(ioFrom.size());
			taken.push_back(ioFrom[at]);
			ioFrom[at] = ioFrom.back();
			ioFrom.pop_back();
		}
		return taken;
	}

	void		Hash(const Array<BodyID> &inIDs)
	{
		for (BodyID id : inIDs)
		{
			HashCombine(mHash, id.GetIndexAndSequenceNumber());
			HashCombine(mHash, uint32(mBodies.GetBody(id).IsInBroadPhase()));
		}
	}

	void		Queries()
	{
		Filter filter(mRandom());
		uint32 limit = mRandom() % 3 == 0? 1 + mRandom() % 6 : 0;
		bool closest = mRandom() % 2 == 0;
		Vec3 center = Range3(-5, 45), half = Range3(0.1f, 20), direction = Range3(-60, 60);
		float radius = Range(0.1f, 20);
		float x = Range(0.1f, 1), y = Range(-1, 1), z = Range(-1, 1), w = Range(-1, 1);
		uint32 r = mRandom();
		if (r % 2 == 0)
		{
			// Spheres that touch a box, and boxes at the same fraction
			center = 2.0f * Vec3(float((r >> 1) % 12), float((r >> 6) % 12), float((r >> 11) % 12)) - Vec3::sReplicate(4);
			radius = float(1 + (r >> 16) % 8);
			direction = Vec3((r >> 19) % 2 == 0? 64.0f : -64.0f, 0, 0);
		}
		OrientedBox oriented_box(Mat44::sRotationTranslation(Quat(x, y, z, w).Normalized(), center), half);
		AABox box(center - half, center + half);
		{ Hits<RayCastBodyCollector> c(mHash, limit, closest); mBroadPhase->CastRay(RayCast { center, direction }, c, filter, filter); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mBroadPhase->CollideAABox(box, c, filter, filter); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mBroadPhase->CollideSphere(center, radius, c, filter, filter); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mBroadPhase->CollidePoint(center, c, filter, filter); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mBroadPhase->CollideOrientedBox(oriented_box, c, filter, filter); }
		{ Hits<CastShapeBodyCollector> c(mHash, limit, closest); mBroadPhase->CastAABox(AABoxCast { box, direction }, c, filter, filter); }
		{ Hits<CastShapeBodyCollector> c(mHash, limit, closest); mBroadPhase->CastAABoxNoLock(AABoxCast { box, direction }, c, filter, filter); }
	}

	void		Operation()
	{
		uint32 operation = mRandom() % 16;
		if (operation < 5)
		{
			Array<BodyID> ids = Take(mOutside);
			int n = int(ids.size());
			BroadPhase::AddState state = mBroadPhase->AddBodiesPrepare(ids.data(), n);
			bool abort = mRandom() % 8 == 0;
			if (abort)
				mBroadPhase->AddBodiesAbort(ids.data(), n, state);
			else
			{
				mBroadPhase->AddBodiesFinalize(ids.data(), n, state);
				if (mRandom() % 2 == 0)
					mBodies.ActivateBodies(ids.data(), n);
			}
			Hash(ids);
			Array<BodyID> &to = abort? mOutside : mInside;
			to.insert(to.end(), ids.begin(), ids.end());
		}
		else if (operation < 7)
		{
			Array<BodyID> ids = Take(mInside);
			mBodies.DeactivateBodies(ids.data(), int(ids.size()));
			mBroadPhase->RemoveBodies(ids.data(), int(ids.size()));
			Hash(ids);
			mOutside.insert(mOutside.end(), ids.begin(), ids.end());
		}
		else if (operation < 10)
		{
			Array<BodyID> ids = Take(mInside);
			for (BodyID id : ids)
				mBodies.GetBody(id).SetPositionAndRotationInternal(RandomPosition(), Quat::sIdentity());
			mBroadPhase->NotifyBodiesAABBChanged(ids.data(), int(ids.size()), true);
			Hash(ids);
			mInside.insert(mInside.end(), ids.begin(), ids.end());
		}
		else if (operation < 12)
		{
			// Some get another object layer in the same broad phase layer, and some the same layer
			Array<BodyID> ids = Take(mInside);
			for (BodyID id : ids)
				mBodies.GetBody(id).SetObjectLayerInternal(ObjectLayer(mRandom() % 8), mLayers);
			mBroadPhase->NotifyBodiesLayerChanged(ids.data(), int(ids.size()));
			Hash(ids);
			mInside.insert(mInside.end(), ids.begin(), ids.end());
		}
		else if (operation == 12)
			mBroadPhase->Optimize();
		else if (operation < 15)
			for (int n = 0; n < 8; ++n)
				Queries();
		else
		{
			BodyIDVector ids;
			mBodies.GetActiveBodies(EBodyType::RigidBody, ids);
			ids.resize((ids.size() + 1) / 2);
			Filter filter(mRandom());
			float distance = Range(0, 1);
			{ Hits<BodyPairCollector> c(mHash, 0, false); mBroadPhase->FindCollidingPairs(ids.data(), int(ids.size()), distance, filter, filter, c); }
			if (mGroupCalls != nullptr)
			{
				HashCombine(mHash, mGroupCalls->mHash);
				HashCombine(mHash, mGroupCalls->mCount);
			}
			for (BodyID id : ids)
				HashCombine(mHash, id.GetIndexAndSequenceNumber());
		}
	}

	/// As in a step, with a query between the two parts
	void		Update()
	{
		mBroadPhase->FrameSync();
		mBroadPhase->LockModifications();
		BroadPhase::UpdateState state = mBroadPhase->UpdatePrepare();
		HashAll();
		mBroadPhase->UpdateFinalize(state);
		mBroadPhase->UnlockModifications();
	}

	/// The order of the hits shows the order in the trees
	void		HashAll()
	{
		{ Hits<CollideShapeBodyCollector> c(mHash, 0, false); mBroadPhase->CollideAABox(AABox(Vec3::sReplicate(-1000), Vec3::sReplicate(1000)), c, BroadPhaseLayerFilter(), ObjectLayerFilter()); }
		AABox bounds = mBroadPhase->GetBounds();
		for (int i = 0; i < 3; ++i)
		{
			HashCombine(mHash, BitCast<uint32>(bounds.mMin[i]));
			HashCombine(mHash, BitCast<uint32>(bounds.mMax[i]));
		}
	}

	std::mt19937 mRandom;
	uint64		mHash = 0;
	Layers		mLayers;
	BodyManager	mBodies;
	std::unique_ptr<BroadPhase> mBroadPhase;
	Array<BodyID> mOutside, mInside;
	Ref<GroupCalls> mGroupCalls;
};

void sOperations(In &i, Out &o, bool inBruteForce, bool inGroupFilter = false)
{
	static constexpr uint32 cSizes[] = { 1, 10, 100, 500 };
	uint32 seed = i.Bits();
	World world(seed, cSizes[i.Int(0, 3)], inBruteForce);
	if (inGroupFilter)
		world.AddGroupFilter();
	world.HashAll();
	for (int step = 0; step < 80; ++step)
	{
		world.Operation();
		if (step % 4 == 3)
			world.Update();
		world.HashAll();
		o(world.mHash);
	}
}

Register sBroadPhase("physics.broad_phase", {
	{ "brute_force", [](In &i, Out &o) { sOperations(i, o, true); } },
	{ "quad_tree", [](In &i, Out &o) { sOperations(i, o, false); } },
	{ "quad_tree_group_filter", [](In &i, Out &o) { sOperations(i, o, false, true); } },
});

}
