// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <shared_mutex>
#include <sstream>
#include <thread>
#include <unordered_map>

// To set the bounds of bodies and to read the nodes
#define private public
#include <Jolt/Physics/Collision/BroadPhase/QuadTree.h>
#undef private

#include <Jolt/Geometry/OrientedBox.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyPair.h>
#include <Jolt/Physics/Collision/AABoxCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

namespace {

using RandomSource = std::mt19937;

float sRange(RandomSource &ioRandom, float inMin, float inMax)
{
	return inMin + (inMax - inMin) * (float(ioRandom() >> 8) * 0x1p-24f);
}

Vec3 sRange3(RandomSource &ioRandom, float inMin, float inMax)
{
	float x = sRange(ioRandom, inMin, inMax), y = sRange(ioRandom, inMin, inMax), z = sRange(ioRandom, inMin, inMax);
	return Vec3(x, y, z);
}

/// 0: anywhere, 1: on a grid with many equal centers, 2: all centers equal, 3: far apart, for a deep tree
AABox sBox(RandomSource &ioRandom, int inStyle)
{
	Vec3 center(3, 4, 5), half = Vec3::sReplicate(1);
	switch (inStyle)
	{
	case 0:
		center = sRange3(ioRandom, -100, 100);
		half = sRange3(ioRandom, 0.1f, 5);
		break;
	case 1:
		{
			uint32 r = ioRandom();
			center = Vec3(float(r % 10), float(r / 10 % 10), float(r / 100 % 10)) * 4.0f;
		}
		break;
	case 2:
		half = sRange3(ioRandom, 0.1f, 50);
		break;
	default:
		// Not on all axes: BuildTree of C++ writes behind the end of its stack when the tree has more than 32 levels
		center.SetX(float(1 << (ioRandom() % 24)));
		break;
	}
	return AABox(center - half, center + half);
}

class OneLayer : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

class NotLayer : public ObjectLayerFilter
{
public:
	explicit	NotLayer(uint32 inLayer)										: mLayer(inLayer) { }
	bool		ShouldCollide(ObjectLayer inLayer) const override				{ return inLayer != mLayer; }

	uint32		mLayer;
};

/// Hashes the hits in their order. With a limit it stops after so many hits.
template <class Base>
class Hits : public Base
{
public:
				Hits(uint64 &ioHash, uint32 inLimit, bool inClosest)			: mHash(ioHash), mLimit(inLimit), mClosest(inClosest) { }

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
				World(uint32 inSeed, uint32 inMaxBodies) : mRandom(inSeed), mMaxBodies(inMaxBodies)
	{
		mManager.Init(inMaxBodies, 1, mLayers);
		mTracking.resize(inMaxBodies);
		// As BroadPhaseQuadTree::Init, but for 4 times as many bodies, because there is not always an update when it is needed
		uint32 num_leaves = (4 * inMaxBodies + 1) / 2;
		mAllocator.Init(2 * (num_leaves + (num_leaves + 2) / 3), 256);
		mTree.Init(mAllocator);
	}

	void		Create(EMotionType inMotionType, uint32 inLayer, uint32 inFlags)
	{
		BodyCreationSettings settings(mShape, RVec3::sZero(), Quat::sIdentity(), inMotionType, ObjectLayer(inLayer));
		settings.mIsSensor = inFlags % 8 == 0;
		settings.mCollideKinematicVsNonDynamic = inFlags % 8 == 1;
		mManager.AddBody(mManager.AllocateBody(settings));
	}

	/// Moves some elements from one list to the other
	Array<BodyID> Take(Array<BodyID> &ioFrom, uint32 inMax)
	{
		Array<BodyID> taken;
		uint32 r = mRandom();
		for (uint32 n = min(r % 4 == 0? 1 : 1 + (r >> 2) % inMax, uint32(ioFrom.size())); n > 0; --n)
		{
			uint32 at = mRandom() % uint32(ioFrom.size());
			taken.push_back(ioFrom[at]);
			ioFrom[at] = ioFrom.back();
			ioFrom.pop_back();
		}
		return taken;
	}

	void		SetBounds(BodyID inID, const AABox &inBounds)					{ mManager.GetBodies()[inID.GetIndex()]->mBounds = inBounds; }

	void		Add(Array<BodyID> &ioIDs, bool inAbort)
	{
		for (BodyID id : ioIDs)
		{
			mTracking[id.GetIndex()].mBroadPhaseLayer = 0;
			mTracking[id.GetIndex()].mObjectLayer = mManager.GetBodies()[id.GetIndex()]->GetObjectLayer();
		}
		QuadTree::AddState state;
		mTree.AddBodiesPrepare(mManager.GetBodies(), mTracking, ioIDs.data(), int(ioIDs.size()), state);
		for (BodyID id : ioIDs)
			HashCombine(mHash, id.GetIndexAndSequenceNumber());
		if (inAbort)
			mTree.AddBodiesAbort(mTracking, state);
		else
			mTree.AddBodiesFinalize(mTracking, int(ioIDs.size()), state);
	}

	void		Update(bool inFullRebuild)
	{
		mTree.DiscardOldTree();
		QuadTree::UpdateState state;
		mTree.UpdatePrepare(mManager.GetBodies(), mTracking, state, inFullRebuild || !mTree.HasBodies()); // As in BroadPhaseQuadTree: C++ crashes otherwise
		mTree.UpdateFinalize(mManager.GetBodies(), mTracking, state);
	}

	void		Queries(int inStyle)
	{
		uint32 excluded = mRandom() % 5, limit = mRandom() % 3 == 0? 1 + mRandom() % 6 : 0;
		bool closest = mRandom() % 2 == 0;
		NotLayer filter(excluded);
		AABox box = sBox(mRandom, inStyle == 3? 3 : 0);
		Vec3 center = sRange3(mRandom, -20, 60), direction = sRange3(mRandom, -200, 200);
		if (uint32 axis = mRandom() % 6; axis < 3)
		{
			Vec3 along = Vec3::sZero();
			along.SetComponent(axis, direction[axis]);
			direction = along;
		}
		float radius = sRange(mRandom, 0.1f, 50);
		float x = sRange(mRandom, 0.1f, 1), y = sRange(mRandom, -1, 1), z = sRange(mRandom, -1, 1), w = sRange(mRandom, -1, 1);
		OrientedBox oriented_box(Mat44::sRotationTranslation(Quat(x, y, z, w).Normalized(), center), sRange3(mRandom, 0.1f, 50));

		{ Hits<RayCastBodyCollector> c(mHash, limit, closest); mTree.CastRay(RayCast { center, direction }, c, filter, mTracking); HashCombine(mHash, c.mCount); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mTree.CollideAABox(box, c, filter, mTracking); HashCombine(mHash, c.mCount); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mTree.CollideSphere(center, radius, c, filter, mTracking); HashCombine(mHash, c.mCount); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mTree.CollidePoint(center, c, filter, mTracking); HashCombine(mHash, c.mCount); }
		{ Hits<CollideShapeBodyCollector> c(mHash, limit, closest); mTree.CollideOrientedBox(oriented_box, c, filter, mTracking); HashCombine(mHash, c.mCount); }
		{ Hits<CastShapeBodyCollector> c(mHash, limit, closest); mTree.CastAABox(AABoxCast { box, direction }, c, filter, mTracking); HashCombine(mHash, c.mCount); }
	}

	/// All nodes with their index, links and boxes
	void		HashTree()
	{
		Array<QuadTree::NodeID> stack { mTree.GetCurrentRoot().GetNodeID() };
		while (!stack.empty())
		{
			QuadTree::NodeID id = stack.back();
			stack.pop_back();
			if (!id.IsValid() || id.IsBody())
				continue;
			const QuadTree::Node &node = mAllocator.Get(id.GetNodeIndex());
			HashCombine(mHash, id.GetNodeIndex());
			HashCombine(mHash, node.mParentNodeIndex.load());
			HashCombine(mHash, node.mIsChanged.load());
			for (QuadTree::NodeID child : node.mChildNodeID)
			{
				HashCombine(mHash, child.mID);
				stack.push_back(child);
			}
			for (const atomic<float> *bounds : { node.mBoundsMinX, node.mBoundsMinY, node.mBoundsMinZ, node.mBoundsMaxX, node.mBoundsMaxY, node.mBoundsMaxZ })
				for (int c = 0; c < 4; ++c)
					HashCombine(mHash, BitCast<uint32>(bounds[c].load()));
		}
		AABox bounds = mTree.GetBounds();
		for (int i = 0; i < 3; ++i)
		{
			HashCombine(mHash, BitCast<uint32>(bounds.mMin[i]));
			HashCombine(mHash, BitCast<uint32>(bounds.mMax[i]));
		}
		HashCombine(mHash, uint32(mTree.HasBodies()));
		HashCombine(mHash, uint32(mTree.IsDirty()));
	}

	RandomSource mRandom;
	uint32		mMaxBodies;
	uint64		mHash = 0;
	OneLayer	mLayers;
	Ref<Shape>	mShape = new SphereShape(1.0f);
	BodyManager	mManager;
	QuadTree::Allocator mAllocator;
	QuadTree::TrackingVector mTracking;
	QuadTree	mTree;
};

constexpr uint32 cSizes[] = { 1, 10, 300, 3000 };

/// Random operations, with the hash of the whole tree and of all hits after each
void sOperations(In &i, Out &o)
{
	uint32 seed = i.Bits(), max_bodies = cSizes[i.Int(0, 3)];
	int style = i.Int(0, 3);
	World world(seed, max_bodies);
	Array<BodyID> outside, inside;
	for (uint32 b = 0; b < max_bodies; ++b)
	{
		world.Create(EMotionType::Dynamic, world.mRandom() % 4, 2);
		outside.push_back(world.mManager.GetBodies()[b]->GetID());
	}
	uint32 max_group = max(max_bodies / 4, 1U);
	for (int step = 0; step < 60; ++step)
	{
		uint32 operation = world.mRandom() % 16;
		if (operation < 6)
		{
			Array<BodyID> ids = world.Take(outside, max_group);
			if (!ids.empty())
			{
				for (BodyID id : ids)
					world.SetBounds(id, sBox(world.mRandom, style));
				bool abort = world.mRandom() % 8 == 0;
				world.Add(ids, abort);
				Array<BodyID> &to = abort? outside : inside;
				to.insert(to.end(), ids.begin(), ids.end());
			}
		}
		else if (operation < 8)
		{
			Array<BodyID> ids = world.Take(inside, max_group);
			if (!ids.empty())
				world.mTree.RemoveBodies(world.mManager.GetBodies(), world.mTracking, ids.data(), int(ids.size()));
			outside.insert(outside.end(), ids.begin(), ids.end());
		}
		else if (operation < 11)
		{
			Array<BodyID> ids = world.Take(inside, max_group);
			for (BodyID id : ids)
				world.SetBounds(id, sBox(world.mRandom, style));
			if (!ids.empty())
				world.mTree.NotifyBodiesAABBChanged(world.mManager.GetBodies(), world.mTracking, ids.data(), int(ids.size()));
			inside.insert(inside.end(), ids.begin(), ids.end());
		}
		else if (operation < 13)
			world.Update(world.mRandom() % 3 == 0);
		else
			world.Queries(style);
		world.HashTree();
		o(world.mHash);
	}
}

class NotSum : public ObjectLayerPairFilter
{
public:
	bool		ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const override { return inLayer1 + inLayer2 != 3; }
};

/// Pairs of random bodies in their order, after some of them moved
void sPairs(In &i, Out &o)
{
	static constexpr float cSpace[] = { 6, 13, 40, 87 };
	uint32 seed = i.Bits();
	int size = i.Int(0, 3);
	uint32 num_bodies = cSizes[size];
	World world(seed, num_bodies);
	Array<BodyID> all, active;
	auto set_bounds = [&](BodyID inID)
	{
		Vec3 center = sRange3(world.mRandom, 0, cSpace[size]), half = sRange3(world.mRandom, 0.5f, 3);
		world.SetBounds(inID, AABox(center - half, center + half));
	};
	for (uint32 b = 0; b < num_bodies; ++b)
	{
		uint32 r = world.mRandom();
		world.Create(EMotionType(r % 3), (r >> 2) % 4, (r >> 4) % 16);
		BodyID id = world.mManager.GetBodies()[b]->GetID();
		set_bounds(id);
		all.push_back(id);
		if (r % 3 != 0 && (r >> 8) % 4 != 0)
			active.push_back(id);
	}
	for (uint32 a = uint32(active.size()); a > 1; --a)
		std::swap(active[a - 1], active[world.mRandom() % a]);
	Array<BodyID> ids = all;
	world.Add(ids, false);
	if (active.empty())
		return;
	world.mManager.ActivateBodies(active.data(), int(active.size()));

	for (int step = 0; step < 4; ++step)
	{
		Hits<BodyPairCollector> hits(world.mHash, step == 3? 5 : 0, false);
		world.mTree.FindCollidingPairs(world.mManager.GetBodies(), active.data(), int(active.size()), 0.02f * float(step), hits, NotSum());
		o(hits.mCount, world.mHash);
		for (BodyID id : active)
			if (world.mRandom() % 4 == 0)
			{
				set_bounds(id);
				world.mTree.NotifyBodiesAABBChanged(world.mManager.GetBodies(), world.mTracking, &id, 1);
			}
		if (step == 1)
			world.Update(false);
	}
}

Register sQuadTree("physics.quad_tree", {
	{ "operations", sOperations },
});

Register sQuadTreePairs("physics.quad_tree_pairs", {
	{ "pairs", sPairs },
});

}
