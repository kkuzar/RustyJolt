// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/StateRecorderImpl.h>

// To use the cache without bodies
#define private public
#include <Jolt/Physics/Constraints/ContactConstraintManager.h>
#undef private

using Manager = ContactConstraintManager;
using Cache = Manager::ManifoldCache;
using Manifold = Manager::CachedManifold;
static constexpr uint32 cInvalid = Manager::ManifoldMap::cInvalidHandle;

/// The golden file holds only the seed, because the script needs thousands of numbers
struct Script
{
	uint32		operator () (uint32 inMax)			{ mSeed = mSeed * 1664525 + 1013904223; return (mSeed >> 8) % inMax; }
	float		F()									{ return float((*this)(1 << 24)) / 65536.0f - 128.0f; }
	Float3		F3()								{ float x = F(), y = F(), z = F(); return Float3(x, y, z); }

	uint32		mSeed;
};

/// Records the contacts that ended
struct Listener : ContactListener
{
	virtual void OnContactRemoved(const SubShapeIDPair &inPair) override
	{
		mRemoved(inPair.GetBody1ID().GetIndexAndSequenceNumber(), inPair.GetSubShapeID1().GetValue(), inPair.GetBody2ID().GetIndexAndSequenceNumber(), inPair.GetSubShapeID2().GetValue());
	}

	Out			mRemoved;
};

/// Selects the pairs by their IDs
struct Filter : StateRecorderFilter
{
	explicit	Filter(uint32 inRest)				: mRest(inRest) { }
	bool		Should(const BodyID &inBody1, const BodyID &inBody2) const { return ((inBody1.GetIndex() + inBody2.GetIndex()) % 2) == mRest; }
	virtual bool ShouldSaveContact(const BodyID &inBody1, const BodyID &inBody2) const override { return Should(inBody1, inBody2); }
	virtual bool ShouldRestoreContact(const BodyID &inBody1, const BodyID &inBody2) const override { return Should(inBody1, inBody2); }

	uint32		mRest;
};

/// Many words as a number and a hash
static void sHash(Out &o, const Out &inWords)
{
	o(uint32(inWords.mWords.size()), HashBytes(inWords.mWords.data(), uint(inWords.mWords.size() * sizeof(uint32))));
}

/// The first bytes, and a hash of all
static void sData(Out &o, StateRecorderImpl &inRecorder)
{
	std::string data = inRecorder.GetData();
	o(uint32(data.size()), HashBytes(data.data(), uint(data.size())));
	for (size_t i = 0; i < std::min(data.size(), size_t(160)); ++i)
		o(uint32(uint8(data[i])));
}

/// Makes the contacts of one step, then ends it. The first body is below inNumBodies, the second one not
static void sStep(Script &ioScript, Out &o, Manager &ioManager, uint32 inNumBodies)
{
	Cache &write = ioManager.mCache[ioManager.mCacheWriteIdx], &read = ioManager.mCache[ioManager.mCacheWriteIdx ^ 1];
	uint32 num_body_pairs = 0, num_manifolds = 0;
	Out log;
	{
		// Two jobs whose blocks interleave
		Manager::ContactAllocator allocators[] = { write.GetContactAllocator(), write.GetContactAllocator() };
		for (uint32 n = ioScript(inNumBodies > 8? 1500 : 100); n > 0; --n)
		{
			Manager::ContactAllocator &allocator = allocators[ioScript(2)];
			uint32 index = ioScript(inNumBodies);
			BodyID body1(index, uint8(ioScript(2)));
			BodyID body2(inNumBodies + ioScript(8));
			BodyPair key(body1, body2);
			uint64 hash = key.GetHash();
			log(hash);
			if (write.Find(key, hash) != nullptr)
				continue;
			Manager::BPKeyValue *pair = write.Create(allocator, key, hash);
			log(pair != nullptr);
			if (pair == nullptr)
				continue;
			Manager::CachedBodyPair &cbp = pair->GetValue();
			cbp.mDeltaPosition = ioScript.F3();
			cbp.mDeltaRotation = ioScript.F3();
			cbp.mFirstCachedManifold = cInvalid;
			for (uint32 m = ioScript(5); m > 0; --m)
			{
				SubShapeID id1, id2;
				id1.SetValue(ioScript(2) << 16 | m);
				id2.SetValue(ioScript(2) - 1);
				SubShapeIDPair m_key(body1, id1, body2, id2);
				uint64 m_hash = m_key.GetHash();
				int num_points = 1 + int(ioScript(4));
				Manager::MKeyValue *kv = write.Create(allocator, m_key, m_hash, num_points);
				log(m_hash, kv != nullptr? write.ToHandle(kv) : cInvalid);
				if (kv == nullptr)
					break;
				const Manager::MKeyValue *old = read.Find(m_key, m_hash);
				log(old != nullptr);
				if (old != nullptr)
				{
					log(uint32(old->GetValue().mNumContactPoints), old->GetValue().mFrictionLambda[1]);
					old->GetValue().mFlags |= uint16(Manifold::EFlags::ContactPersisted);
				}
				Manifold &cm = kv->GetValue();
				cm.mContactNormal = ioScript.F3();
				cm.mFrictionLambda[0] = ioScript.F();
				cm.mFrictionLambda[1] = ioScript.F();
				cm.mAngularFrictionLambda = ioScript.F();
				for (int p = 0; p < num_points; ++p)
				{
					cm.mContactPoints[p].mPosition1 = ioScript.F3();
					cm.mContactPoints[p].mPosition2 = ioScript.F3();
					cm.mContactPoints[p].mNonPenetrationLambda = ioScript.F();
				}
				// As when there is no space for a constraint
				if (ioScript(8) == 0)
				{
					cm.mNumContactPoints = 0;
					continue;
				}
				cm.mNextWithSameBodyPair = cbp.mFirstCachedManifold;
				cbp.mFirstCachedManifold = write.ToHandle(kv);
			}
		}

		// Continuous collision detection
		for (uint32 n = ioScript(8); n > 0; --n)
		{
			BodyID body1(ioScript(inNumBodies));
			BodyID body2(inNumBodies + ioScript(8));
			SubShapeID id1;
			id1.SetValue(1 + ioScript(2));
			SubShapeIDPair key(body1, id1, body2, SubShapeID());
			uint64 hash = key.GetHash();
			Manager::MKVAndCreated kv = write.FindOrCreate(allocators[ioScript(2)], key, hash, 0);
			log(kv.second, kv.first != nullptr? write.ToHandle(kv.first) : cInvalid);
			if (kv.second && kv.first != nullptr)
				kv.first->GetValue().mFlags |= uint16(Manifold::EFlags::CCDContact);
			const Manager::MKeyValue *old = read.Find(key, hash);
			if (kv.second && old != nullptr)
				old->GetValue().mFlags |= uint16(Manifold::EFlags::ContactPersisted);
		}

		for (const Manager::ContactAllocator &a : allocators)
		{
			o(a.mNumBodyPairs, a.mNumManifolds, uint32(a.mErrors));
			num_body_pairs += a.mNumBodyPairs;
			num_manifolds += a.mNumManifolds;
		}
	}
	sHash(o, log);

	Listener listener;
	bool listen = ioScript(4) != 0;
	ioManager.SetContactListener(listen? &listener : nullptr);
	ioManager.FinalizeContactCacheAndCallContactPointRemovedCallbacks(num_body_pairs, num_manifolds);
	sHash(o, listener.mRemoved);
}

/// What can be seen of the last step
static void sState(Out &o, const Manager &inManager, uint32 inNumBodies)
{
	for (uint32 a = 0; a < 8; ++a)
	{
		uint32 contacts = 0;
		for (uint32 b = 0; b < 8; ++b)
			contacts |= uint32(inManager.WereBodiesInContact(BodyID(a), BodyID(inNumBodies + b))) << b | uint32(inManager.WereBodiesInContact(BodyID(inNumBodies + b), BodyID(a))) << (8 + b);
		o(contacts);
	}

	const Cache &cache = inManager.mCache[inManager.mCacheWriteIdx ^ 1];
	Array<const Manager::BPKeyValue *> pairs;
	cache.GetAllBodyPairsSorted(pairs);
	Out all;
	for (const Manager::BPKeyValue *pair : pairs)
		for (uint32 handle = pair->GetValue().mFirstCachedManifold; handle != cInvalid; handle = cache.FromHandle(handle)->GetValue().mNextWithSameBodyPair)
			all(handle, uint32(cache.FromHandle(handle)->GetValue().mFlags), uint32(cache.FromHandle(handle)->GetValue().mNumContactPoints));
	sHash(o, all);

	StateRecorderImpl recorder;
	inManager.SaveState(recorder, nullptr);
	sData(o, recorder);
}

/// If there is space in ioManager for the contacts of inFrom. This adds them in the order of RestoreState.
/// RestoreState itself cannot tell: when the cache is full in a list of manifolds, it goes on at the wrong place in the
/// stream, and a wrong number there can keep it busy for minutes.
static bool sFits(Manager &ioManager, const Manager &inFrom, const Filter *inFilter)
{
	Cache &write = ioManager.mCache[ioManager.mCacheWriteIdx];
	const Cache &from = inFrom.mCache[inFrom.mCacheWriteIdx ^ 1];
	Manager::ContactAllocator allocator(write.GetContactAllocator());
	auto add = [&](const Array<const Manager::MKeyValue *> &inManifolds) {
		for (const Manager::MKeyValue *kv : inManifolds)
			if (inFilter == nullptr || inFilter->Should(kv->GetKey().GetBody1ID(), kv->GetKey().GetBody2ID()))
				if (write.Create(allocator, kv->GetKey(), kv->GetKey().GetHash(), kv->GetValue().mNumContactPoints) == nullptr)
					return false;
		return true;
	};

	Array<const Manager::BPKeyValue *> pairs;
	from.GetAllBodyPairsSorted(pairs);
	for (const Manager::BPKeyValue *kv : pairs)
		if (inFilter == nullptr || inFilter->Should(kv->GetKey().mBodyA, kv->GetKey().mBodyB))
		{
			if (write.Create(allocator, kv->GetKey(), kv->GetKey().GetHash()) == nullptr)
				return false;
			Array<const Manager::MKeyValue *> manifolds;
			from.GetAllManifoldsSorted(kv->GetValue(), manifolds);
			if (!add(manifolds))
				return false;
		}
	Array<const Manager::MKeyValue *> ccd;
	from.GetAllCCDManifoldsSorted(ccd);
	return add(ccd);
}

/// RestoreState, which must succeed because there is space
static void sRestore(Manager &ioManager, StateRecorderImpl &ioRecorder, const Filter *inFilter)
{
	if (!ioManager.RestoreState(ioRecorder, inFilter))
		abort();
}

static void sCache(In &i, Out &o)
{
	PhysicsSettings settings;
	Manager manager(settings), other(settings), trial(settings);
	// 4 is the minimum. The large ones use more than one block of storage
	uint32 max_body_pairs = uint32(i.Int(0, 120)), max_constraints = uint32(i.Int(0, 160));
	// Sometimes so large that the number of buckets changes in each step
	uint32 num_bodies = 8;
	if (i.Int(0, 3) == 0)
	{
		max_body_pairs *= 40;
		max_constraints *= 40;
		num_bodies = 1000;
	}
	manager.Init(max_body_pairs, max_constraints);
	uint32 other_constraints = i.Int(0, 3) == 0? max_constraints / 2 : max_constraints;
	other.Init(max_body_pairs, other_constraints);
	trial.Init(max_body_pairs, other_constraints);

	Script script { i.Bits() };
	for (int n = i.Int(1, 4); n > 0; --n)
	{
		sStep(script, o, manager, num_bodies);
		sState(o, manager, num_bodies);
	}

	StateRecorderImpl all, part0, part1;
	Filter filter0(0), filter1(1);
	manager.SaveState(all, nullptr);
	manager.SaveState(part0, &filter0);
	manager.SaveState(part1, &filter1);
	sData(o, part0);

	bool success;
	switch (i.Int(0, 2))
	{
	case 0:
		success = sFits(trial, manager, nullptr);
		if (success)
		{
			sRestore(other, all, nullptr);
			// Again, now compared with what is there
			all.Rewind();
			all.SetValidating(true);
			o(other.RestoreState(all, nullptr));
		}
		break;

	case 1:
		part1.SetIsLastPart(false);
		success = sFits(trial, manager, &filter1) && sFits(trial, manager, &filter0);
		if (success)
		{
			sRestore(other, part1, nullptr);
			sRestore(other, part0, nullptr);
		}
		break;

	default:
		success = sFits(trial, manager, &filter1);
		if (success)
			sRestore(other, all, &filter1);
		break;
	}
	o(success);
	if (success)
	{
		sState(o, other, num_bodies);
		sStep(script, o, other, num_bodies);
		sState(o, other, num_bodies);
	}
}

// The size of a constraint depends on the platform: 512 on arm64 macOS, elsewhere 504. Rust always uses 512
static_assert(Manager::cMaxConstraintSize == 512 || Manager::cMaxConstraintSize == 504);

static void sLimits(In &, Out &o)
{
	o(uint32(Manager::cMaxBodyPairsLimit), uint32(Manager::MaxContactPoints));
	o(uint32(sizeof(Manager::MKeyValue)), uint32(sizeof(Manager::BPKeyValue)), Manifold::sGetRequiredTotalSize(4));
}

static Register sManifoldCache("physics.manifold_cache", {
	{ "cache", sCache },
	{ "limits", sLimits },
});
