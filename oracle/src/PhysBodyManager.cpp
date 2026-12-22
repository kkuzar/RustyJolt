// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/StateRecorderImpl.h>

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

/// Hashes the calls in their order
class Listener : public BodyActivationListener
{
public:
	void		OnBodyActivated(const BodyID &inID, uint64 inUserData) override		{ Add(1, inID, inUserData); }
	void		OnBodyDeactivated(const BodyID &inID, uint64 inUserData) override	{ Add(2, inID, inUserData); }

	uint64		mHash = 0;

private:
	void		Add(uint32 inKind, const BodyID &inID, uint64 inUserData)
	{
		HashCombine(mHash, inKind);
		HashCombine(mHash, inID.GetIndexAndSequenceNumber());
		HashCombine(mHash, inUserData);
	}
};

/// Saves the bodies with an even index
class EvenFilter : public StateRecorderFilter
{
public:
	bool		ShouldSaveBody(const Body &inBody) const override				{ return inBody.GetID().GetIndex() % 2 == 0; }
};

/// A manager with random operations. Rust does the same operations in the same order.
struct World
{
				World(uint32 inSeed, uint32 inMaxBodies) : mRandom(inSeed), mMaxBodies(inMaxBodies)
	{
		mBodies.Init(inMaxBodies, 4, mLayers);
		mBodies.SetBodyActivationListener(&mListener);
	}

				~World()
	{
		for (Body *b : mFree)
			mBodies.FreeBody(b);
	}

	Body *		NewBody()
	{
		uint32 kind = mRandom() % 8, layer = mRandom() % 8, position = mRandom() % 100;
		EMotionType type = kind < 2? EMotionType::Static : kind < 4? EMotionType::Kinematic : EMotionType::Dynamic;
		BodyCreationSettings settings(mShape, RVec3(Real(position), Real(kind), Real(layer)), Quat::sIdentity(), type, ObjectLayer(layer));
		settings.mAllowDynamicOrKinematic = kind == 0;
		settings.mMotionQuality = layer % 2 == 0? EMotionQuality::Discrete : EMotionQuality::LinearCast;
		settings.mUserData = ++mNumCreated;
		return mBodies.AllocateBody(settings);
	}

	/// A random body that is in the world or not, or an invalid ID
	BodyID		Pick(bool inInWorld)
	{
		BodyIDVector ids;
		mBodies.GetBodyIDs(ids);
		Array<BodyID> found;
		for (BodyID id : ids)
			if (mBodies.GetBody(id).IsInBroadPhase() == inInWorld)
				found.push_back(id);
		uint32 r = mRandom();
		return found.empty()? BodyID() : found[r % found.size()];
	}

	/// Up to 5 IDs, also with the same ID twice
	Array<BodyID> PickMany()
	{
		Array<BodyID> ids;
		for (uint32 n = mRandom() % 6; n > 0; --n)
			ids.push_back(Pick(true));
		return ids;
	}

	void		Operation(uint64 &ioHash)
	{
		uint32 operation = mRandom() % 16;
		switch (operation)
		{
		case 0: case 1: case 2: case 3:
			{
				// Add a new body or one that was removed
				Body *body;
				if (!mFree.empty() && mRandom() % 2 == 0)
				{
					body = mFree.back();
					mFree.pop_back();
				}
				else
					body = NewBody();
				bool added;
				if (operation == 0)
				{
					uint32 index = mRandom() % (mMaxBodies + 2), sequence_number = mRandom() % 256;
					added = mBodies.AddBodyWithCustomID(body, BodyID(index, uint8(sequence_number)));
				}
				else
					added = mBodies.AddBody(body);
				HashCombine(ioHash, uint32(added));
				HashCombine(ioHash, body->GetID().GetIndexAndSequenceNumber());
				if (!added)
					mFree.push_back(body);
			}
			break;

		case 4: case 5: case 6:
			{
				// Into the world
				BodyID id = Pick(false);
				if (!id.IsInvalid())
				{
					mBodies.GetBody(id).SetInBroadPhaseInternal(true);
					if (operation != 4)
						mBodies.ActivateBodies(&id, 1);
				}
			}
			break;

		case 7:
			{
				// Out of the world
				BodyID id = Pick(true);
				if (!id.IsInvalid())
				{
					mBodies.DeactivateBodies(&id, 1);
					mBodies.GetBody(id).SetInBroadPhaseInternal(false);
				}
			}
			break;

		case 8: case 9:
			{
				// Remove or destroy a few bodies
				Array<BodyID> ids;
				for (uint32 n = 1 + mRandom() % 3; n > 0; --n)
				{
					BodyID id = Pick(false);
					if (!id.IsInvalid() && std::find(ids.begin(), ids.end(), id) == ids.end())
						ids.push_back(id);
				}
				if (operation == 8)
				{
					Array<Body *> bodies(ids.size());
					mBodies.RemoveBodies(ids.data(), int(ids.size()), bodies.data());
					for (Body *b : bodies)
						mFree.push_back(b);
				}
				else
					mBodies.DestroyBodies(ids.data(), int(ids.size()));
			}
			break;

		case 10: case 11:
			{
				Array<BodyID> ids = PickMany();
				mBodies.ActivateBodies(ids.data(), int(ids.size()));
			}
			break;

		case 12:
			{
				Array<BodyID> ids = PickMany();
				mBodies.DeactivateBodies(ids.data(), int(ids.size()));
			}
			break;

		case 13:
			{
				BodyID id = Pick(true);
				EMotionQuality quality = mRandom() % 2 == 0? EMotionQuality::Discrete : EMotionQuality::LinearCast;
				if (!id.IsInvalid())
					mBodies.SetMotionQuality(mBodies.GetBody(id), quality);
			}
			break;

		case 14:
			{
				BodyID id = Pick(mRandom() % 2 == 0);
				if (!id.IsInvalid())
					mBodies.InvalidateContactCacheForBody(mBodies.GetBody(id));
			}
			break;

		case 15:
			if (mRandom() % 4 == 0)
				mBodies.ValidateContactCacheForAllBodies();
			break;
		}
	}

	void		HashState(uint64 &ioHash)
	{
		BodyIDVector ids;
		mBodies.GetBodyIDs(ids);
		HashCombine(ioHash, uint32(mBodies.GetNumBodies()));
		for (BodyID id : ids)
		{
			const Body &body = mBodies.GetBody(id);
			HashCombine(ioHash, id.GetIndexAndSequenceNumber());
			HashCombine(ioHash, body.GetUserData());
			HashCombine(ioHash, uint32(body.IsCollisionCacheInvalid()));
			HashCombine(ioHash, body.GetMotionPropertiesUnchecked() == nullptr? Body::cInactiveIndex : body.GetIndexInActiveBodiesInternal());
		}
		mBodies.GetActiveBodies(EBodyType::RigidBody, ids);
		HashCombine(ioHash, uint32(ids.size()));
		for (BodyID id : ids)
			HashCombine(ioHash, id.GetIndexAndSequenceNumber());
		HashCombine(ioHash, mBodies.GetNumActiveCCDBodies());
		HashCombine(ioHash, mListener.mHash);
	}

	void		PushStats(Out &o)
	{
		BodyManager::BodyStats s = mBodies.GetBodyStats();
		o(s.mNumBodies, s.mMaxBodies, s.mNumBodiesStatic, s.mNumBodiesDynamic, s.mNumActiveBodiesDynamic, s.mNumBodiesKinematic, s.mNumActiveBodiesKinematic, s.mNumSoftBodies, s.mNumActiveSoftBodies);
	}

	std::mt19937 mRandom;
	uint32		mMaxBodies;
	Layers		mLayers;
	Listener	mListener;
	RefConst<Shape> mShape = new BoxShape(Vec3(0.5f, 1.0f, 2.0f));
	BodyManager	mBodies;
	Array<Body *> mFree;
	uint64		mNumCreated = 0;
};

/// The IDs, the active list and the calls of the listener. The small managers are often full, and their sequence numbers wrap.
void sScript(In &i, Out &o)
{
	uint32 seed = i.Bits();
	static constexpr uint32 cSizes[] = { 0, 1, 3, 20, 200 };
	World world(seed, cSizes[i.Int(0, 4)]);
	for (int part = 0; part < 8; ++part)
	{
		uint64 hash = 0;
		for (int n = 0; n < 500; ++n)
		{
			world.Operation(hash);
			world.HashState(hash);
		}
		o(hash);
	}
	world.PushStats(o);
}

void sPushBytes(Out &o, const std::string &inData)
{
	o(uint32(inData.size()));
	for (size_t b = 0; b < inData.size(); b += 4)
	{
		uint32 word = 0;
		for (size_t j = b; j < min(b + 4, inData.size()); ++j)
			word |= uint32(uint8(inData[j])) << (8 * (j - b));
		o(word);
	}
}

/// The bytes of a saved state, and the lists after it is restored
void sState(In &i, Out &o)
{
	World world(i.Bits(), 8);
	bool use_filter = i.Int(0, 1) != 0;
	uint64 hash = 0;
	for (int n = 0; n < 200; ++n)
		world.Operation(hash);
	EvenFilter filter;
	StateRecorderImpl saved;
	world.mBodies.SaveState(saved, use_filter? &filter : nullptr);
	sPushBytes(o, saved.GetData());

	// Other bodies are active and they move
	for (int n = 0; n < 10; ++n)
	{
		BodyID id = world.Pick(true);
		bool activate = world.mRandom() % 2 == 0;
		if (id.IsInvalid())
			continue;
		if (activate)
			world.mBodies.ActivateBodies(&id, 1);
		else
			world.mBodies.DeactivateBodies(&id, 1);
		Body &body = world.mBodies.GetBody(id);
		if (body.IsActive())
			body.SetLinearVelocity(Vec3(1, 2, 3));
	}
	o(world.mBodies.RestoreState(saved));
	hash = 0;
	world.HashState(hash);
	StateRecorderImpl again;
	world.mBodies.SaveState(again, use_filter? &filter : nullptr);
	o(hash, again.IsEqual(saved));

	// One body
	BodyID id = world.Pick(true);
	if (!id.IsInvalid())
	{
		Body &body = world.mBodies.GetBody(id);
		StateRecorderImpl one;
		world.mBodies.SaveBodyState(body, one);
		sPushBytes(o, one.GetData());
		if (body.IsActive())
			world.mBodies.DeactivateBodies(&id, 1);
		else
			world.mBodies.ActivateBodies(&id, 1);
		world.mBodies.RestoreBodyState(body, one);
		hash = 0;
		world.HashState(hash);
		o(hash);
	}
}

/// The number of locks
void sLocks(In &i, Out &o)
{
	Layers layers;
	BodyManager bodies;
	bodies.Init(1, uint(i.Int(1, 140)), layers);
	o(CountBits(uint32(bodies.GetAllBodiesMutexMask())) + CountBits(uint32(bodies.GetAllBodiesMutexMask() >> 32)));
}

Register sBodyIDs("physics.body_ids", {
	{ "script", sScript },
	{ "state", sState },
	{ "locks", sLocks },
});

}
