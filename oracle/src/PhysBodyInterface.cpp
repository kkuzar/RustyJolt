// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuadTree.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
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

class Filter : public BroadPhaseLayerFilter, public ObjectLayerFilter
{
public:
	explicit	Filter(uint32 inExcluded)										: mExcluded(inExcluded) { }

	bool		ShouldCollide(BroadPhaseLayer inLayer) const override			{ return uint32(BroadPhaseLayer::Type(inLayer)) != mExcluded % 6; }
	bool		ShouldCollide(ObjectLayer inLayer) const override				{ return uint32(inLayer) != mExcluded % 11; }

	uint32		mExcluded;
};

/// Bodies in a broad phase with random calls of the interface. Rust does the same calls in the same order.
struct World
{
				World(uint32 inSeed, bool inNoLock) : mRandom(inSeed), mLocking(mBodies), mNoLock(mBodies)
	{
		mBodies.Init(12, 4, mLayers);
		mBodies.SetBodyActivationListener(&mListener);
		mBroadPhase.Init(&mBodies, mLayers);
		BodyLockInterface &lock = mLocking, &no_lock = mNoLock;
		mInterface.Init(inNoLock? no_lock : lock, mBodies, mBroadPhase);
	}

	float		Range(float inMin, float inMax)									{ return inMin + (inMax - inMin) * (float(mRandom() >> 8) * 0x1p-24f); }
	Vec3		Range3(float inMin, float inMax)								{ float x = Range(inMin, inMax), y = Range(inMin, inMax), z = Range(inMin, inMax); return Vec3(x, y, z); }

	/// Often 0 or so small that it does not activate a body
	Vec3		RandomVector()
	{
		uint32 r = mRandom() % 8;
		Vec3 v = Range3(-10, 10);
		return r < 2? Vec3::sZero() : r == 2? 1.0e-8f * v : v;
	}

	Quat		RandomRotation()
	{
		float x = Range(0.1f, 1), y = Range(-1, 1), z = Range(-1, 1), w = Range(-1, 1);
		return Quat(x, y, z, w).Normalized();
	}

	BodyCreationSettings Settings()
	{
		uint32 r = mRandom();
		RVec3 position(Range3(-5, 5));
		Quat rotation = RandomRotation();
		BodyCreationSettings settings(mShapes[(r >> 3) % 3], position, rotation, EMotionType(min((r >> 5) % 4, 2U)), ObjectLayer((r >> 7) % 8));
		settings.mAllowDynamicOrKinematic = (r >> 10) % 2 == 0;
		settings.mIsSensor = (r >> 11) % 4 == 0;
		settings.mAllowSleeping = (r >> 13) % 4 != 0;
		settings.mMotionQuality = (r >> 15) % 2 == 0? EMotionQuality::Discrete : EMotionQuality::LinearCast;
		settings.mUserData = r;
		return settings;
	}

	const Body *Get(BodyID inID) const											{ return static_cast<const BodyManager &>(mBodies).TryGetBody(inID); }
	bool		InWorld(BodyID inID) const										{ const Body *body = Get(inID); return body != nullptr && body->IsInBroadPhase(); }

	/// A new body, one that was destroyed, or the invalid ID
	BodyID		Pick()
	{
		uint32 r = mRandom();
		return mIDs.empty() || r % 32 == 0? BodyID() : mIDs[mIDs.size() - 1 - (r >> 5) % min(uint32(mIDs.size()), 16U)];
	}

	/// Different bodies in or not in the world
	Array<BodyID> PickMany(bool inInWorld)
	{
		Array<BodyID> ids;
		for (uint32 n = mRandom() % 6; n > 0; --n)
		{
			BodyID id = Pick();
			if (Get(id) != nullptr && InWorld(id) == inInWorld && std::find(ids.begin(), ids.end(), id) == ids.end())
				ids.push_back(id);
		}
		return ids;
	}

	void		HashIDs(const Array<BodyID> &inIDs)
	{
		for (BodyID id : inIDs)
			HashCombine(mHash, id.GetIndexAndSequenceNumber());
	}

	void		Created(BodyID inID)
	{
		HashCombine(mHash, inID.GetIndexAndSequenceNumber());
		if (!inID.IsInvalid())
			mIDs.push_back(inID);
	}

	void		Operation()
	{
		uint32 operation = mRandom() % 53, k = mRandom();
		BodyID id = Pick();
		Vec3 v1 = RandomVector(), v2 = RandomVector();
		RVec3 p(Range3(-5, 5));
		Quat q = RandomRotation();
		float f = Range(0, 20);
		bool b = mRandom() % 2 == 0;
		EActivation activation = mRandom() % 2 == 0? EActivation::Activate : EActivation::DontActivate;
		const Body *body = Get(id);
		bool in_world = InWorld(id);
		BodyInterface &bi = mInterface;

		// C++ only asserts that a body that is activated is in the world
		if (((operation >= 30 && operation <= 37) || operation == 10) && body != nullptr && !in_world)
			return;

		switch (operation)
		{
		case 0:
			{
				const Body *created = bi.CreateBody(Settings());
				Created(created == nullptr? BodyID() : created->GetID());
			}
			break;
		case 1:		Created(bi.CreateAndAddBody(Settings(), activation)); break;
		case 2:
			if (body != nullptr && !in_world)
				bi.DestroyBody(id);
			break;
		case 3:
			if (body != nullptr && !in_world)
			{
				Body *unassigned = bi.UnassignBodyID(id);
				bi.AssignBodyID(unassigned);
				Created(unassigned->GetID());
			}
			break;
		case 4:
			{
				BodyID custom(k % 12, uint8(k >> 8));
				Created(bi.CreateBodyWithID(custom, Settings()) == nullptr? BodyID() : custom);
			}
			break;
		case 5: case 6: case 51: case 52:
			if (!in_world)
				bi.AddBody(id, activation);
			break;
		case 7:		bi.RemoveBody(id); break;
		case 8:
			{
				Array<BodyID> ids = PickMany(false);
				BodyInterface::AddState state = bi.AddBodiesPrepare(ids.data(), int(ids.size()));
				if (k % 4 == 0)
					bi.AddBodiesAbort(ids.data(), int(ids.size()), state);
				else
					bi.AddBodiesFinalize(ids.data(), int(ids.size()), state, activation);
				HashIDs(ids);
			}
			break;
		case 9:
			{
				Array<BodyID> ids = PickMany(true);
				bi.RemoveBodies(ids.data(), int(ids.size()));
			}
			break;
		case 10:	bi.ActivateBody(id); break;
		case 11:	bi.DeactivateBody(id); break;
		case 12:	{ Array<BodyID> ids = PickMany(true); bi.ActivateBodies(ids.data(), int(ids.size())); } break;
		case 13:	{ Array<BodyID> ids = PickMany(true); bi.DeactivateBodies(ids.data(), int(ids.size())); } break;
		case 14:
			{
				Filter filter(k);
				bi.ActivateBodiesInAABox(AABox(Vec3(p) - Vec3::sReplicate(2), Vec3(p) + Vec3::sReplicate(2)), filter, filter);
			}
			break;
		case 15:
			// It writes to a null pointer for a static body
			if (body == nullptr || !body->IsStatic())
				bi.ResetSleepTimer(id);
			break;
		case 16:	bi.SetShape(id, mShapes[k % 3], b, activation); break;
		case 17:	bi.NotifyShapeChanged(id, 0.1f * v1, b, activation); break;
		case 18:	bi.SetObjectLayer(id, ObjectLayer(k % 8)); break;
		case 19:	bi.SetPositionAndRotation(id, p, q, activation); break;
		case 20:
			{
				// The same, almost the same, or another place
				RVec3 position = bi.GetPosition(id);
				Quat rotation = bi.GetRotation(id);
				if (k % 4 == 1)
					position += RVec3(Vec3(1.0e-5f, 0, 0));
				else if (k % 4 == 2)
					rotation = q;
				bi.SetPositionAndRotationWhenChanged(id, k % 4 == 3? p : position, rotation, activation);
			}
			break;
		case 21:	bi.SetPosition(id, p, activation); break;
		case 22:	bi.SetRotation(id, q, activation); break;
		case 23:
			if (body == nullptr || !body->IsStatic())
			{
				if (b)
					bi.MoveKinematic(id, p, q, 0.1f + f);
				else // Does not move
				{
					RVec3 position = bi.GetPosition(id);
					Quat rotation = bi.GetRotation(id);
					bi.MoveKinematic(id, position, rotation, 0.1f + f);
				}
			}
			break;
		case 24:	bi.SetLinearAndAngularVelocity(id, v1, v2); break;
		case 25:	bi.SetLinearVelocity(id, v1); break;
		case 26:	bi.AddLinearVelocity(id, v1); break;
		case 27:	bi.AddLinearAndAngularVelocity(id, v1, v2); break;
		case 28:	bi.SetAngularVelocity(id, v1); break;
		case 29:	bi.SetPositionRotationAndVelocity(id, p, q, v1, v2); break;
		case 30:	bi.AddForce(id, v1, activation); break;
		case 31:	bi.AddForce(id, v1, p, activation); break;
		case 32:	bi.AddTorque(id, v1, activation); break;
		case 33:	bi.AddForceAndTorque(id, v1, v2, activation); break;
		case 34:	bi.AddImpulse(id, v1); break;
		case 35:	bi.AddImpulse(id, v1, p); break;
		case 36:	bi.AddAngularImpulse(id, v1); break;
		case 37:	o_bool(bi.ApplyBuoyancyImpulse(id, p, Vec3::sAxisY(), 1.0f + f, 0.5f, 0.1f, v1, Vec3(0, -9.81f, 0), 0.01f)); break;
		case 38:
			{
				EMotionType type = EMotionType(k % 3);
				if (body == nullptr || type == EMotionType::Static || body->CanBeKinematicOrDynamic())
					bi.SetMotionType(id, type, activation);
			}
			break;
		case 39:	bi.SetMotionQuality(id, b? EMotionQuality::LinearCast : EMotionQuality::Discrete); break;
		case 40:	bi.SetRestitution(id, f); bi.SetFriction(id, 2.0f * f); break;
		case 41:	bi.SetGravityFactor(id, f); break;
		case 42:	bi.SetMaxLinearVelocity(id, f); break;
		case 43:	bi.SetMaxAngularVelocity(id, f); break;
		case 44:	bi.SetUseManifoldReduction(id, b); break;
		case 45:	bi.SetIsSensor(id, b); break;
		case 46:	bi.SetCollisionGroup(id, CollisionGroup(nullptr, k % 100, k % 7)); break;
		case 47:	bi.SetUserData(id, k); break;
		case 48:	bi.InvalidateContactCache(id); break;
		case 49:	mBroadPhase.Optimize(); break;
		case 50:
			// Time passes for the sleep timers
			if (k % 4 == 0)
				mBodies.ValidateContactCacheForAllBodies();
			for (Body *other : mBodies.GetBodies())
				if (BodyManager::sIsValidBodyPointer(other) && other->IsActive())
					other->UpdateSleepStateInternal(0.1f, 1000.0f, 1000.0f);
			break;
		}
	}

	void		o_bool(bool inV)												{ HashCombine(mHash, uint32(inV)); }

	/// All getters, also for a body that does not exist
	void		HashBody(BodyID inID)
	{
		const BodyInterface &bi = mInterface;
		const Body *body = Get(inID);
		Out o;
		RVec3 position;
		Quat rotation;
		bi.GetPositionAndRotation(inID, position, rotation);
		Vec3 linear, angular;
		bi.GetLinearAndAngularVelocity(inID, linear, angular);
		o(position, rotation, linear, angular, bi.GetPosition(inID), bi.GetRotation(inID), bi.GetCenterOfMassPosition(inID));
		o(bi.GetWorldTransform(inID), bi.GetCenterOfMassTransform(inID), bi.GetLinearVelocity(inID), bi.GetAngularVelocity(inID), bi.GetPointVelocity(inID, RVec3(1, 2, 3)));
		o(bi.IsAdded(inID), bi.IsActive(inID), uint32(bi.GetObjectLayer(inID)), uint32(bi.GetBodyType(inID)), uint32(bi.GetMotionType(inID)), uint32(bi.GetMotionQuality(inID)));
		o(bi.GetRestitution(inID), bi.GetFriction(inID), bi.GetGravityFactor(inID), bi.GetMaxLinearVelocity(inID), bi.GetMaxAngularVelocity(inID));
		o(bi.GetUseManifoldReduction(inID), bi.IsSensor(inID), bi.GetUserData(inID));
		o(bi.GetCollisionGroup(inID).GetGroupID(), bi.GetCollisionGroup(inID).GetSubGroupID());
		TransformedShape shape = bi.GetTransformedShape(inID);
		o(shape.mBodyID.GetIndexAndSequenceNumber());
		if (body != nullptr) // Else they are not initialized
			o(shape.mShapePositionCOM, shape.mShapeRotation);
		RefConst<Shape> actual = bi.GetShape(inID);
		uint32 number = 0;
		while (number < 3 && mShapes[number] != actual)
			++number;
		o(number, shape.mShape == actual, bi.GetMaterial(inID, SubShapeID()) == PhysicsMaterial::sDefault);
		if (body == nullptr || body->IsDynamic())
			o(bi.GetInverseInertia(inID));
		if (body != nullptr)
		{
			AABox bounds = body->GetWorldSpaceBounds();
			o(bounds.mMin, bounds.mMax, body->IsCollisionCacheInvalid(), body->GetMotionPropertiesUnchecked() == nullptr? Body::cInactiveIndex : body->GetIndexInActiveBodiesInternal());
			// Also the forces and the sleep timer
			StateRecorderImpl stream;
			mBodies.SaveBodyState(*body, stream);
			for (char c : stream.GetData())
				o(uint32(uint8(c)));
		}
		for (uint32 word : o.mWords)
			HashCombine(mHash, word);
	}

	void		HashAll()
	{
		AllHitCollisionCollector<CollideShapeBodyCollector> collector;
		mBroadPhase.CollideAABox(AABox(Vec3::sReplicate(-1000), Vec3::sReplicate(1000)), collector, BroadPhaseLayerFilter(), ObjectLayerFilter());
		HashIDs(collector.mHits);
		BodyIDVector ids;
		mBodies.GetActiveBodies(EBodyType::RigidBody, ids);
		HashIDs(ids);
		HashCombine(mHash, mBodies.GetNumActiveCCDBodies());
		HashCombine(mHash, mListener.mHash);
		mBodies.GetBodyIDs(ids);
		for (BodyID id : ids)
			HashBody(id);
		HashBody(Pick());
	}

	std::mt19937 mRandom;
	uint64		mHash = 0;
	Layers		mLayers;
	Listener	mListener;
	RefConst<Shape> mShapes[3] = { new BoxShape(Vec3(0.5f, 1.0f, 2.0f)), new SphereShape(1.5f), new BoxShape(Vec3(1.0f, 0.25f, 0.5f)) };
	BodyManager	mBodies;
	BodyLockInterfaceLocking mLocking;
	BodyLockInterfaceNoLock mNoLock;
	BroadPhaseQuadTree mBroadPhase;
	BodyInterface mInterface;
	Array<BodyID> mIDs;
};

void sScript(In &i, Out &o)
{
	uint32 seed = i.Bits();
	World world(seed, i.Int(0, 1) != 0);
	for (int n = 0; n < 1000; ++n)
	{
		world.Operation();
		world.HashAll();
		if (n % 20 == 19)
			o(world.mHash);
	}
}

Register sBodyInterface("physics.body_interface", {
	{ "script", sScript },
});

}
