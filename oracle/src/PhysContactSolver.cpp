// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <mutex>
#include <shared_mutex>
#include <condition_variable>
#include <thread>
#include <iostream>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/StateRecorderImpl.h>

// To do the parts of a step one by one
#define private public
#include <Jolt/Physics/PhysicsSystem.h>
#undef private
#include <Jolt/Physics/Constraints/CalculateSolverSteps.h>
#include <Jolt/Physics/PhysicsUpdateContext.h>

using Manager = ContactConstraintManager;

namespace {

/// The golden file holds only the seed, because the script needs thousands of numbers
struct Script
{
	uint32		operator () (uint32 inMax)			{ mSeed = mSeed * 1664525 + 1013904223; return (mSeed >> 8) % inMax; }
	float		F(float inMin, float inMax)			{ return inMin + (inMax - inMin) * (float((*this)(1 << 24)) / 16777216.0f); }
	Vec3		V(float inMax)						{ float x = F(-inMax, inMax), y = F(-inMax, inMax), z = F(-inMax, inMax); return Vec3(x, y, z); }
	Vec3		Dir()								{ if ((*this)(3) == 0) return Vec3::sAxisY(); Vec3 v = V(1); return v.LengthSq() > 0.01f? v.Normalized() : Vec3::sAxisX(); }

	uint32		mSeed;
};

struct Layers final : BroadPhaseLayerInterface
{
	uint		GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override			{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

/// Records the calls and changes the settings
struct Listener final : ContactListener
{
	void		Ids(uint32 inKind, const Body &inBody1, const Body &inBody2, const SubShapeID &inID1, const SubShapeID &inID2)
	{
		mLog(inKind, inBody1.GetID().GetIndexAndSequenceNumber(), inID1.GetValue(), inBody2.GetID().GetIndexAndSequenceNumber(), inID2.GetValue());
	}

	void		Contact(uint32 inKind, const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings)
	{
		Ids(inKind, inBody1, inBody2, inManifold.mSubShapeID1, inManifold.mSubShapeID2);
		mLog(inManifold.mBaseOffset, inManifold.mWorldSpaceNormal, inManifold.mPenetrationDepth, inBody1.IsActive(), inBody2.IsActive());
		for (Vec3 v : inManifold.mRelativeContactPointsOn1)
			mLog(v);
		for (Vec3 v : inManifold.mRelativeContactPointsOn2)
			mLog(v);
		mLog(ioSettings.mCombinedFriction, ioSettings.mCombinedRestitution, ioSettings.mIsSensor);

		ioSettings.mReportContactSolved = mScript(2) != 0;
		switch (mScript(8))
		{
		case 0:
			ioSettings.mIsSensor = true;
			break;
		case 1:
			ioSettings.mCombinedFriction = mScript.F(0, 1);
			ioSettings.mCombinedRestitution = mScript.F(0, 1);
			break;
		case 2:
			ioSettings.mInvMassScale1 = 0.5f * float(mScript(4));
			ioSettings.mInvInertiaScale1 = 0.5f * float(mScript(4));
			ioSettings.mInvMassScale2 = 0.5f * float(mScript(4));
			ioSettings.mInvInertiaScale2 = 0.5f * float(mScript(4));
			break;
		case 3:
			ioSettings.mRelativeLinearSurfaceVelocity = mScript.V(1);
			ioSettings.mRelativeAngularSurfaceVelocity = mScript.V(1);
			break;
		}
	}

	void		OnContactAdded(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) override		{ Contact(0, inBody1, inBody2, inManifold, ioSettings); }
	void		OnContactPersisted(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) override	{ Contact(1, inBody1, inBody2, inManifold, ioSettings); }

	void		OnContactSolved(const Body &inBody1, const Body &inBody2, const SolvedContactManifold &inManifold) override
	{
		Ids(2, inBody1, inBody2, inManifold.mSubShapeID1, inManifold.mSubShapeID2);
		mLog(inManifold.mFrictionPoint, inManifold.mWorldSpaceNormal, inManifold.mLinearImpulse, inManifold.mAngularImpulse1, inManifold.mAngularImpulse2);
		mLog(inManifold.mFrictionImpulse, inManifold.mAngularFrictionImpulse);
		for (Vec4 v : inManifold.mRelativeContactPoints)
			mLog(v);
	}

	void		OnContactRemoved(const SubShapeIDPair &inPair) override
	{
		mLog(3, inPair.GetBody1ID().GetIndexAndSequenceNumber(), inPair.GetSubShapeID1().GetValue(), inPair.GetBody2ID().GetIndexAndSequenceNumber(), inPair.GetSubShapeID2().GetValue());
	}

	Script		mScript;
	Out			mLog;
};

struct World
{
	/// With a scale the impulses overflow
	explicit	World(uint32 inSeed, float inVelocityScale = 1.0f) : mScript { inSeed }
	{
		// Sometimes too few
		uint32 max_pairs = mScript(4) == 0? 1 + mScript(12) : 128;
		uint32 max_contacts = mScript(4) == 0? 1 + mScript(20) : 256;
		mSystem.Init(16, 0, max_pairs, max_contacts, mLayers, mObjectVsBroadPhase, mObjectPairs);
		mSystem.SetGravity(mScript.V(10));
		mListener.mScript.mSeed = mScript(1 << 24);
		if (mScript(4) != 0)
			mSystem.SetContactListener(&mListener);
		if (mScript(3) == 0)
		{
			// They depend on the order of the bodies
			mSystem.SetCombineFriction([](const Body &inBody1, const SubShapeID &inID1, const Body &inBody2, const SubShapeID &inID2) { return inBody1.GetFriction() + 0.25f * inBody2.GetFriction() + 0.125f * float(inID1.GetValue() & 1) + 0.0625f * float(inID2.GetValue() & 1); });
			mSystem.SetCombineRestitution([](const Body &inBody1, const SubShapeID &, const Body &inBody2, const SubShapeID &) { return inBody1.GetRestitution() + 0.25f * inBody2.GetRestitution(); });
		}

		// Slow bodies use the contacts of the last step
		float speed = mScript(2) == 0? 0.01f : 3.0f;
		float offset = mScript(2) == 0? 0.0f : 1000.0f;
		mDepth = speed == 3.0f? 0.05f : 0.02f;
		mNumBodies = 2 + mScript(7);
		BodyInterface &bi = mSystem.GetBodyInterface();
		for (uint32 b = 0; b < mNumBodies; ++b)
		{
			Vec3 half_extent = Vec3::sReplicate(1) + mScript.V(0.5f);
			Vec3 position = Vec3::sReplicate(offset) + mScript.V(2);
			Vec3 axis = mScript.Dir();
			Quat rotation = mScript(4) == 0? Quat::sIdentity() : Quat::sRotation(axis, mScript.F(-3, 3));
			uint32 kind = mScript(6);
			BodyCreationSettings s(new BoxShape(half_extent), RVec3(position), rotation, kind == 0? EMotionType::Static : kind == 1? EMotionType::Kinematic : EMotionType::Dynamic, 0);
			s.mIsSensor = mScript(10) == 0;
			if (mScript(4) == 0)
				s.mAllowedDOFs = mScript(2) == 0? EAllowedDOFs(1 + mScript(63)) : EAllowedDOFs(8 * (1 + mScript(7))); // Without translation a point can have no mass
			s.mFriction = mScript(4) == 0? 0.0f : mScript.F(0, 1);
			s.mRestitution = mScript(2) == 0? 0.0f : mScript.F(0, 1);
			s.mGravityFactor = mScript(3) == 0? mScript.F(-1, 2) : 1.0f;
			if (mScript(4) == 0)
			{
				s.mNumVelocityStepsOverride = mScript(13);
				s.mNumPositionStepsOverride = mScript(5);
			}
			s.mLinearVelocity = mScript.V(speed);
			s.mAngularVelocity = mScript.V(speed);
			if (kind == 1 && mScript(2) == 0)
			{
				// Only the rotation makes the pair in the cache too old
				s.mLinearVelocity = Vec3::sZero();
				s.mAngularVelocity = mScript.V(3);
			}
			if (inVelocityScale != 1.0f)
			{
				s.mLinearVelocity *= inVelocityScale;
				s.mAngularVelocity *= inVelocityScale;
				s.mMaxLinearVelocity = s.mMaxAngularVelocity = 1.0e19f;
				s.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
				s.mMassPropertiesOverride.mMass = 1.0e22f;
				// Friction and a second iteration would make NaN of each infinite velocity
				s.mFriction = 0.0f;
				s.mNumVelocityStepsOverride = 1;
			}
			Vec3 force = mScript.V(100.0f);
			Body *body = bi.CreateBody(s);
			mBodies[b] = body;
			bi.AddBody(body->GetID(), mScript(4) == 0? EActivation::DontActivate : EActivation::Activate);
			if (body->IsDynamic())
				body->AddForce(force);
		}

		mContext.mPhysicsSystem = &mSystem;
		mContext.mTempAllocator = &mTemp;
		mContext.mBodyManager = &mSystem.mBodyManager;
		mContext.mIslandBuilder = &mSystem.mIslandBuilder;
		mManager.PrepareConstraintBuffer(&mContext);
	}

				~World()							{ mManager.FinishConstraintBuffer(); }

	/// Contact m of bodies a and b, where a < b. The points move with body a.
	ContactManifold Manifold(uint32 inA, uint32 inB, uint32 inM, bool inSwap)
	{
		const Body &body = *mBodies[inA];
		Script p { (inA * 16 + inB) * 1000003 + inM * 7919 };
		p(2);
		Mat44 rotation = Mat44::sRotation(body.GetRotation());
		ContactManifold m;
		m.mWorldSpaceNormal = rotation.Multiply3x3(p.Dir()).Normalized();
		m.mPenetrationDepth = p.F(p(4) == 0? -0.1f : -0.02f, mDepth);
		m.mBaseOffset = body.GetCenterOfMassPosition() + p.V(1);
		m.mSubShapeID1.SetValue(p(2) << 16 | inM);
		m.mSubShapeID2.SetValue(p(3) - 1);
		Vec3 com = Vec3(body.GetCenterOfMassPosition() - m.mBaseOffset);
		for (uint32 k = 0, n = 1 + p(4); k < n; ++k)
		{
			Vec3 local = p.V(1);
			// Too far from the old point
			if (k == 0)
				local += float(mChanges[inA][inB]) * Vec3::sReplicate(0.0625f);
			Vec3 on1 = com + rotation.Multiply3x3(local);
			m.mRelativeContactPointsOn1.push_back(on1);
			m.mRelativeContactPointsOn2.push_back(on1 - m.mPenetrationDepth * m.mWorldSpaceNormal);
		}
		return inSwap? m.SwapShapes() : m;
	}

	void		Contacts(Manager::ContactAllocator (&ioAllocators)[2])
	{
		for (uint32 a = 0; a < mNumBodies; ++a)
			for (uint32 b = a + 1; b < mNumBodies; ++b)
			{
				if (mScript(3) == 0 || (mBodies[a]->IsStatic() && mBodies[b]->IsStatic()))
					continue;
				Manager::ContactAllocator &allocator = ioAllocators[mScript(2)];
				bool swap = mScript(2) != 0;
				Body &body1 = *mBodies[swap? b : a], &body2 = *mBodies[swap? a : b];
				if (mScript(4) != 0)
				{
					bool handled = false;
					mManager.GetContactsFromCache(allocator, body1, body2, handled);
					mLog(handled);
					if (handled)
						continue;
				}
				Manager::BodyPairHandle pair = mManager.AddBodyPair(allocator, body1, body2);
				mLog(pair != nullptr);
				if (pair == nullptr)
					continue;
				if (mScript(4) == 0)
					++mChanges[a][b];
				bool link = true;
				for (uint32 m = 0, n = 1 + mScript(3); m < n; ++m)
					mManager.AddContactConstraint(allocator, link, pair, body1, body2, Manifold(a, b, m, swap));
				mLog(link);
			}
	}

	void		Ccd(Manager::ContactAllocator &ioAllocator)
	{
		for (uint32 n = mScript(4); n > 0; --n)
		{
			uint32 a = mScript(mNumBodies), b = mScript(mNumBodies);
			bool swap = b < a;
			const Body &body1 = *mBodies[a], &body2 = *mBodies[b];
			if (a == b || body1.IsSensor() || body2.IsSensor())
				continue;
			ContactSettings s;
			mManager.OnCCDContactAdded(ioAllocator, body1, body2, Manifold(swap? b : a, swap? a : b, mScript(4), swap), s);
			mLog(s.mCombinedFriction, s.mCombinedRestitution, s.mIsSensor, s.mInvMassScale1, s.mInvInertiaScale1, s.mInvMassScale2, s.mInvInertiaScale2);
		}
	}

	/// The number of words and a hash
	void		Hash(Out &o, Out &ioLog)
	{
		o(uint32(ioLog.mWords.size()), HashBytes(ioLog.mWords.data(), uint(ioLog.mWords.size() * sizeof(uint32))));
		ioLog.mWords.clear();
	}

	void		Step(Out &o)
	{
		mContext.mStepDeltaTime = mScript(2) == 0? 1.0f / 60.0f : 1.0f / 30.0f;
		float ratio = mScript(2) == 0? 1.0f : 0.5f;
		mScript(3); // Rust: the size of the batches
		BodyManager &bm = mSystem.mBodyManager;
		IslandBuilder &islands = mSystem.mIslandBuilder;
		islands.PrepareContactConstraints(mManager.GetMaxConstraints(), &mTemp);

		Manager::ContactAllocator allocators[] = { mManager.GetContactAllocator(), mManager.GetContactAllocator() };
		Contacts(allocators);
		uint32 num_contacts = mManager.GetNumConstraints();
		mLog(num_contacts);
		Hash(o, mLog);
		Hash(o, mListener.mLog);

		// The islands, their contacts in order, and what the solver does
		islands.Finalize(bm.GetActiveBodiesUnsafe(EBodyType::RigidBody), bm.GetNumActiveBodies(EBodyType::RigidBody), num_contacts, &mTemp);
		uint32 num_islands = islands.GetNumIslands();
		std::vector<std::pair<uint32 *, uint32 *>> contacts(num_islands);
		std::vector<uint32> position_steps(num_islands);
		for (uint32 i = 0; i < num_islands; ++i)
		{
			uint32 *begin = nullptr, *end = nullptr;
			islands.GetContactsInIsland(i, begin, end);
			contacts[i] = { begin, end };
			if (begin == end)
				continue;
			mManager.ConstraintIdxToConstraintOffset(begin, end);
			mManager.SortContacts(begin, end);
			for (const uint32 *c = begin; c < end; ++c)
			{
				const Body *body1, *body2;
				mManager.GetAffectedBodies(*c, body1, body2);
				mLog(body1->GetID().GetIndexAndSequenceNumber(), body2->GetID().GetIndexAndSequenceNumber(), reinterpret_cast<const Manager::ContactConstraintBase *>(mManager.mConstraints + *c)->mSortKey);
			}
			CalculateSolverSteps steps(mSystem.GetPhysicsSettings());
			mManager.WarmStartVelocityConstraints(begin, end, ratio, steps);
			steps.Finalize();
			position_steps[i] = steps.GetNumPositionSteps();
			mLog(steps.GetNumVelocitySteps(), steps.GetNumPositionSteps(), steps.GetNumOnContactSolvedCallbacks());
			uint32 num_steps = 0;
			while (num_steps < steps.GetNumVelocitySteps() && mManager.SolveVelocityConstraints(begin, end))
				++num_steps;
			mLog(num_steps);
			mManager.StoreAppliedImpulses(begin, end);
			if (steps.GetNumOnContactSolvedCallbacks() > 0)
				mManager.ReportContactsSolved(begin, end, steps.GetNumOnContactSolvedCallbacks());
		}
		Hash(o, mLog);
		Hash(o, mListener.mLog);
		for (uint32 b = 0; b < mNumBodies; ++b)
			mLog(mBodies[b]->GetLinearVelocity(), mBodies[b]->GetAngularVelocity(), mBodies[b]->IsActive());
		Hash(o, mLog);

		if (mResetVelocities)
			for (uint32 b = 0; b < mNumBodies; ++b)
				if (!mBodies[b]->IsStatic())
				{
					mBodies[b]->SetLinearVelocity(Vec3::sZero());
					mBodies[b]->SetAngularVelocity(Vec3::sZero());
				}

		Manager::ContactAllocator ccd = mManager.GetContactAllocator();
		Ccd(ccd);
		Hash(o, mLog);
		Hash(o, mListener.mLog);

		for (uint32 b = 0; b < mNumBodies; ++b)
			if (mBodies[b]->IsActive())
			{
				// Or the velocities of some worlds grow to NaN
				mBodies[b]->GetMotionProperties()->ClampLinearVelocity();
				mBodies[b]->GetMotionProperties()->ClampAngularVelocity();
				mBodies[b]->AddRotationStep(mBodies[b]->GetAngularVelocity() * mContext.mStepDeltaTime);
				mBodies[b]->AddPositionStep(mBodies[b]->GetLinearVelocity() * mContext.mStepDeltaTime);
			}
		for (uint32 i = 0; i < num_islands; ++i)
		{
			uint32 num_steps = 0;
			while (num_steps < position_steps[i] && mManager.SolvePositionConstraints(contacts[i].first, contacts[i].second))
				++num_steps;
			mLog(num_steps);
		}
		for (uint32 b = 0; b < mNumBodies; ++b)
			mLog(mBodies[b]->GetCenterOfMassPosition(), mBodies[b]->GetRotation());
		Hash(o, mLog);
		islands.ResetIslands(&mTemp);

		uint32 num_body_pairs = 0, num_manifolds = 0;
		for (const Manager::ContactAllocator *a : { &allocators[0], &allocators[1], &ccd })
		{
			o(a->mNumBodyPairs, a->mNumManifolds, uint32(a->mErrors));
			num_body_pairs += a->mNumBodyPairs;
			num_manifolds += a->mNumManifolds;
		}
		mManager.FinalizeContactCacheAndCallContactPointRemovedCallbacks(num_body_pairs, num_manifolds);
		mManager.RecycleConstraintBuffer();
		Hash(o, mListener.mLog);
		for (uint32 a = 0; a < mNumBodies; ++a)
			for (uint32 b = 0; b < mNumBodies; ++b)
				mLog(mManager.WereBodiesInContact(mBodies[a]->GetID(), mBodies[b]->GetID()));
		StateRecorderImpl recorder;
		mManager.SaveState(recorder, nullptr);
		std::string data = recorder.GetData();
		// The sign of a NaN differs per CPU and compiler. The floats are not aligned
		for (size_t at = 0; (at = data.find(std::string("\0\0\xc0\xff", 4), at)) != std::string::npos; at += 4)
			data[at + 3] = 0x7f;
		mLog(uint32(data.size()), HashBytes(data.data(), uint(data.size())));
		Hash(o, mLog);

		// Sometimes a body falls asleep
		uint32 sleep = mScript(2 * mNumBodies);
		if (sleep < mNumBodies && !mBodies[sleep]->IsStatic())
			bm.DeactivateBodies(&mBodies[sleep]->GetID(), 1);
	}

	Script		mScript;
	Listener	mListener;
	Layers		mLayers;
	ObjectVsBroadPhaseLayerFilter mObjectVsBroadPhase;
	ObjectLayerPairFilter mObjectPairs;
	PhysicsSystem mSystem;
	Manager &	mManager = mSystem.mContactManager;
	TempAllocatorMalloc mTemp;
	PhysicsUpdateContext mContext { mTemp };
	Out			mLog;
	float		mDepth;
	bool		mResetVelocities = false; ///< After the solver, because the asserts of Jolt forbid velocities that are not finite
	uint32		mNumBodies;
	Body *		mBodies[8];
	uint32		mChanges[8][8] = {};
};

} // namespace

static void sSteps(In &i, Out &o)
{
	uint32 seed = i.Bits();
	int num_steps = i.Int(1, 6);
	for (uint32 w = 0; w < 32; ++w)
	{
		Out log;
		World world(seed + w * 0x9e3779b9);
		for (int n = 0; n < num_steps; ++n)
			world.Step(log);
		// Only a hash for the other worlds, to find rare errors with a small file
		if (w == 0)
			for (uint32 v : log.mWords)
				o(v);
		else
			o(HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
	}
}

/// A world whose velocities grow to NaN in the third step, also with the sign bit. This is too rare for random worlds
static void sNotANumber(In &i, Out &o)
{
	uint32 seed = 0x8108556f;
	sPush(i.mWords, seed);
	World world(seed);
	Out log;
	for (int n = 0; n < 3; ++n)
	{
		log.mWords.clear();
		world.mResetVelocities = n == 2;
		world.Step(log);
	}
	o(HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
}

/// Impulses that become infinite
static void sOverflow(In &i, Out &o)
{
	uint32 seed = i.Bits();
	float scale = i.Range(1.0e16f, 1.0e18f);
	auto run = [&o](uint32 inSeed, float inScale) {
		World world(inSeed, inScale);
		world.mResetVelocities = true;
		Out log;
		world.Step(log);
		o(HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
	};
	for (uint32 w = 0; w < 8; ++w)
		run(seed + w * 0x9e3779b9, scale);

	// Friction with mass only in direction 2, then only in direction 1: the impulse of the other direction is
	// 0 * infinity. This is rare
	for (auto [rare_seed, scale_bits] : { std::pair<uint32, uint32>(0xf9b66cfb, 0x5d12c8d9), std::pair<uint32, uint32>(0x34c7ef95, 0x5d036cb0) })
	{
		float rare_scale = BitCast<float>(scale_bits);
		sPush(i.mWords, rare_seed);
		sPush(i.mWords, rare_scale);
		run(rare_seed, rare_scale);
	}
}

static Register sContactSolver("physics.contact_solver", {
	{ "steps", sSteps },
	{ "not_a_number", sNotANumber },
	{ "overflow", sOverflow },
});
