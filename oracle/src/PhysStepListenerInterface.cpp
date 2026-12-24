// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// Two step listeners that change bodies, a character and a ragdoll without locks, as `tests/golden/step_listener.rs`

#include "Oracle.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Character/Character.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/PhysicsStepListener.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <Jolt/Skeleton/SkeletonPose.h>

namespace {

class Layers : public BroadPhaseLayerInterface, public ObjectVsBroadPhaseLayerFilter, public ObjectLayerPairFilter
{
public:
	uint			GetNumBroadPhaseLayers() const override					{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override	{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer & 1)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *	GetBroadPhaseLayerName(BroadPhaseLayer) const override	{ return ""; }
#endif
	bool			ShouldCollide(ObjectLayer, BroadPhaseLayer) const override { return true; }
	bool			ShouldCollide(ObjectLayer, ObjectLayer) const override	{ return true; }
};

constexpr int cNumBodies = 8;
constexpr int cNumSteps = 24;
/// Bodies apart from the others: one that sleeps and is activated, one that only the reset keeps awake, one that falls asleep
constexpr int cNumResting = 3;
constexpr float cDeltaTime = 1.0f / 60.0f;

/// The numbers that a listener uses in a step
struct Script
{
	uint32		Next()														{ mState = mState * 1664525u + 1013904223u; return mState >> 8; }
	float		Value()														{ return float(int(Next() % 201) - 100) * 0.01f; }
	Vec3		Value3()													{ float x = Value(), y = Value(), z = Value(); return Vec3(x, y, z); }

	uint32		mState;
};

class World
{
public:
	explicit	World(uint32 inSeed)
	{
		mSystem.Init(32, 0, 256, 256, mLayers, mLayers, mLayers);
		PhysicsSettings settings = mSystem.GetPhysicsSettings();
		settings.mStepListenersBatchSize = 1;
		settings.mStepListenerBatchesPerJob = 1;
		settings.mTimeBeforeSleep = 0.05f;
		mSystem.SetPhysicsSettings(settings);
		BodyInterface &bodies = mSystem.GetBodyInterface();
		bodies.CreateAndAddBody(BodyCreationSettings(new BoxShape(Vec3(20, 1, 20)), RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, 0), EActivation::DontActivate);
		RefConst<Shape> box = new BoxShape(Vec3::sReplicate(0.4f));
		for (int i = 0; i < cNumBodies; ++i)
		{
			BodyCreationSettings body(box, RVec3(Real(i % 4) * 0.9f - 1.4f, 0.4f + Real(i / 4) * 0.8f, 0), Quat::sIdentity(), i == 5? EMotionType::Kinematic : EMotionType::Dynamic, ObjectLayer(i % 4));
			body.mAllowDynamicOrKinematic = true;
			mBodies[i] = bodies.CreateAndAddBody(body, i % 3 == 0? EActivation::DontActivate : EActivation::Activate);
		}

		for (int i = 0; i < cNumResting; ++i)
			mResting[i] = bodies.CreateAndAddBody(BodyCreationSettings(box, RVec3(Real(5 + 2 * i), 0.4f, 0), Quat::sIdentity(), EMotionType::Dynamic, 0), i == 0? EActivation::DontActivate : EActivation::Activate);

		Ref<CharacterSettings> character = new CharacterSettings;
		character->mShape = new CapsuleShape(0.5f, 0.3f);
		character->mLayer = 1;
		mCharacter = new Character(character, RVec3(0, 0.9f, 1.5f), Quat::sIdentity(), 0, &mSystem);
		mCharacter->AddToPhysicsSystem(EActivation::Activate);

		Ref<Skeleton> skeleton = new Skeleton;
		skeleton->AddJoint("0");
		skeleton->AddJoint("1", 0);
		Ref<RagdollSettings> ragdoll = new RagdollSettings;
		ragdoll->mSkeleton = skeleton;
		ragdoll->mParts.resize(2);
		for (int i = 0; i < 2; ++i)
		{
			RagdollSettings::Part &part = ragdoll->mParts[i];
			static_cast<BodyCreationSettings &>(part) = BodyCreationSettings(new SphereShape(0.3f), RVec3(Real(i) * 0.7f - 1.0f, 1.0f, -1.5f), Quat::sIdentity(), EMotionType::Dynamic, 1);
			if (i > 0)
			{
				HingeConstraintSettings *hinge = new HingeConstraintSettings;
				hinge->mPoint1 = hinge->mPoint2 = RVec3(-0.65f, 1.0f, -1.5f);
				hinge->mHingeAxis1 = hinge->mHingeAxis2 = Vec3::sAxisZ();
				hinge->mNormalAxis1 = hinge->mNormalAxis2 = Vec3::sAxisX();
				part.mToParent = hinge;
			}
		}
		ragdoll->CalculateBodyIndexToConstraintIndex();
		ragdoll->CalculateConstraintIndexToBodyIdxPair();
		mRagdoll = ragdoll->CreateRagdoll(0, 0, &mSystem);
		mRagdoll->AddToPhysicsSystem(EActivation::Activate);
		mPose.SetSkeleton(skeleton);
		mSeed = inSeed;
	}

	~World()
	{
		mRagdoll->RemoveFromPhysicsSystem();
		mCharacter->RemoveFromPhysicsSystem();
	}

	/// One operation on a body through the interface without locks
	void		ChangeBody(BodyInterface &bi, BodyID inID, BodyID inOther, Script &ioScript, const PhysicsStepListenerContext &inContext, bool inMaySense)
	{
		uint32 kind = ioScript.Next() % 26;
		uint32 bits = ioScript.Next();
		Vec3 v = ioScript.Value3(), w = ioScript.Value3();
		EActivation activation = bits & 1? EActivation::Activate : EActivation::DontActivate;
		EMotionType motion = bi.GetMotionType(inID);
		RVec3 com = bi.GetCenterOfMassPosition(inID);
		switch (kind)
		{
		case 0:		bi.SetLinearVelocity(inID, v); break;
		case 1:		bi.AddLinearVelocity(inID, 0.2f * v); break;
		case 2:		bi.SetAngularVelocity(inID, v); break;
		case 3:		bi.SetLinearAndAngularVelocity(inID, v, w); break;
		case 4:		bi.AddLinearAndAngularVelocity(inID, 0.2f * v, 0.2f * w); break;
		case 5:		bi.AddForce(inID, 5000.0f * v, activation); break;
		case 6:		bi.AddForce(inID, 5000.0f * v, com + 0.2f * w, activation); break;
		case 7:		bi.AddTorque(inID, 500.0f * v, activation); break;
		case 8:		bi.AddForceAndTorque(inID, 5000.0f * v, 500.0f * w, activation); break;
		case 9:		bi.AddImpulse(inID, 500.0f * v); break;
		case 10:	bi.AddImpulse(inID, 500.0f * v, com + 0.2f * w); break;
		case 11:	bi.AddAngularImpulse(inID, 100.0f * v); break;
		case 12:	if (motion != EMotionType::Static) bi.MoveKinematic(inID, bi.GetPosition(inID) + 0.05f * v, bi.GetRotation(inID), cDeltaTime); break;
		case 13:	bi.ActivateBody(inID); break;
		case 14:	bi.ResetSleepTimer(inID); break;
		case 15:
			{
				EMotionType to = motion == EMotionType::Dynamic? EMotionType::Kinematic : EMotionType::Dynamic;
				if (bits & 4 && !bi.IsActive(inID))
					to = EMotionType::Static;
				bi.SetMotionType(inID, to, activation);
				break;
			}
		case 16:	bi.SetObjectLayer(inID, ObjectLayer(bi.GetObjectLayer(inID) ^ 2)); break;
		case 17:	bi.SetFriction(inID, abs(v.GetX())); bi.SetRestitution(inID, abs(v.GetY())); bi.SetGravityFactor(inID, v.GetZ()); break;
		case 18:	bi.SetMaxLinearVelocity(inID, 1.0f + abs(v.GetX())); bi.SetMaxAngularVelocity(inID, 1.0f + abs(v.GetY())); break;
		case 19:	if (inMaySense) bi.SetIsSensor(inID, (bits & 14) == 0); bi.SetUseManifoldReduction(inID, (bits & 2) != 0); bi.SetUserData(inID, bits); bi.InvalidateContactCache(inID); break;
		case 20:	bi.ApplyBuoyancyImpulse(inID, RVec3(0, 2, 0), Vec3::sAxisY(), 1.5f, 0.3f, 0.05f, v, inContext.mPhysicsSystem->GetGravity(), cDeltaTime); break;
		case 21:	bi.SetLinearVelocity(inID, bi.GetPointVelocity(inID, com + v) + 0.5f * bi.GetLinearVelocity(inID) + 0.1f * Vec3(bi.GetWorldTransform(inID).GetTranslation() - com)); break;
		case 22:	if (motion == EMotionType::Dynamic) bi.SetAngularVelocity(inID, bi.GetInverseInertia(inID).Multiply3x3(v) + 0.5f * bi.GetAngularVelocity(inID)); break;
		case 23:	bi.SetCollisionGroup(inID, CollisionGroup(nullptr, bits % 5, bi.GetCollisionGroup(inID).GetGroupID() % 7)); break;
		case 24:
			{
				DistanceConstraintSettings distance;
				distance.mPoint1 = com;
				distance.mPoint2 = com + v;
				Ref<TwoBodyConstraint> constraint = bi.CreateConstraint(&distance, inID, inOther);
				bi.SetLinearVelocity(inID, constraint->GetConstraintToBody2Matrix().GetTranslation());
				break;
			}
		default:	bi.ActivateBodies(&inID, 1); break;
		}
	}

	void		ChangeCharacter(Script &ioScript)
	{
		uint32 kind = ioScript.Next() % 8;
		Vec3 v = ioScript.Value3();
		switch (kind)
		{
		case 0:		mCharacter->SetLinearVelocity(v, false); break;
		case 1:		mCharacter->AddLinearVelocity(0.5f * v, false); break;
		case 2:		mCharacter->AddImpulse(500.0f * v, false); break;
		case 3:		mCharacter->SetLinearAndAngularVelocity(v, Vec3::sZero(), false); break;
		case 4:		mCharacter->Activate(false); break;
		case 5:		mCharacter->SetLayer(mCharacter->GetLayer() ^ 2, false); break;
		case 6:		mCharacter->SetLinearVelocity(mCharacter->GetLinearVelocity(false) + 0.1f * Vec3(mCharacter->GetPosition(false) - mCharacter->GetCenterOfMassPosition(false)), false); break;
		default:
			{
				AllHitCollisionCollector<CollideShapeCollector> hits;
				RVec3 position;
				Quat rotation;
				mCharacter->GetPositionAndRotation(position, rotation, false);
				mCharacter->CheckCollision(position, rotation, v, 0.2f, mCharacter->GetShape(), position, hits, false);
				mCharacter->AddLinearVelocity(Vec3(0, 0.1f * float(hits.mHits.size()), 0), false);
				break;
			}
		}
		mCharacter->PostSimulation(0.1f, false);
	}

	void		ChangeRagdoll(Script &ioScript)
	{
		uint32 kind = ioScript.Next() % 9;
		Vec3 v = ioScript.Value3();
		switch (kind)
		{
		case 0:		mRagdoll->Activate(false); break;
		case 1:		mRagdoll->SetLinearAndAngularVelocity(v, Vec3(0, v.GetX(), 0), false); break;
		case 2:		mRagdoll->SetLinearVelocity(v, false); break;
		case 3:		mRagdoll->AddLinearVelocity(0.5f * v, false); break;
		case 4:		mRagdoll->AddImpulse(100.0f * v, false); break;
		case 8:		mRagdoll->SetGroupID(ioScript.Next() % 4, false); break;
		case 5:
			mRagdoll->GetPose(mPose, false);
			mPose.SetRootOffset(mPose.GetRootOffset() + 0.05f * v);
			mRagdoll->DriveToPoseUsingKinematics(mPose, cDeltaTime, false);
			break;
		case 6:
			mRagdoll->GetPose(mPose, false);
			mPose.GetJointMatrix(1) = Mat44::sRotationZ(v.GetZ()) * mPose.GetJointMatrix(1).GetRotation();
			mPose.GetJointMatrix(1).SetTranslation(Vec3(0.7f, 0, 0));
			mPose.CalculateJointStates();
			mRagdoll->DriveToPoseUsingMotors(mPose);
			break;
		default:
			{
				RVec3 position;
				Quat rotation;
				mRagdoll->GetRootTransform(position, rotation, false);
				mRagdoll->SetLinearVelocity(Vec3(position) * -0.2f, false);
				break;
			}
		}
	}

	void		OnStep(int inListener, int inStep, const PhysicsStepListenerContext &inContext)
	{
		Script script { mSeed + uint32(inStep) * 7919u + uint32(inListener) * 104729u };
		BodyInterface &bodies = inContext.mPhysicsSystem->GetBodyInterfaceNoLock();
		for (int i = inListener * 4; i < inListener * 4 + 4; ++i)
			if (script.Next() % 2 == 0)
				// The queries of the character in listener 0 skip sensors: only that listener changes what is one
				ChangeBody(bodies, mBodies[i], mBodies[i ^ 1], script, inContext, inListener == 0);
		if (inListener == 0)
		{
			// Just before each record, so that the body cannot fall asleep again
			if (inStep % 6 == 5)
				bodies.ActivateBody(mResting[0]);
			bodies.ResetSleepTimer(mResting[1]);
		}
		if (inListener == 0)
			ChangeCharacter(script);
		else
			ChangeRagdoll(script);
	}

	void		Record(Out &o)
	{
		BodyInterface &bodies = mSystem.GetBodyInterface();
		auto record = [&](BodyID inID) {
			RVec3 position;
			Quat rotation;
			bodies.GetPositionAndRotation(inID, position, rotation);
			o(position, rotation, bodies.GetLinearVelocity(inID), bodies.GetAngularVelocity(inID));
			const CollisionGroup group = bodies.GetCollisionGroup(inID);
			o(bodies.GetUserData(inID), group.GetGroupID(), group.GetSubGroupID());
			o(uint32(bodies.IsActive(inID)) | uint32(bodies.GetMotionType(inID)) << 1 | uint32(bodies.GetObjectLayer(inID)) << 3);
		};
		for (BodyID id : mBodies)
			record(id);
		for (BodyID id : mResting)
			record(id);
		record(mCharacter->GetBodyID());
		for (BodyID id : mRagdoll->GetBodyIDs())
			record(id);
		o(uint32(mCharacter->GetGroundState()), mCharacter->GetGroundBodyID().GetIndexAndSequenceNumber());
	}

	Layers		mLayers;
	PhysicsSystem mSystem;
	BodyID		mBodies[cNumBodies];
	BodyID		mResting[cNumResting];
	Ref<Character> mCharacter;
	Ref<Ragdoll> mRagdoll;
	SkeletonPose mPose;
	uint32		mSeed;
};

class Listener final : public PhysicsStepListener
{
public:
	void		OnStep(const PhysicsStepListenerContext &inContext) override	{ mWorld->OnStep(mIndex, mStep++, inContext); }

	World *		mWorld;
	int			mIndex;
	int			mStep = 0;
};

void sSteps(In &i, Out &o)
{
	World world(i.Bits());
	Listener listeners[2];
	for (int l = 0; l < 2; ++l)
	{
		listeners[l].mWorld = &world;
		listeners[l].mIndex = l;
		world.mSystem.AddStepListener(&listeners[l]);
	}
	TempAllocatorImpl allocator(4 * 1024 * 1024);
	JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
	for (int s = 1; s <= cNumSteps; ++s)
	{
		world.mSystem.Update(cDeltaTime, 1, &allocator, &jobs);
		if (s % 6 == 0)
			world.Record(o);
	}
}

Register sRegister("phys.step_listener", { { "steps", sSteps } });

}
