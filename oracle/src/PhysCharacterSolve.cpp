// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The solver and the ground of CharacterVirtual, with contacts that are made from numbers.

#include "Oracle.h"
#include <mutex>
#include <shared_mutex>
#include <condition_variable>
#include <thread>
#include <iostream>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/PhysicsSystem.h>

// The inner functions of the character
#define private public
#define protected public
#include <Jolt/Physics/Character/CharacterVirtual.h>
#undef protected
#undef private

namespace {

struct Script
{
	uint32		operator () (uint32 inMax)			{ mSeed = mSeed * 1664525 + 1013904223; return (mSeed >> 8) % inMax; }
	float		F(float inMin, float inMax)			{ return inMin + (inMax - inMin) * (float((*this)(1 << 24)) / 16777216.0f); }
	Vec3		V(float inMax)						{ float x = F(-inMax, inMax), y = F(-inMax, inMax), z = F(-inMax, inMax); return Vec3(x, y, z); }
	Vec3		Dir()
	{
		uint32 kind = (*this)(6);
		if (kind < 3)
			return kind == 0? Vec3::sAxisX() : kind == 1? Vec3::sAxisY() : Vec3::sAxisZ();
		Vec3 v = V(1);
		return v.LengthSq() > 0.01f? v.Normalized() : -Vec3::sAxisY();
	}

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

static uint32 sMaterial(const PhysicsMaterial *inMaterial)
{
	return inMaterial == PhysicsMaterial::sDefault? 0 : 1;
}

/// Records the calls and changes what it can
struct Listener final : CharacterContactListener
{
	void		OnAdjustBodyVelocity(const CharacterVirtual *, const Body &inBody2, Vec3 &ioLinearVelocity, Vec3 &ioAngularVelocity) override
	{
		mLog(1, inBody2.GetID().GetIndexAndSequenceNumber(), ioLinearVelocity, ioAngularVelocity);
		if (mScript(4) == 0)
			ioLinearVelocity += mScript.V(1);
		if (mScript(4) == 0)
			ioAngularVelocity += mScript.V(1);
	}

	bool		Validate(uint32 inKind, const CharacterContact &inContact)
	{
		mLog(inKind, inContact.mBodyB.GetIndexAndSequenceNumber(), inContact.mCharacterIDB.GetValue(), inContact.mSubShapeIDB.GetValue());
		return mScript(8) != 0;
	}

	void		Added(uint32 inKind, const CharacterVirtual *inCharacter, const CharacterContact &inContact, CharacterContactSettings &ioSettings)
	{
		mLog(inKind, inContact.mBodyB.GetIndexAndSequenceNumber(), inContact.mCharacterIDB.GetValue(), inContact.mSubShapeIDB.GetValue());
		mLog(inCharacter->GetPosition(), uint32(inCharacter->GetActiveContacts().size()), ioSettings.mCanPushCharacter, ioSettings.mCanReceiveImpulses);
		ioSettings.mCanPushCharacter = mScript(4) != 0;
		ioSettings.mCanReceiveImpulses = mScript(4) != 0;
	}

	void		Solve(uint32 inKind, uint32 inID, const SubShapeID &inSubShapeID, RVec3Arg inPosition, Vec3Arg inNormal, Vec3Arg inContactVelocity, const PhysicsMaterial *inMaterial, Vec3Arg inVelocity, Vec3 &ioNewVelocity)
	{
		mLog(inKind, inID, inSubShapeID.GetValue(), inPosition, inNormal, inContactVelocity, sMaterial(inMaterial), inVelocity, ioNewVelocity);
		switch (mScript(8))
		{
		case 0:		ioNewVelocity *= 0.5f; break;
		case 1:		ioNewVelocity += mScript.V(0.5f); break;
		case 2:		ioNewVelocity = Vec3::sZero(); break;
		}
	}

	bool		OnContactValidate(const CharacterVirtual *, const CharacterContact &inContact) override					{ return Validate(2, inContact); }
	bool		OnCharacterContactValidate(const CharacterVirtual *, const CharacterContact &inContact) override		{ return Validate(3, inContact); }
	void		OnContactAdded(const CharacterVirtual *inC, const CharacterContact &inContact, CharacterContactSettings &ioS) override				{ Added(4, inC, inContact, ioS); }
	void		OnContactPersisted(const CharacterVirtual *inC, const CharacterContact &inContact, CharacterContactSettings &ioS) override			{ Added(5, inC, inContact, ioS); }
	void		OnCharacterContactAdded(const CharacterVirtual *inC, const CharacterContact &inContact, CharacterContactSettings &ioS) override		{ Added(6, inC, inContact, ioS); }
	void		OnCharacterContactPersisted(const CharacterVirtual *inC, const CharacterContact &inContact, CharacterContactSettings &ioS) override	{ Added(7, inC, inContact, ioS); }
	void		OnContactRemoved(const CharacterVirtual *, const BodyID &inBodyID2, const SubShapeID &inSubShapeID2) override	{ mLog(8, inBodyID2.GetIndexAndSequenceNumber(), inSubShapeID2.GetValue()); }
	void		OnCharacterContactRemoved(const CharacterVirtual *, const CharacterID &inID, const SubShapeID &inSubShapeID2) override { mLog(9, inID.GetValue(), inSubShapeID2.GetValue()); }
	void		OnContactSolve(const CharacterVirtual *, const BodyID &inBodyID2, const SubShapeID &inSubShapeID2, RVec3Arg inPosition, Vec3Arg inNormal, Vec3Arg inContactVelocity, const PhysicsMaterial *inMaterial, Vec3Arg inVelocity, Vec3 &ioNewVelocity) override
	{
		Solve(10, inBodyID2.GetIndexAndSequenceNumber(), inSubShapeID2, inPosition, inNormal, inContactVelocity, inMaterial, inVelocity, ioNewVelocity);
	}
	void		OnCharacterContactSolve(const CharacterVirtual *, const CharacterVirtual *inOther, const SubShapeID &inSubShapeID2, RVec3Arg inPosition, Vec3Arg inNormal, Vec3Arg inContactVelocity, const PhysicsMaterial *inMaterial, Vec3Arg inVelocity, Vec3 &ioNewVelocity) override
	{
		Solve(11, inOther->GetID().GetValue(), inSubShapeID2, inPosition, inNormal, inContactVelocity, inMaterial, inVelocity, ioNewVelocity);
	}

	Script		mScript;
	Out			mLog;
};

struct World
{
	/// 0 static, 1 active, 2 sleeping, 3 kinematic, 4 not added, 5 sensor or locked axes, 6 destroyed, 7 invalid
	static constexpr uint32 cNumBodies = 8;

	explicit	World(uint32 inSeed) : s { inSeed }
	{
		mSystem.Init(16, 0, 16, 16, mLayers, mObjectVsBroadPhase, mObjectPairs);
		mOffset = s(2) == 0? 0.0f : 1000.0f;
		BodyInterface &bi = mSystem.GetBodyInterface();
		for (uint32 b = 0; b < cNumBodies - 1; ++b)
		{
			Vec3 half_extent = Vec3::sReplicate(0.5f) + s.V(0.3f);
			Vec3 position = s.V(2);
			mPositions[b] = RVec3(Vec3::sReplicate(mOffset)) + position;
			Vec3 axis = s.Dir();
			Quat rotation = Quat::sRotation(axis, s.F(-3, 3));
			EMotionType type = b == 0? EMotionType::Static : b == 3? EMotionType::Kinematic : EMotionType::Dynamic;
			BodyCreationSettings settings(new BoxShape(half_extent), mPositions[b], rotation, type, 0);
			settings.mLinearVelocity = s.V(2);
			settings.mAngularVelocity = s.V(2);
			if (b == 5)
			{
				settings.mIsSensor = s(2) == 0;
				if (s(2) == 0)
					settings.mAllowedDOFs = EAllowedDOFs(1 + s(63));
			}
			mBodies[b] = bi.CreateBody(settings)->GetID();
			if (b != 4 && b != 6)
				bi.AddBody(mBodies[b], b == 2? EActivation::DontActivate : EActivation::Activate);
		}
		bi.DestroyBody(mBodies[6]);

		CharacterVirtualSettings settings;
		settings.mShape = new SphereShape(0.5f);
		if (s(3) == 0)
			settings.mShape = new BoxShape(Vec3(0.4f, 0.6f, 0.3f));
		if (s(3) == 0)
			settings.mUp = s.Dir();
		uint32 slope = s(8);
		settings.mMaxSlopeAngle = slope == 0? 0.0f : slope == 1? 1.55f : s.F(0.2f, 1.2f);
		if (s(2) == 0)
		{
			Vec3 normal = s.Dir();
			settings.mSupportingVolume = Plane(normal, s.F(-1, 1));
		}
		settings.mID = CharacterID(1 + s(100));
		settings.mMass = s(8) == 0? 0.0f : 70.0f;
		uint32 strength = s(4);
		settings.mMaxStrength = strength == 0? 0.0f : strength == 1? 1.0e6f : 100.0f;
		if (s(3) == 0)
			settings.mCollisionTolerance = s.F(0, 0.05f);
		if (s(3) == 0)
			settings.mPenetrationRecoverySpeed = s.F(0, 2);
		if (s(3) == 0)
			settings.mMaxConstraintIterations = s(6);
		if (s(4) == 0)
			settings.mMinTimeRemaining = s.F(0, 0.01f);
		Vec3 position = s.V(1);
		Vec3 axis = s.Dir();
		Quat rotation = s(2) == 0? Quat::sIdentity() : Quat::sRotation(axis, s.F(-3, 3));
		mCharacter = new CharacterVirtual(&settings, RVec3(Vec3::sReplicate(mOffset)) + position, rotation, 0, &mSystem);
		CharacterVirtualSettings other;
		other.mShape = settings.mShape;
		other.mID = CharacterID(200);
		mOther = new CharacterVirtual(&other, RVec3::sZero(), Quat::sIdentity(), 0, &mSystem);
		mListener.mScript.mSeed = s(1 << 24);
		if (s(4) != 0)
			mCharacter->SetListener(&mListener);
		mMaterial = new PhysicsMaterialSimple();
	}

	CharacterContact Contact(bool inNaN)
	{
		CharacterContact c;
		uint32 body = s(cNumBodies);
		if (s(3) == 0)
			body = 1 + s(3); // Active, sleeping or kinematic
		Vec3 offset = s.V(1);
		c.mPosition = (body < cNumBodies - 1? mPositions[body] : RVec3(Vec3::sReplicate(mOffset))) + offset;
		c.mBodyB = body < cNumBodies - 1? mBodies[body] : BodyID();
		c.mSubShapeIDB.SetValue(s(3));
		c.mMotionTypeB = body == 0? EMotionType::Static : body == 3? EMotionType::Kinematic : EMotionType::Dynamic;
		if (s(8) == 0)
			c.mMotionTypeB = EMotionType(s(3));
		// A static body has no motion properties, C++ reads a null pointer
		if (body == 0 && c.mMotionTypeB == EMotionType::Dynamic)
			c.mMotionTypeB = EMotionType::Static;
		c.mLinearVelocity = s(4) == 0? Vec3::sZero() : s.V(3);
		c.mContactNormal = s.Dir();
		c.mSurfaceNormal = s(2) == 0? c.mContactNormal : s.Dir();
		// As the collectors: the surface normal points up at least as much, or a slope plane can get a zero normal
		if (c.mContactNormal.Dot(mCharacter->mUp) > c.mSurfaceNormal.Dot(mCharacter->mUp))
			c.mSurfaceNormal = c.mContactNormal;
		uint32 distance = s(16);
		c.mDistance = distance == 0? 0.0f : distance == 1? -0.0f : distance < 8? s.F(-0.1f, 0.1f) : s.F(-0.01f, 0.002f);
		if (inNaN && distance == 2)
			c.mDistance = numeric_limits<float>::quiet_NaN();
		if (distance == 3)
			c.mDistance = mCharacter->mCollisionTolerance;
		c.mFraction = 0.0f;
		c.mIsSensorB = s(8) == 0;
		// A NaN distance must not reach the impulse
		if (c.mDistance != c.mDistance)
			c.mIsSensorB = true;
		c.mHadCollision = s(6) == 0;
		c.mWasDiscarded = s(8) == 0;
		c.mCanPushCharacter = s(8) != 0;
		c.mUserData = s(1000);
		c.mMaterial = s(2) == 0? PhysicsMaterial::sDefault.GetPtr() : mMaterial.GetPtr();
		if (s(6) == 0)
		{
			c.mBodyB = BodyID();
			c.mCharacterIDB = mOther->GetID();
			c.mCharacterB = mOther;
			c.mMotionTypeB = EMotionType::Kinematic;
		}
		return c;
	}

	/// Contacts in any direction, with some that are equal
	void		Contacts(CharacterVirtual::TempContactList &outContacts, bool inNaN)
	{
		uint32 n = s(16) == 0? 30 + s(20) : s(7);
		for (uint32 k = 0; k < n; ++k)
		{
			if (k > 0 && s(5) == 0)
			{
				CharacterContact copy = outContacts[s(k)];
				if (s(2) == 0)
					{
					copy.mMotionTypeB = EMotionType(s(3));
					if (copy.mBodyB == mBodies[0] && copy.mMotionTypeB == EMotionType::Dynamic)
						copy.mMotionTypeB = EMotionType::Static;
				}
				outContacts.push_back(copy);
			}
			else
				outContacts.push_back(Contact(inNaN));
		}
	}

	/// Slopes around the up direction, so that the character can stand between them
	void		Valley(CharacterVirtual::TempContactList &outContacts)
	{
		uint32 n = 1 + s(4);
		for (uint32 k = 0; k < n; ++k)
		{
			CharacterContact c = Contact(false);
			float steepness = s.F(0.05f, 1.0f);
			Vec3 side = s.Dir();
			c.mContactNormal = (mCharacter->mUp * steepness + side).NormalizedOr(mCharacter->mUp);
			c.mSurfaceNormal = c.mContactNormal;
			c.mDistance = s.F(-0.002f, 0.002f);
			if (s(4) != 0)
				c.mLinearVelocity = Vec3::sZero();
			else if (s(2) == 0)
				c.mLinearVelocity *= 100.0f;
			c.mWasDiscarded = false;
			outContacts.push_back(c);
		}
	}

	void		Flags(Out &ioLog, const CharacterContact *inContacts, size_t inSize)
	{
		for (size_t k = 0; k < inSize; ++k)
			ioLog(inContacts[k].mHadCollision, inContacts[k].mWasDiscarded, inContacts[k].mCanPushCharacter);
	}

	void		Bodies(Out &ioLog)
	{
		BodyInterface &bi = mSystem.GetBodyInterface();
		for (uint32 b = 0; b < cNumBodies - 2; ++b)
			ioLog(bi.GetLinearVelocity(mBodies[b]), bi.GetAngularVelocity(mBodies[b]), bi.IsActive(mBodies[b]));
	}

	void		Ground(Out &ioLog)
	{
		const CharacterVirtual &c = *mCharacter;
		ioLog(uint32(c.GetGroundState()), c.GetGroundBodyID().GetIndexAndSequenceNumber(), c.GetGroundSubShapeID().GetValue(), c.GetGroundPosition());
		ioLog(c.GetGroundNormal(), c.GetGroundVelocity(), sMaterial(c.GetGroundMaterial()), uint32(c.GetGroundUserData()));
	}

	void		Determine(Out &o)
	{
		CharacterVirtual::TempContactList contacts(mTemp);
		Contacts(contacts, true);
		float dt = s(2) == 0? 1.0f / 60.0f : s.F(0.001f, 0.1f);
		CharacterVirtual::ConstraintList constraints(mTemp);
		constraints.reserve(contacts.size() * 2);
		mCharacter->DetermineConstraints(contacts, dt, constraints);
		o(uint32(constraints.size()));
		for (const CharacterVirtual::Constraint &c : constraints)
			o(uint32(c.mContact - contacts.data()), c.mLinearVelocity, c.mPlane.GetNormal(), c.mPlane.GetConstant(), c.mIsSteepSlope);
	}

	void		Handle(Out &o)
	{
		CharacterVirtual::TempContactList contacts(mTemp);
		Contacts(contacts, true);
		mCharacter->StartTrackingContactChanges();
		for (CharacterContact &c : contacts)
		{
			if (s(4) != 0 && c.mBodyB != mBodies[0] && c.mDistance == c.mDistance)
			{
				c.mMotionTypeB = EMotionType::Dynamic;
				c.mIsSensorB = false;
			}
			CharacterVirtual::Constraint constraint;
			constraint.mContact = &c;
			Vec3 velocity = s.V(5);
			// Not pushed at all
			if (s(8) == 0)
				velocity = c.mLinearVelocity;
			float dt = s(2) == 0? 1.0f / 60.0f : s.F(0.001f, 0.1f);
			o(mCharacter->HandleContact(velocity, constraint, dt));
			Flags(o, &c, 1);
			Bodies(o);
		}
		mCharacter->mListenerContacts.clear();
	}

	/// A body that only turns: the effective mass at its center is 0, so a push that is 0 divides 0 by 0
	void		NoMass(Out &o)
	{
		BodyInterface &bi = mSystem.GetBodyInterface();
		BodyCreationSettings settings(new BoxShape(Vec3::sReplicate(0.5f)), RVec3::sZero(), Quat::sIdentity(), EMotionType::Dynamic, 0);
		settings.mAllowedDOFs = EAllowedDOFs(8 * (1 + s(7)));
		BodyID body = bi.CreateBody(settings)->GetID();
		bi.AddBody(body, EActivation::DontActivate);
		mCharacter->StartTrackingContactChanges();
		// Pushed, separating, and not pushed
		for (float speed : { -1.0f, 1.0f, 0.0f })
		{
			CharacterContact c;
			c.mBodyB = body;
			c.mPosition = RVec3(0, -0.5f, 0);
			c.mContactNormal = c.mSurfaceNormal = Vec3::sAxisY();
			c.mMotionTypeB = EMotionType::Dynamic;
			c.mLinearVelocity = Vec3::sZero();
			c.mDistance = 0.0f;
			c.mIsSensorB = false;
			c.mUserData = 0;
			c.mMaterial = PhysicsMaterial::sDefault;
			CharacterVirtual::Constraint constraint;
			constraint.mContact = &c;
			o(mCharacter->HandleContact(Vec3(0, speed, 0), constraint, 1.0f / 60.0f));
			o(bi.GetLinearVelocity(body), bi.GetAngularVelocity(body), bi.IsActive(body));
		}
		mCharacter->mListenerContacts.clear();
	}

	void		Solve(Out &o)
	{
		CharacterVirtual::TempContactList contacts(mTemp);
		if (s(4) == 0)
			Valley(contacts);
		Contacts(contacts, true);
		float dt = s(2) == 0? 1.0f / 60.0f : s.F(0.001f, 0.2f);
		float time_remaining = s(3) == 0? s.F(0, dt) : dt;
		Vec3 velocity = s(8) == 0? Vec3::sZero() : s.V(s(4) == 0? 0.1f : 5.0f);
		CharacterVirtual::ConstraintList constraints(mTemp);
		constraints.reserve(contacts.size() * 2);
		mCharacter->DetermineConstraints(contacts, dt, constraints);
		CharacterVirtual::IgnoredContactList ignored(mTemp);
		float time_simulated;
		Vec3 displacement;
		mCharacter->StartTrackingContactChanges();
		mCharacter->SolveConstraints(velocity, dt, time_remaining, constraints, ignored, time_simulated, displacement, mTemp);
		mCharacter->mListenerContacts.clear();
		o(time_simulated, displacement);
		Flags(o, contacts.data(), contacts.size());
		if (mCharacter->mMaxConstraintIterations > 0)
			for (const CharacterVirtual::Constraint &c : constraints)
				o(c.mTOI, c.mProjectedVelocity, c.mLinearVelocity);
		o(uint32(ignored.size()));
		for (const CharacterContactKey &k : ignored)
			o(k.mBodyB.GetIndexAndSequenceNumber(), k.mCharacterIDB.GetValue(), k.mSubShapeIDB.GetValue());
		Bodies(o);
	}

	void		Support(Out &o)
	{
		bool listener = mCharacter->GetListener() != nullptr;
		CharacterContact first[64];
		uint32 num_first = 0;
		for (int pass = 0; pass < 2; ++pass)
		{
			CharacterVirtual::TempContactList contacts(mTemp);
			uint32 kind = s(3);
			if (kind == 0)
				Valley(contacts);
			else
				Contacts(contacts, false);
			if (kind == 1)
				Valley(contacts);
			for (CharacterContact &c : contacts)
			{
				// The same as before, so that it persists
				if (num_first > 0 && s(3) == 0)
				{
					const CharacterContact &old = first[s(num_first)];
					c.mBodyB = old.mBodyB;
					c.mCharacterIDB = old.mCharacterIDB;
					c.mCharacterB = old.mCharacterB;
					c.mSubShapeIDB = old.mSubShapeIDB;
					if (c.mBodyB == mBodies[0] && c.mMotionTypeB == EMotionType::Dynamic)
						c.mMotionTypeB = EMotionType::Static;
				}
				// A collision that the listener did not hear of fails an assert at the end
				if (listener)
					c.mHadCollision = false;
			}
			Vec3 new_velocity = s(4) == 0? Vec3::sZero() : s.V(2);
			// Hardly moving up from a contact
			if (!contacts.empty() && s(4) == 0)
			{
				const CharacterContact &from = contacts[s(uint32(contacts.size()))];
				float up = s.F(0, 2.0e-4f);
				new_velocity = from.mLinearVelocity + up * mCharacter->mUp;
			}
			mCharacter->SetLinearVelocity(new_velocity);
			if (pass == 0)
			{
				mCharacter->StoreActiveContacts(contacts, mTemp);
				for (const CharacterContact &c : mCharacter->GetActiveContacts())
					if (num_first < 64)
						first[num_first++] = c;
			}
			else
			{
				mCharacter->StartTrackingContactChanges();
				mCharacter->mActiveContacts.assign(contacts.begin(), contacts.end());
				mCharacter->UpdateSupportingContact(false, mTemp);
				mCharacter->FinishTrackingContactChanges();
			}
			Ground(o);
			Flags(o, mCharacter->GetActiveContacts().data(), mCharacter->GetActiveContacts().size());
			Bodies(o);
			Vec3 desired = s.V(3);
			o(mCharacter->CancelVelocityTowardsSteepSlopes(desired));
		}
		BodyInterface &bi = mSystem.GetBodyInterface();
		Vec3 linear = s.V(2);
		Vec3 angular = s.V(2);
		bi.SetLinearAndAngularVelocity(mBodies[3], linear, angular);
		mCharacter->UpdateGroundVelocity();
		Ground(o);
		Vec3 offset = s.V(3);
		RVec3 center_of_mass = mCharacter->GetPosition() + offset;
		linear = s.V(3);
		angular = s.V(s(4) == 0? 1.0e-6f : 10.0f);
		float dt = s.F(0.001f, 0.1f);
		o(mCharacter->CalculateCharacterGroundVelocity(center_of_mass, linear, angular, dt));
	}

	void		Contact(Out &ioLog, const CharacterContact &inContact)
	{
		ioLog(inContact.mBodyB.GetIndexAndSequenceNumber(), inContact.mCharacterIDB.GetValue(), inContact.mSubShapeIDB.GetValue(), inContact.mPosition);
		ioLog(inContact.mLinearVelocity, inContact.mContactNormal, inContact.mSurfaceNormal, inContact.mDistance, inContact.mFraction);
		ioLog(uint32(inContact.mMotionTypeB), inContact.mIsSensorB, uint32(inContact.mUserData));
		Flags(ioLog, &inContact, 1);
	}

	void		Update(Out &o)
	{
		BroadPhaseLayerFilter broad_phase;
		ObjectLayerFilter layers;
		BodyFilter bodies;
		ShapeFilter shapes;
		uint32 n = 1 + s(6);
		for (uint32 k = 0; k < n; ++k)
		{
			uint32 operation = s(7);
			Vec3 velocity = s.V(s(4) == 0? 0.5f : 6.0f);
			float dt = s(8) == 0? 0.0f : s(2) == 0? 1.0f / 60.0f : s.F(0.001f, 0.3f);
			if (operation < 4)
			{
				mCharacter->SetLinearVelocity(velocity);
				Vec3 gravity = s(2) == 0? Vec3(0, -9.81f, 0) : s.V(10);
				mCharacter->Update(dt, gravity, broad_phase, layers, bodies, shapes, mTemp);
			}
			else if (operation == 4)
			{
				mCharacter->SetLinearVelocity(velocity);
				mCharacter->RefreshContacts(broad_phase, layers, bodies, shapes, mTemp);
			}
			else if (operation == 5)
			{
				Vec3 offset = s.V(1);
				RVec3 position = mCharacter->GetPosition() + offset;
				mCharacter->StartTrackingContactChanges();
				mCharacter->MoveShape(position, velocity, dt, nullptr, broad_phase, layers, bodies, shapes, mTemp);
				mCharacter->FinishTrackingContactChanges();
				o(position);
			}
			else
			{
				CharacterContact contact;
				CharacterVirtual::IgnoredContactList ignored(mTemp);
				Vec3 displacement = s.V(3);
				bool found = mCharacter->GetFirstContactForSweep(mCharacter->GetPosition(), displacement, contact, ignored, broad_phase, layers, bodies, shapes);
				o(found);
				if (found)
				{
					RVec3 position = mCharacter->GetPosition() + contact.mFraction * displacement;
					mCharacter->StartTrackingContactChanges();
					mCharacter->MoveToContact(position, contact, broad_phase, layers, bodies, shapes, mTemp);
					mCharacter->FinishTrackingContactChanges();
				}
			}
			o(mCharacter->GetPosition());
			Ground(o);
			o(uint32(mCharacter->GetActiveContacts().size()));
			for (const CharacterContact &c : mCharacter->GetActiveContacts())
				Contact(o, c);
			Bodies(o);
		}
	}

	Script		s;
	Layers		mLayers;
	ObjectVsBroadPhaseLayerFilter mObjectVsBroadPhase;
	ObjectLayerPairFilter mObjectPairs;
	PhysicsSystem mSystem;
	TempAllocatorMalloc mTemp;
	float		mOffset;
	BodyID		mBodies[cNumBodies - 1];
	RVec3		mPositions[cNumBodies - 1];
	Listener	mListener;
	RefConst<PhysicsMaterial> mMaterial;
	Ref<CharacterVirtual> mCharacter;
	Ref<CharacterVirtual> mOther;
};

} // namespace

/// Many worlds: all words of the first one and a hash of each other one, to find rare errors with a small file
template <void (World::*Scenario)(Out &)>
static void sScenarios(In &i, Out &o)
{
	uint32 seed = i.Bits();
	for (uint32 w = 0; w < 64; ++w)
	{
		Out log;
		World world(seed + w * 0x9e3779b9);
		(world.*Scenario)(log);
		log.mWords.insert(log.mWords.end(), world.mListener.mLog.mWords.begin(), world.mListener.mLog.mWords.end());
		if (w == 0)
			o(uint32(log.mWords.size()));
		if (w == 0)
			for (uint32 v : log.mWords)
				o(v);
		else
			o(HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
	}
}

static Register sCharacterSolve("phys.character_solve", {
	{ "determine", sScenarios<&World::Determine> },
	{ "handle", sScenarios<&World::Handle> },
	{ "no_mass", sScenarios<&World::NoMass> },
	{ "solve", sScenarios<&World::Solve> },
	{ "update", sScenarios<&World::Update> },
});

static Register sCharacterGround("phys.character_ground", {
	{ "support", sScenarios<&World::Support> },
});
