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
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/PhysicsSystem.h>

// To call the inner functions of a character
#define private public
#include <Jolt/Physics/Character/CharacterVirtual.h>
#undef private

namespace {

/// The golden file holds only the seed. Rust draws the same numbers in the same order
struct Script
{
	uint32		operator () (uint32 inMax)			{ mSeed = mSeed * 1664525 + 1013904223; return (mSeed >> 8) % inMax; }
	float		F(float inMin, float inMax)			{ return inMin + (inMax - inMin) * (float((*this)(1 << 24)) / 16777216.0f); }
	Vec3		V(float inMin, float inMax)			{ float x = F(inMin, inMax), y = F(inMin, inMax), z = F(inMin, inMax); return Vec3(x, y, z); }
	Quat		Rot()								{ float x = F(-1, 1), y = F(-1, 1), z = F(-1, 1), w = F(0.1f, 1); return Quat(x, y, z, w).Normalized(); }

	uint32		mSeed;
};

static ShapeRefC sShape(Script &s, uint32 inKind)
{
	switch (inKind)
	{
	case 0:
		return new SphereShape(s.F(0.3f, 1));
	case 1:
	{
		Vec3 half_extent = s.V(0.2f, 1);
		return new BoxShape(half_extent, s(2) == 0? 0.05f : 0.0f);
	}
	case 2:
	{
		Array<Vec3> points = { Vec3(-1, -0.5f, -1), Vec3(1, -0.5f, -1), Vec3(0, -0.5f, 1), Vec3(0, 1, 0) };
		for (int i = 0; i < 3; ++i)
			points.push_back(s.V(-1, 1));
		return ConvexHullShapeSettings(points, 0.05f).Create().Get();
	}
	case 3:
	{
		Vec3 position = s.V(-0.3f, 0.3f);
		Quat rotation = s.Rot();
		return new RotatedTranslatedShape(position, rotation, sShape(s, 1));
	}
	case 4:
	{
		ShapeRefC inner = sShape(s, 1);
		return new ScaledShape(inner, s.V(0.5f, 1.5f));
	}
	case 5:
	{
		ShapeRefC inner = sShape(s, 0);
		return new OffsetCenterOfMassShape(inner, s.V(-0.2f, 0.2f));
	}
	case 7:
	{
		Vec3 v1 = s.V(-2, 2), v2 = s.V(-2, 2), v3 = s.V(-2, 2);
		return new TriangleShape(v1, v2, v3);
	}
	case 8:
	{
		ShapeRefC inner = sShape(s, 1);
		ShapeRefC rotated = new RotatedTranslatedShape(Vec3::sZero(), Quat::sRotation(Vec3::sAxisZ(), 0.5f * JPH_PI), inner);
		return new ScaledShape(rotated, s.V(0.5f, 1.5f));
	}
	default:
	{
		Vec3 position = s.V(-0.3f, 0.3f);
		Quat rotation = s.Rot();
		ShapeRefC inner = sShape(s, 2);
		float scale = s.F(0.5f, 1.5f);
		return new RotatedTranslatedShape(position, rotation, new ScaledShape(inner, Vec3::sReplicate(scale)));
	}
	}
}

/// A scaled compound of boxes and a compound of boxes. One of them can be mutable
static ShapeRefC sCompound(Script &s)
{
	// Any rotation only allows a uniform scale
	bool uniform = s(2) == 0;
	auto rotation = [&s, uniform](Vec3Arg inAxis) { return uniform? s.Rot() : s(2) == 0? Quat::sIdentity() : Quat::sRotation(inAxis, 0.5f * JPH_PI); };
	auto add = [&s, &rotation](CompoundShapeSettings &ioSettings, Vec3Arg inAxis, const Shape *inShape) {
		Vec3 position = s.V(-0.8f, 0.8f);
		ioSettings.AddShape(position, rotation(inAxis), inShape);
	};
	StaticCompoundShapeSettings inner, outer;
	uint32 kind = s(3);
	auto create = [](const CompoundShapeSettings &inSettings, bool inMutable) -> ShapeRefC {
		if (!inMutable)
			return inSettings.Create().Get();
		MutableCompoundShapeSettings settings;
		settings.mSubShapes = inSettings.mSubShapes;
		return settings.Create().Get();
	};
	for (int i = 0; i < 2; ++i)
		add(inner, Vec3::sAxisZ(), sShape(s, 1));
	add(outer, Vec3::sAxisY(), create(inner, kind == 1));
	add(outer, Vec3::sAxisX(), sShape(s, 1));
	Vec3 scale = uniform? Vec3::sReplicate(s.F(0.5f, 1.5f)) : s.V(0.5f, 1.5f);
	return new ScaledShape(create(outer, kind == 2), scale);
}

class Listener : public CharacterContactListener
{
public:
	void		OnAdjustBodyVelocity(const CharacterVirtual *, const Body &inBody, Vec3 &ioLinear, Vec3 &ioAngular) override
	{
		Log(1, inBody.GetID().GetIndexAndSequenceNumber(), 0);
		if (inBody.GetUserData() & 1) ioLinear += Vec3(0.5f, 0, 0);
		if (inBody.GetUserData() & 2) ioAngular += Vec3(0, 1, 0);
	}
	bool		OnContactValidate(const CharacterVirtual *, const CharacterContact &inContact) override				{ Log(2, inContact); return inContact.mUserData % 5 != 0; }
	bool		OnCharacterContactValidate(const CharacterVirtual *, const CharacterContact &inContact) override	{ Log(3, inContact); return inContact.mUserData % 5 != 0; }
	void		OnContactAdded(const CharacterVirtual *, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override				{ Log(4, inContact); Added(inContact, ioSettings); }
	void		OnContactPersisted(const CharacterVirtual *, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override			{ Log(5, inContact); Persisted(inContact, ioSettings); }
	void		OnCharacterContactAdded(const CharacterVirtual *, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override		{ Log(6, inContact); Added(inContact, ioSettings); }
	void		OnCharacterContactPersisted(const CharacterVirtual *, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override	{ Log(7, inContact); Persisted(inContact, ioSettings); }
	void		OnContactRemoved(const CharacterVirtual *, const BodyID &inBody, const SubShapeID &inSubShape) override					{ Log(8, inBody.GetIndexAndSequenceNumber(), inSubShape.GetValue()); }
	void		OnCharacterContactRemoved(const CharacterVirtual *, const CharacterID &inOther, const SubShapeID &inSubShape) override	{ Log(9, inOther.GetValue(), inSubShape.GetValue()); }

	void		Write(Out &o)
	{
		o(uint32(mLog.size()));
		for (uint32 v : mLog)
			o(v);
		mLog.clear();
	}

	void		Log(uint32 inKind, uint32 inA, uint32 inB)										{ mLog.insert(mLog.end(), { inKind, inA, inB }); }

private:
	void		Log(uint32 inKind, const CharacterContact &inContact)							{ Log(inKind, inContact.mCharacterIDB.IsInvalid()? inContact.mBodyB.GetIndexAndSequenceNumber() : inContact.mCharacterIDB.GetValue(), inContact.mSubShapeIDB.GetValue()); }
	void		Added(const CharacterContact &inContact, CharacterContactSettings &ioSettings)	{ ioSettings.mCanPushCharacter = (inContact.mUserData & 8) != 0; ioSettings.mCanReceiveImpulses = (inContact.mUserData & 16) != 0; }
	void		Persisted(const CharacterContact &inContact, CharacterContactSettings &ioSettings) { ioSettings.mCanPushCharacter = (inContact.mUserData & 8) == 0; }

	Words		mLog;
};

/// Records each hit with the character that the collector was told about
class Recorder : public CollideShapeCollector
{
public:
	void		SetUserData(uint64 inUserData) override											{ auto c = reinterpret_cast<const CharacterVirtual *>(inUserData); mOther = c == nullptr? 0 : c->GetID().GetValue(); }
	void		AddHit(const CollideShapeResult &inResult) override								{ mHits.insert(mHits.end(), { inResult.mBodyID2.GetIndexAndSequenceNumber(), inResult.mSubShapeID2.GetValue(), mOther, BitCast<uint32>(inResult.mPenetrationDepth) }); }

	uint32		mOther = 0;
	Words		mHits;
};

/// A hit that no shape gives, so that all rules of the collectors are reached
struct Hit
{
	uint32		mTarget;		///< A dummy character (0, 1) or a body (2 + index)
	Vec3		mPoint;
	Vec3		mAxis;
	float		mDepth;
	float		mFraction;
	uint32		mSubShape;
};

/// The list of C++, then the made up hits
class Collision : public CharacterVsCharacterCollision
{
public:
	void		CollideCharacter(const CharacterVirtual *inCharacter, RMat44Arg inTransform, const CollideShapeSettings &inSettings, RVec3Arg inBaseOffset, CollideShapeCollector &ioCollector) const override
	{
		mList.CollideCharacter(inCharacter, inTransform, inSettings, inBaseOffset, ioCollector);
		for (const Hit &h : mHits)
		{
			if (ioCollector.ShouldEarlyOut())
				break;
			CollideShapeResult result;
			result.mContactPointOn2 = h.mPoint;
			result.mPenetrationAxis = h.mAxis;
			result.mPenetrationDepth = h.mDepth;
			Target(h, ioCollector, result);
			ioCollector.AddHit(result);
		}
		ioCollector.SetUserData(0);
		ioCollector.SetContext(nullptr);
	}

	void		CastCharacter(const CharacterVirtual *inCharacter, RMat44Arg inTransform, Vec3Arg inDirection, const ShapeCastSettings &inSettings, RVec3Arg inBaseOffset, CastShapeCollector &ioCollector) const override
	{
		mListener->Log(10, BitCast<uint32>(ioCollector.GetEarlyOutFraction()), 0);
		mList.CastCharacter(inCharacter, inTransform, inDirection, inSettings, inBaseOffset, ioCollector);
		for (const Hit &h : mHits)
		{
			if (ioCollector.ShouldEarlyOut())
				break;
			ShapeCastResult result;
			result.mContactPointOn2 = h.mPoint;
			result.mPenetrationAxis = h.mAxis;
			result.mPenetrationDepth = h.mDepth;
			result.mFraction = h.mFraction;
			Target(h, ioCollector, result);
			ioCollector.AddHit(result);
			mListener->Log(11, BitCast<uint32>(ioCollector.GetEarlyOutFraction()), 0);
		}
		ioCollector.SetUserData(0);
		ioCollector.SetContext(nullptr);
	}

	template <class Collector>
	void		Target(const Hit &inHit, Collector &ioCollector, CollideShapeResult &ioResult) const
	{
		ioResult.mSubShapeID2 = SubShapeID();
		ioCollector.SetContext(nullptr);
		if (inHit.mTarget < 2)
		{
			ioResult.mSubShapeID2.SetValue(inHit.mSubShape);
			ioCollector.SetUserData(reinterpret_cast<uint64>(mDummies[inHit.mTarget].GetPtr()));
		}
		else
		{
			BodyID id = (*mBodies)[inHit.mTarget - 2];
			mShape = mSystem->GetBodyInterface().GetTransformedShape(id);
			ioResult.mBodyID2 = id;
			ioCollector.SetUserData(0);
			ioCollector.SetContext(&mShape);
		}
	}

	CharacterVsCharacterCollisionSimple mList;
	Array<Hit>	mHits;
	Ref<CharacterVirtual> mDummies[2];
	const Array<BodyID> *mBodies;
	PhysicsSystem *mSystem;
	Listener *	mListener;
	mutable TransformedShape mShape;
};

/// A world with a character, others and filters
struct World
{
	explicit	World(uint32 inSeed) : mScript { inSeed }, mLayers(1, 1)
	{
		Script &s = mScript;
		mLayers.MapObjectToBroadPhaseLayer(0, BroadPhaseLayer(0));
		mSystem.Init(64, 0, 64, 64, mLayers, mObjectVsBroadPhase, mObjectPair);
		BodyInterface &bi = mSystem.GetBodyInterface();

		double origin = s(2) == 0? 10000.0 : 0.0;
		mOrigin = RVec3(Real(origin), 0, Real(-origin));

		uint32 num_bodies = 3 + s(8);
		for (uint32 i = 0; i < num_bodies; ++i)
		{
			uint32 kind = s(8);
			ShapeRefC shape = sShape(s, kind);
			RVec3 position = mOrigin + s.V(-2, 2);
			Quat rotation = s.Rot();
			EMotionType motion_type = EMotionType(s(3));
			if (kind == 7)
				motion_type = EMotionType::Static;
			BodyCreationSettings settings(shape, position, rotation, motion_type, 0);
			settings.mIsSensor = s(6) == 0;
			settings.mUserData = s(1000);
			settings.mLinearVelocity = s.V(-2, 2);
			settings.mAngularVelocity = s.V(-2, 2);
			mBodies.push_back(bi.CreateAndAddBody(settings, EActivation::Activate));
		}

		CharacterVirtualSettings settings;
		uint32 kind = s(8);
		settings.mShape = sShape(s, kind == 7? 8 : kind);
		RVec3 position = mOrigin + s.V(-1, 1);
		Quat rotation = s(2) == 0? Quat::sIdentity() : s.Rot();
		settings.mUp = s(3) == 0? s.V(-1, 1).NormalizedOr(Vec3::sAxisY()) : Vec3::sAxisY();
		uint32 padding = s(3);
		settings.mCharacterPadding = padding == 0? 0.02f : padding == 1? 0.0f : s.F(0, 0.1f);
		settings.mShapeOffset = s(2) == 0? Vec3::sZero() : s.V(-0.3f, 0.3f);
		settings.mBackFaceMode = EBackFaceMode(s(2));
		settings.mPredictiveContactDistance = s.F(0, 0.5f);
		settings.mCollisionTolerance = s(2) == 0? 1.0e-3f : s.F(0, 0.1f);
		settings.mMaxNumHits = s(2) == 0? 256 : 1 + s(5);
		const float cos_max_angle[] = { -1.0f, -0.5f, 0.5f, 0.999f };
		settings.mHitReductionCosMaxAngle = cos_max_angle[s(4)];
		settings.mEnhancedInternalEdgeRemoval = s(3) == 0;
		if (s(3) == 0)
			settings.mInnerBodyShape = new SphereShape(0.5f);
		settings.mID = CharacterID(77);
		mCharacter = new CharacterVirtual(&settings, position, rotation, 5, &mSystem);
		if (s(4) != 0)
			mCharacter->SetListener(&mListener);

		uint32 num_others = s(3);
		for (uint32 i = 0; i < num_others; ++i)
		{
			CharacterVirtualSettings other;
			uint32 other_kind = s(3);
			other.mShape = sShape(s, other_kind);
			RVec3 other_position = mOrigin + s.V(-2, 2);
			Quat other_rotation = s.Rot();
			other.mCharacterPadding = s.F(0, 0.1f);
			other.mID = CharacterID(100 + i);
			uint64 user_data = s(1000);
			mOthers.push_back(new CharacterVirtual(&other, other_position, other_rotation, user_data, &mSystem));
			mOthers.back()->SetLinearVelocity(s.V(-2, 2));
			mCollision.mList.Add(mOthers.back());
		}
		bool synthetic = s(2) == 0;
		if (synthetic)
		{
			for (uint32 i = 0; i < 2; ++i)
			{
				CharacterVirtualSettings dummy;
				dummy.mShape = new SphereShape(0.5f);
				RVec3 dummy_position = mOrigin + s.V(-2, 2);
				dummy.mCharacterPadding = s.F(0, 0.1f);
				dummy.mID = CharacterID(300 + i);
				uint64 user_data = s(1000);
				mCollision.mDummies[i] = new CharacterVirtual(&dummy, dummy_position, Quat::sIdentity(), user_data, &mSystem);
				mCollision.mDummies[i]->SetLinearVelocity(s.V(-2, 2));
			}
			float p = settings.mCharacterPadding;
			const Vec3 axes[] = { Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(0, -1, 0) };
			const float depths[] = { -0.01f, 0.0f, 0.1f * p, 0.25f * p, 0.3f * p, 0.1f, 0.1f, 0.5f };
			const float fractions[] = { 0.0f, 0.001f, 0.5f, 0.5f, 1.0f, 1.001f };
			// Many similar contacts of one character, so that the order of the hit reduction shows
			bool similar = s(2) == 0;
			if (similar)
			{
				// Low enough that the reduction runs, high enough that the bodies leave room
				mCharacter->SetMaxNumHits(3 + s(10));
				mCharacter->SetHitReductionCosMaxAngle(s(2) == 0? 0.5f : 0.999f);
			}
			for (uint32 n = 1 + s(16); n > 0; --n)
			{
				Hit hit;
				uint32 target = s(3);
				hit.mTarget = target < 2? target : 2 + s(min(num_bodies, 2U));
				hit.mPoint = s.V(-1, 1);
				uint32 axis = s(6);
				hit.mAxis = axis < 4? axes[axis] : s.V(-1, 1);
				uint32 depth = s(9);
				hit.mDepth = depth < 8? depths[depth] : s.F(-0.1f, 0.2f);
				uint32 fraction = s(7);
				hit.mFraction = fraction < 6? fractions[fraction] : s.F(0, 1.2f);
				hit.mSubShape = s(3);
				if (similar)
				{
					hit.mTarget = 0;
					hit.mAxis = Vec3(1, 0.6f * float(s(4)) - 0.9f, 0);
					hit.mDepth = s(2) == 0? 0.1f : 0.2f;
				}
				mCollision.mHits.push_back(hit);
			}
		}
		mCollision.mBodies = &mBodies;
		mCollision.mSystem = &mSystem;
		mCollision.mListener = &mListener;
		if (num_others > 0 || synthetic)
			mCharacter->SetCharacterVsCharacterCollision(&mCollision);

		uint32 ignored = s(num_bodies + 3);
		mIgnored = ignored < num_bodies? mBodies[ignored] : BodyID();
	}

	Script		mScript;
	BroadPhaseLayerInterfaceTable mLayers;
	ObjectVsBroadPhaseLayerFilter mObjectVsBroadPhase;
	ObjectLayerPairFilter mObjectPair;
	PhysicsSystem mSystem;
	Listener	mListener;
	RVec3		mOrigin;
	Array<BodyID> mBodies;
	Ref<CharacterVirtual> mCharacter;
	Array<Ref<CharacterVirtual>> mOthers;
	Collision	mCollision;
	BodyID		mIgnored;
};

static void sPut(Out &o, const CharacterContact &inC)
{
	o(inC.mBodyB.GetIndexAndSequenceNumber(), inC.mCharacterIDB.GetValue(), inC.mSubShapeIDB.GetValue());
	o(inC.mPosition, inC.mLinearVelocity, inC.mContactNormal, inC.mSurfaceNormal, inC.mDistance, inC.mFraction);
	o(uint32(inC.mMotionTypeB), inC.mIsSensorB, inC.mUserData, inC.mIsBackFacingContact, inC.mCharacterB != nullptr);
}

static void sContacts(In &i, Out &o)
{
	World w(i.Bits());
	Script &s = w.mScript;
	CharacterVirtual &c = *w.mCharacter;
	TempAllocatorMalloc allocator;
	IgnoreSingleBodyFilter body_filter(w.mIgnored);

	for (int query = 0; query < 3; ++query)
	{
		RVec3 position = c.GetPosition() + s.V(-0.3f, 0.3f);
		Vec3 movement = s(2) == 0? Vec3::sZero() : s.V(-1, 1);
		CharacterVirtual::TempContactList contacts(allocator);
		c.GetContactsAtPosition(position, movement, c.GetShape(), contacts, { }, { }, body_filter, { });
		o(uint32(contacts.size()), c.GetMaxHitsExceeded());
		for (const CharacterContact &contact : contacts)
			sPut(o, contact);

		CharacterVirtual::IgnoredContactList ignored(allocator);
		c.RemoveConflictingContacts(contacts, ignored);
		o(uint32(contacts.size()));
		for (const CharacterContact &contact : contacts)
			o(contact.mBodyB.GetIndexAndSequenceNumber(), contact.mDistance);
		o(uint32(ignored.size()));
		for (const CharacterContactKey &key : ignored)
			o(key.mBodyB.GetIndexAndSequenceNumber(), key.mCharacterIDB.GetValue(), key.mSubShapeIDB.GetValue());

		Quat rotation = s.Rot();
		RVec3 base_offset = c.GetPosition() + s.V(-1, 1);
		float max_separation = s.F(0, 0.3f);
		Recorder recorder;
		c.CheckCollision(position, rotation, movement, max_separation, c.GetShape(), base_offset, recorder, { }, { }, body_filter, { });
		o(uint32(recorder.mHits.size()));
		for (uint32 v : recorder.mHits)
			o(v);
	}
	w.mListener.Write(o);
}

static void sSweep(In &i, Out &o)
{
	World w(i.Bits());
	Script &s = w.mScript;
	CharacterVirtual &c = *w.mCharacter;
	TempAllocatorMalloc allocator;
	IgnoreSingleBodyFilter body_filter(w.mIgnored);

	// To cast each child for the character padding
	if (s(2) == 0)
		c.SetShape(sCompound(s), FLT_MAX, { }, { }, body_filter, { }, allocator);

	CharacterVirtual::TempContactList contacts(allocator);
	c.GetContactsAtPosition(c.GetPosition(), Vec3::sZero(), c.GetShape(), contacts, { }, { }, body_filter, { });

	for (int sweep = 0; sweep < 8; ++sweep)
	{
		CharacterVirtual::IgnoredContactList ignored(allocator);
		for (const CharacterContact &contact : contacts)
			if (s(4) == 0)
				ignored.emplace_back(contact);
		RVec3 position = c.GetPosition() + s.V(-1, 1);
		Vec3 displacement = s(8) == 0? s.V(-1.0e-4f, 1.0e-4f) : s.V(-4, 4);

		CharacterContact first;
		bool found = c.GetFirstContactForSweep(position, displacement, first, ignored, { }, { }, body_filter, { });
		o(found);
		if (found)
			sPut(o, first);

		CharacterContact valid;
		found = c.ValidateMovement(position, displacement, valid, ignored, { }, { }, body_filter, { });
		o(found);
		if (found)
			sPut(o, valid);
	}
	w.mListener.Write(o);
}

static void sTracking(In &i, Out &o)
{
	World w(i.Bits());
	Script &s = w.mScript;
	CharacterVirtual &c = *w.mCharacter;

	CharacterVirtualSettings dummy_settings;
	dummy_settings.mShape = new SphereShape(1);
	dummy_settings.mID = CharacterID(200);
	Ref<CharacterVirtual> dummy = new CharacterVirtual(&dummy_settings, RVec3::sZero(), Quat::sIdentity(), 0, &w.mSystem);

	Array<CharacterContact> pool;
	for (int n = 0; n < 40; ++n)
	{
		CharacterContact contact;
		uint32 id = s(8), sub_shape = s(4);
		if (s(3) == 0)
		{
			contact.mCharacterIDB = CharacterID(id);
			contact.mCharacterB = dummy;
		}
		else
			contact.mBodyB = BodyID(id);
		contact.mSubShapeIDB.SetValue(sub_shape);
		contact.mUserData = s(1000);
		pool.push_back(contact);
	}

	int depth = 0;
	for (int op = 0; op < 80; ++op)
		switch (s(10))
		{
		case 0:
			c.StartTrackingContactChanges();
			++depth;
			break;

		case 1:
		case 2:
			if (depth > 0)
			{
				c.FinishTrackingContactChanges();
				--depth;
			}
			break;

		case 3:
			o(c.ValidateContact(pool[s(40)]));
			break;

		case 4:
			if (s(4) == 0)
				c.SetListener(c.GetListener() == nullptr? &w.mListener : nullptr);
			break;

		default:
		{
			const CharacterContact &contact = pool[s(40)];
			CharacterContactSettings settings;
			settings.mCanPushCharacter = s(2) == 0;
			settings.mCanReceiveImpulses = s(2) == 0;
			c.ContactAdded(contact, settings);
			o(settings.mCanPushCharacter, settings.mCanReceiveImpulses);
			break;
		}
		}
	for (; depth > 0; --depth)
		c.FinishTrackingContactChanges();
	w.mListener.Write(o);
}

Register sContactsModule("phys.character_contacts", { { "contacts", sContacts } });
Register sSweepModule("phys.character_sweep", { { "sweep", sSweep } });
Register sTrackingModule("phys.character_tracking", { { "tracking", sTracking } });

}
