// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/SimShapeFilter.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace {

class Layers : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer)); }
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

	std::mt19937 mBits;
};

/// Records all callbacks of an update in their order
class Log : public ContactListener, public SimShapeFilter
{
public:
	void		Pair(uint32 inKind, const Body &inBody1, const Body &inBody2)
	{
		++mNumCallbacks;
		mLog(inKind, inBody1.GetID().GetIndex(), inBody2.GetID().GetIndex());
	}

	ValidateResult OnContactValidate(const Body &inBody1, const Body &inBody2, RVec3Arg inBaseOffset, const CollideShapeResult &inResult) override
	{
		Pair(0, inBody1, inBody2);
		mLog(inBaseOffset, inResult.mPenetrationAxis, inResult.mPenetrationDepth, inResult.mSubShapeID1.GetValue(), inResult.mSubShapeID2.GetValue());
		uint32 v = inResult.mSubShapeID1.GetValue() + inResult.mSubShapeID2.GetValue();
		switch (mValidateMode)
		{
		case 0:		return ValidateResult::AcceptAllContactsForThisBodyPair;
		case 1:		return v % 3 == 0? ValidateResult::RejectContact : ValidateResult::AcceptContact;
		default:	return v % 8 == 7? ValidateResult::RejectAllContactsForThisBodyPair : v % 8 == 6? ValidateResult::AcceptAllContactsForThisBodyPair : v % 8 == 5? ValidateResult::RejectContact : ValidateResult::AcceptContact;
		}
	}

	void		Manifold(uint32 inKind, const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, const ContactSettings &inSettings)
	{
		Pair(inKind, inBody1, inBody2);
		mLog(inManifold.mBaseOffset, inManifold.mWorldSpaceNormal, inManifold.mPenetrationDepth, inManifold.mSubShapeID1.GetValue(), inManifold.mSubShapeID2.GetValue(), inSettings.mIsSensor, uint32(inManifold.mRelativeContactPointsOn1.size()));
		for (Vec3 p : inManifold.mRelativeContactPointsOn1)
			mLog(p);
		for (Vec3 p : inManifold.mRelativeContactPointsOn2)
			mLog(p);
	}

	void		OnContactAdded(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) override		{ Manifold(1, inBody1, inBody2, inManifold, ioSettings); }
	void		OnContactPersisted(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) override	{ Manifold(2, inBody1, inBody2, inManifold, ioSettings); }

	bool		ShouldCollide(const Body &inBody1, const Shape *inShape1, const SubShapeID &inID1, const Body &inBody2, const Shape *inShape2, const SubShapeID &inID2) const override
	{
		const_cast<Log *>(this)->Pair(3, inBody1, inBody2);
		const_cast<Log *>(this)->mLog(uint32(inShape1->GetSubType()), inID1.GetValue(), uint32(inShape2->GetSubType()), inID2.GetValue());
		return (inBody1.GetID().GetIndex() + inBody2.GetID().GetIndex()) % 3 != 0;
	}

	uint32		mValidateMode = 0;
	uint32		mNumCallbacks = 0;
	Out			mLog;
};

/// Gives hits of many parts of two bodies, as a compound shape would: up to 63, in up to 64 directions
void sHits(uint32 inSeed, CollideShapeCollector &ioCollector)
{
	Random random(inSeed);
	uint32 r = random();
	const uint32 num_directions[] = { 1, 3, 64 };
	uint32 num_hits = r % 64, num = num_directions[(r >> 6) % 3];
	Vec3 directions[64];
	for (Vec3 &d : directions)
		d = (random.Range3(-1, 1) + Vec3(0, 0, 1.1f)).Normalized() * ((random() & 1) != 0? 1.0f : -1.0f);
	for (uint32 i = 0; i < num_hits && !ioCollector.ShouldEarlyOut(); ++i)
	{
		uint32 h = random();
		Vec3 normal = (directions[num == 64? i : h % num] + random.Range3(-0.03f, 0.03f)).Normalized();
		CollideShapeResult result;
		result.mPenetrationAxis = normal * random.Range(0.5f, 2.0f);
		result.mPenetrationDepth = 0.01f * float(int((h >> 6) % 4) - 1);
		result.mContactPointOn1 = random.Range3(-1, 1);
		result.mContactPointOn2 = result.mContactPointOn1 - normal * result.mPenetrationDepth;
		result.mSubShapeID1.SetValue(i);
		result.mSubShapeID2.SetValue((h >> 10) % 6);
		if ((h >> 13) % 4 != 0)
		{
			Vec3 x = normal.GetNormalizedPerpendicular(), y = normal.Cross(x);
			float size = random.Range(0.2f, 1.5f);
			const float corners[] = { 1, 1, -1, -1 };
			for (int c = 0; c < 4; ++c)
			{
				result.mShape1Face.push_back(result.mContactPointOn1 + corners[c] * x + corners[(c + 3) % 4] * y);
				result.mShape2Face.push_back(result.mContactPointOn2 + size * (corners[3 - c] * x + corners[(6 - c) % 4] * y));
			}
		}
		ioCollector.AddHit(result);
	}
}

/// 3 updates of bodies that overlap. With inHits the collisions of the shapes are replaced by those of sHits.
void sUpdate(In &i, Out &o, bool inHits)
{
	uint32 seed = i.Bits();
	Random random(seed);
	uint32 r = random();

	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter object_vs_object;
	PhysicsSystem system;
	system.Init(8, 0, 64, 1024, layers, object_vs_broad_phase, object_vs_object);
	Log log;
	log.mValidateMode = (r >> 7) % 3;
	system.SetContactListener(&log);
	if ((r >> 6) % 2 != 0)
		system.SetSimShapeFilter(&log);
	PhysicsSettings settings;
	settings.mInternalEdgeRemovalVertexToleranceSq = 1.0e-6f; // Not the default
	settings.mUseManifoldReduction = r % 4 != 0;
	settings.mUseBodyPairContactCache = (r >> 2) % 4 != 0;
	settings.mCheckActiveEdges = (r >> 4) % 4 != 0;
	settings.mMaxInFlightBodyPairs = (r >> 9) % 2 != 0? 1 : 16384;
	if ((r >> 14) % 2 != 0)
		settings.mNumPositionSteps = 0; // The bodies hardly move, so the next update uses the contacts again
	system.SetPhysicsSettings(settings);

	system.SetSimCollideBodyVsBody([&log, inHits, seed](const Body &inBody1, const Body &inBody2, Mat44Arg inTransform1, Mat44Arg inTransform2, CollideShapeSettings &ioSettings, CollideShapeCollector &ioCollector, const ShapeFilter &inFilter)
	{
		log.Pair(4, inBody1, inBody2);
		log.mLog(inTransform1, inTransform2, uint32(ioSettings.mActiveEdgeMode), uint32(ioSettings.mCollectFacesMode), ioSettings.mMaxSeparationDistance, ioSettings.mActiveEdgeMovementDirection, ioSettings.mInternalEdgeRemovalVertexToleranceSq);
		if (inHits)
			sHits(seed + 100 * inBody1.GetID().GetIndex() + inBody2.GetID().GetIndex(), ioCollector);
		else
			PhysicsSystem::sDefaultSimCollideBodyVsBody(inBody1, inBody2, inTransform1, inTransform2, ioSettings, ioCollector, inFilter);
	});

	Ref<GroupFilterTable> group_filter = new GroupFilterTable(5);
	group_filter->DisableCollision(0, 1);
	group_filter->DisableCollision(2, 3);
	RefConst<Shape> shapes[] = { new BoxShape(Vec3(0.5f, 1.0f, 0.7f)), new SphereShape(0.8f), new BoxShape(Vec3(1.0f, 0.25f, 0.5f), 0.0f) };
	BodyInterface &bodies = system.GetBodyInterface();
	Array<BodyID> ids;
	for (uint32 b = 0; b < 2 + (r >> 11) % 3; ++b)
	{
		uint32 s = random();
		EMotionType motion = b == 0? EMotionType::Dynamic : EMotionType(min(s % 4, 2U));
		bool activate = motion != EMotionType::Static && (s >> 10) % 4 != 0;
		RVec3 position(random.Range3(-0.8f, 0.8f));
		Vec3 rotation = random.Range3(-1, 1);
		Vec3 velocity = random.Range3(-0.3f, 0.3f);
		BodyCreationSettings body(shapes[(s >> 2) % 3], position, Quat(rotation.GetX(), rotation.GetY(), rotation.GetZ(), 1.0f).Normalized(), motion, ObjectLayer(motion == EMotionType::Static? 0 : 1));
		body.mIsSensor = (s >> 4) % 4 == 0;
		body.mUseManifoldReduction = (s >> 6) % 4 != 0;
		body.mEnhancedInternalEdgeRemoval = (s >> 8) % 2 != 0;
		body.mCollideKinematicVsNonDynamic = (s >> 9) % 2 != 0;
		if ((r >> 10) % 2 != 0)
			body.mCollisionGroup = CollisionGroup(group_filter, 0, b);
		if (activate)
			body.mLinearVelocity = velocity;
		ids.push_back(bodies.CreateAndAddBody(body, activate? EActivation::Activate : EActivation::DontActivate));
	}

	TempAllocatorMalloc allocator;
	JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
	for (int step = 0; step < 3; ++step)
	{
		if (step == 2 && (r >> 13) % 2 != 0)
			bodies.InvalidateContactCache(ids[1]);
		o(uint32(system.Update(1.0f / 1000.0f, 1, &allocator, &jobs)));
		o(log.mNumCallbacks, HashBytes(log.mLog.mWords.data(), uint(log.mLog.mWords.size() * sizeof(uint32))));
		log.mNumCallbacks = 0;
		log.mLog.mWords.clear();
		for (BodyID id : ids)
			o(bodies.IsActive(id), system.WereBodiesInContact(ids[0], id), bodies.GetLinearVelocity(id), bodies.GetAngularVelocity(id));
	}
}

Register sProcessPair("physics.process_pair", {
	{ "shapes", [](In &i, Out &o) { sUpdate(i, o, false); } },
	{ "hits", [](In &i, Out &o) { sUpdate(i, o, true); } },
});

} // namespace
