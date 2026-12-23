// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/SimShapeFilter.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyContactListener.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>

// The search and the planes are private
#define private public
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#undef private
#include <Jolt/Physics/SoftBody/SoftBodyUpdateContext.h>

namespace {

/// Two broad phase layers; the object layers 0 to 2 use a table of 9 bits
class Layers : public BroadPhaseLayerInterface, public ObjectVsBroadPhaseLayerFilter, public ObjectLayerPairFilter
{
public:
	uint		GetNumBroadPhaseLayers() const override								{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override			{ return BroadPhaseLayer(uint8(inLayer % 2)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override				{ return ""; }
#endif
	bool		ShouldCollide(ObjectLayer inLayer, BroadPhaseLayer inBP) const override	{ return (mLayerVsBroadPhase >> (2 * inLayer + uint8(inBP.GetValue()))) & 1; }
	bool		ShouldCollide(ObjectLayer inA, ObjectLayer inB) const override		{ return (mLayerPairs >> (3 * inA + inB)) & 1; }

	int			mLayerVsBroadPhase = 0;
	int			mLayerPairs = 0;
};

/// What the listener does with a body
struct Mode
{
	int			mMode;
	float		mScale1, mScale2, mInertiaScale2;
};

class Listener : public SoftBodyContactListener
{
public:
	SoftBodyValidateResult OnSoftBodyContactValidate(const Body &inSoftBody, const Body &inOtherBody, SoftBodyContactSettings &ioSettings) override
	{
		sPush(mLog, inSoftBody.GetID().GetIndexAndSequenceNumber());
		sPush(mLog, inOtherBody.GetID().GetIndexAndSequenceNumber());
		sPush(mLog, ioSettings.mIsSensor);
		const Mode &mode = mModes[inOtherBody.GetUserData()];
		switch (mode.mMode)
		{
		case 1:	ioSettings.mInvMassScale2 = mode.mScale2; ioSettings.mInvInertiaScale2 = mode.mInertiaScale2; break;
		case 2:	ioSettings.mInvMassScale1 = mode.mScale1; break;
		case 3:	ioSettings.mInvMassScale2 = 0.0f; break;
		case 4:	ioSettings.mInvMassScale1 = 0.0f; break;
		case 5:	ioSettings.mIsSensor = !ioSettings.mIsSensor; break;
		case 6:	return SoftBodyValidateResult::RejectContact;
		case 7:	ioSettings.mInvMassScale1 = 0.0f; ioSettings.mInvMassScale2 = 0.0f; ioSettings.mInvInertiaScale2 = mode.mInertiaScale2; break;
		default: break;
		}
		return SoftBodyValidateResult::AcceptContact;
	}

	std::vector<Mode> mModes;
	Words		mLog;
};

/// Rejects shapes by the user data of the body and of the shape
class Filter : public SimShapeFilter
{
public:
	bool		ShouldCollide(const Body &inBody1, const Shape *inShape1, const SubShapeID &inID1, const Body &inBody2, const Shape *inShape2, const SubShapeID &inID2) const override
	{
		sPush(mLog, inBody1.GetID().GetIndexAndSequenceNumber());
		sPush(mLog, int(inShape1->GetSubType()));
		sPush(mLog, inID1.GetValue());
		sPush(mLog, inBody2.GetID().GetIndexAndSequenceNumber());
		sPush(mLog, int(inShape2->GetSubType()));
		sPush(mLog, inID2.GetValue());
		return ((uint32(inShape2->GetUserData()) + uint32(inBody2.GetUserData())) % uint32(mModulus)) != 0;
	}

	int			mModulus = 1;
	mutable Words mLog;
};

/// A filter that is not symmetric, to see the order of the two groups
class OrderFilter : public GroupFilter
{
public:
	bool		CanCollide(const CollisionGroup &inGroup1, const CollisionGroup &inGroup2) const override
	{
		return (inGroup1.GetSubGroupID() + 2 * inGroup2.GetSubGroupID()) % 3 != 0;
	}
};

/// Also not symmetric
float sCombine(const Body &inBody1, const SubShapeID &, const Body &inBody2, const SubShapeID &)
{
	return inBody1.GetFriction() + 2.0f * inBody2.GetRestitution();
}

float sCombineRestitution(const Body &inBody1, const SubShapeID &, const Body &inBody2, const SubShapeID &)
{
	return inBody1.GetRestitution() + 3.0f * inBody2.GetFriction();
}

RefConst<Shape> sShape(In &i, bool &outStaticOnly)
{
	outStaticOnly = false;
	Ref<Shape> shape;
	int kind = i.Int(0, 13);
	switch (kind)
	{
	case 0:		shape = new SphereShape(i.Range(0.2f, 2.0f)); break;
	case 1:		shape = new BoxShape(i.V3(0.2f, 2.0f), 0.05f); break;
	case 2:		{ float h = i.Range(0.1f, 1.5f), r = i.Range(0.1f, 1.0f); shape = new CapsuleShape(h, r); break; }
	case 3:		{ float h = i.Range(0.5f, 1.5f), t = i.Range(0.1f, 0.6f), b = i.Range(0.1f, 0.6f); shape = TaperedCapsuleShapeSettings(h, t, b).Create().Get(); break; }
	case 4:		{ float h = i.Range(0.2f, 1.5f), r = i.Range(0.2f, 1.0f); shape = new CylinderShape(h, r); break; }
	case 5:		{ float h = i.Range(0.5f, 1.5f), t = i.Range(0.2f, 0.9f), b = i.Range(0.2f, 0.9f); shape = TaperedCylinderShapeSettings(h, t, b).Create().Get(); break; }
	case 6:
		{
			Array<Vec3> points;
			for (int p = 0; p < 8; ++p)
				points.push_back(Vec3((p & 1) != 0? 1.0f : -1.0f, (p & 2) != 0? 1.0f : -1.0f, (p & 4) != 0? 1.0f : -1.0f) * i.Range(0.3f, 1.5f));
			shape = ConvexHullShapeSettings(points).Create().Get();
			break;
		}
	case 7:		{ Vec3 v1 = i.V3(-2, 2), v2 = i.V3(-2, 2), v3 = i.V3(-2, 2); shape = new TriangleShape(v1, v2, v3); outStaticOnly = true; break; }
	case 8:		{ Vec3 n = i.Dir(); shape = new PlaneShape(Plane(n, i.Range(-1, 1)), nullptr, 5.0f); outStaticOnly = true; break; }
	case 9:
		{
			TriangleList triangles;
			float h[9];
			for (float &v : h)
				v = i.Range(-0.5f, 0.5f);
			auto at = [&h](int x, int z) { return Float3(float(x - 1) * 2.0f, h[3 * z + x], float(z - 1) * 2.0f); };
			for (int x = 0; x < 2; ++x)
				for (int z = 0; z < 2; ++z)
				{
					triangles.push_back(Triangle(at(x, z), at(x, z + 1), at(x + 1, z + 1)));
					triangles.push_back(Triangle(at(x, z), at(x + 1, z + 1), at(x + 1, z)));
				}
			shape = MeshShapeSettings(triangles).Create().Get();
			outStaticOnly = true;
			break;
		}
	case 10:	{ Vec3 h = i.V3(0.3f, 1.5f), s = i.V3(0.5f, 1.5f); shape = new ScaledShape(new BoxShape(h, 0.05f), s); break; }
	case 11:	{ Vec3 p = i.V3(-1, 1); Quat q = i.Rot(); shape = new RotatedTranslatedShape(p, q, new CapsuleShape(0.5f, 0.4f)); break; }
	case 12:	{ Vec3 offset = i.V3(-1, 1); shape = new OffsetCenterOfMassShape(new SphereShape(i.Range(0.3f, 1.5f)), offset); break; }
	default:	shape = new EmptyShape; outStaticOnly = true; break;
	}
	shape->SetUserData(uint64(i.Int(0, 7)));
	return shape;
}

/// Small spheres far apart: the bounds of the soft body, with the vertex radius, decide which of them are found
RefConst<Shape> sCompound(In &i, bool &outStaticOnly)
{
	outStaticOnly = false;
	StaticCompoundShapeSettings compound;
	for (int c = i.Int(2, 6); c > 0; --c)
	{
		Vec3 p = i.V3(-4, 4);
		compound.AddShape(p, Quat::sIdentity(), new SphereShape(i.Range(0.1f, 0.5f)));
	}
	Ref<Shape> shape = compound.Create().Get();
	shape->SetUserData(uint64(i.Int(0, 7)));
	return shape;
}

/// A height field with holes, or a compound that changed after it was made
RefConst<Shape> sHeightFieldOrMutable(In &i, bool &outStaticOnly)
{
	outStaticOnly = i.Int(0, 1) == 0;
	Ref<Shape> shape;
	if (outStaticOnly)
	{
		uint32 n = uint32(i.Int(4, 7));
		Array<float> samples;
		for (uint32 s = 0; s < n * n; ++s)
			samples.push_back(i.Int(0, 11) == 0? HeightFieldShapeConstants::cNoCollisionValue : i.Range(-1, 1));
		Vec3 scale = i.V3(0.5f, 1.5f);
		HeightFieldShapeSettings settings(samples.data(), Vec3(-0.5f * float(n - 1), 0, -0.5f * float(n - 1)) * scale, scale, n);
		settings.mBlockSize = 2;
		shape = settings.Create().Get();
	}
	else
	{
		MutableCompoundShapeSettings settings;
		for (int c = 0; c < 4; ++c)
		{
			Vec3 p = i.V3(-2, 2), half_extent = i.V3(0.2f, 1);
			Quat q = i.Rot();
			settings.AddShape(p, q, new BoxShape(half_extent, 0.05f));
		}
		Ref<MutableCompoundShape> compound = StaticCast<MutableCompoundShape>(settings.Create().Get());
		Vec3 p = i.V3(-3, 3);
		Quat q = i.Rot();
		compound->ModifyShape(1, p, q);
		compound->RemoveShape(0);
		shape = compound;
	}
	shape->SetUserData(uint64(i.Int(0, 7)));
	return shape;
}

void sLeaves(Out &o, const Array<SoftBodyMotionProperties::LeafShape> &inShapes)
{
	o(uint32(inShapes.size()));
	for (const auto &leaf : inShapes)
		o(leaf.mTransform, leaf.mScale, int(leaf.mShape->GetSubType()), uint32(leaf.mShape->GetUserData()));
}

/// Bodies around one soft body: the found shapes and sensors, the calls, the planes of the vertices and the sensors
void sCollide(In &i, Out &o, bool inDense, bool inCompounds = false, RefConst<Shape> (*inShape)(In &, bool &) = sShape)
{
	Layers layers;
	layers.mLayerVsBroadPhase = i.Int(0, 3) == 0? i.Int(0, 63) : 63;
	layers.mLayerPairs = i.Int(0, 3) == 0? i.Int(0, 511) : 511;
	PhysicsSystem system;
	system.Init(64, 0, 64, 64, layers, layers, layers);
	BodyInterface &bi = system.GetBodyInterfaceNoLock();
	if (i.Int(0, 1) != 0)
	{
		system.SetCombineFriction(sCombine);
		system.SetCombineRestitution(sCombineRestitution);
	}
	Ref<OrderFilter> order_filter = new OrderFilter;

	Ref<GroupFilterTable> groups = new GroupFilterTable(4);
	int disabled = i.Int(0, 63);
	for (int a = 1, bit = 0; a < 4; ++a)
		for (int b = 0; b < a; ++b, ++bit)
			if ((disabled >> bit) & 1)
				groups->DisableCollision(a, b);
	auto group = [&](CollisionGroup &outGroup) {
		if (i.Int(0, inDense? 0 : 2) == 0)
		{
			int id = i.Int(0, 1), sub = i.Int(0, 3);
			const GroupFilter *filter = i.Int(0, 2) == 0? static_cast<const GroupFilter *>(order_filter) : groups.GetPtr();
			outGroup = CollisionGroup(filter, CollisionGroup::GroupID(id), CollisionGroup::SubGroupID(sub));
		}
	};

	RVec3 base = i.Int(0, 3) == 0? RVec3(100000, -100000, 100000) : RVec3::sZero();

	// The soft body
	Ref<SoftBodySharedSettings> shared = new SoftBodySharedSettings;
	int num_vertices = i.Int(0, inDense? 2 : 7) == 0? i.Int(65, 80) : i.Int(2, inDense? 4 : 16);
	bool all_kinematic = i.Int(0, 5) == 0;
	bool first_batch_far = inDense || i.Int(0, 1) != 0; // Then only the later batches can touch a body
	for (int v = 0; v < num_vertices; ++v)
	{
		SoftBodySharedSettings::Vertex vertex;
		Vec3 p = i.V3(-3, 3);
		if (first_batch_far && num_vertices > 64 && v < 64)
			p += Vec3(1000, 1000, 1000);
		p.StoreFloat3(&vertex.mPosition);
		vertex.mInvMass = i.Int(0, 7) == 0? 0.0f : i.Range(0.1f, 2.0f);
		if (v == 0 || all_kinematic)
			vertex.mInvMass = 0.0f; // Then the body has no inertia to decompose
		shared->mVertices.push_back(vertex);
	}
	shared->Optimize();
	Vec3 position = i.V3(-1, 1);
	Quat rotation = i.Rot();
	SoftBodyCreationSettings soft_settings(shared, base + position, rotation, ObjectLayer(i.Int(0, 2)));
	soft_settings.mMakeRotationIdentity = i.Int(0, 1) != 0;
	soft_settings.mVertexRadius = inCompounds? i.Range(0.5f, 1.5f) : i.Int(0, 1) != 0? i.Range(0.0f, 0.5f) : 0.0f;
	soft_settings.mFriction = i.Range(0, 1);
	soft_settings.mRestitution = i.Range(0, 1);
	group(soft_settings.mCollisionGroup);
	Body *soft_body = bi.CreateSoftBody(soft_settings);
	bool is_added = i.Int(0, 1) != 0; // A soft body that is added is in the broad phase
	if (is_added)
		bi.AddBody(soft_body->GetID(), EActivation::Activate);

	// Another soft body, which is never hit
	if (i.Int(0, 7) == 0)
		bi.CreateAndAddSoftBody(SoftBodyCreationSettings(shared, base + position, Quat::sIdentity(), ObjectLayer(i.Int(0, 2))), EActivation::Activate);

	// The other bodies
	Listener listener;
	listener.mModes.resize(64);
	std::vector<BodyID> ids;
	int num_bodies = inDense? i.Int(8, 12) : i.Int(0, 7) == 0? i.Int(16, 32) : i.Int(0, 6);
	for (int b = 0; b < num_bodies; ++b)
	{
		bool static_only;
		RefConst<Shape> shape = inShape(i, static_only);
		Vec3 p = inDense? i.V3(-2, 2) : i.V3(-4, 4);
		Quat q = i.Rot();
		EMotionType motion = EMotionType(i.Int(0, 2));
		if (static_only)
			motion = EMotionType::Static;
		BodyCreationSettings settings(shape, base + p, q, motion, ObjectLayer(i.Int(0, 2)));
		settings.mIsSensor = i.Int(0, 3) == 0;
		settings.mFriction = i.Range(0, 1);
		settings.mRestitution = i.Range(0, 1);
		settings.mUserData = uint64(b);
		if (motion != EMotionType::Static)
		{
			settings.mLinearVelocity = i.V3(-5, 5);
			settings.mAngularVelocity = i.V3(-3, 3);
			if (i.Int(0, 3) == 0)
				settings.mAllowedDOFs = EAllowedDOFs(i.Int(1, 63));
		}
		group(settings.mCollisionGroup);
		ids.push_back(bi.CreateAndAddBody(settings, EActivation::Activate));

		Mode &mode = listener.mModes[b];
		mode.mMode = i.Int(0, 11);
		mode.mScale1 = i.Range(0, 2);
		mode.mScale2 = i.Range(0, 2);
		mode.mInertiaScale2 = i.Range(0, 2);
	}
	if (i.Int(0, 1) != 0)
		system.OptimizeBroadPhase();

	// Moved bodies have a wider box in the broad phase
	for (const BodyID &id : ids)
		if (i.Int(0, 3) == 0)
		{
			Vec3 delta = i.V3(-3, 3);
			Quat q = i.Rot();
			bi.SetPositionAndRotation(id, bi.GetPosition(id) + delta, q, EActivation::DontActivate);
		}

	// The bounds of the soft body as the last update left them
	SoftBodyMotionProperties &mp = *static_cast<SoftBodyMotionProperties *>(soft_body->GetMotionProperties());
	if (i.Int(0, 1) != 0)
	{
		Vec3 delta = i.V3(-2, 2);
		mp.mLocalPredictedBounds.Translate(delta);
	}

	Filter filter;
	filter.mModulus = i.Int(2, 8);
	SoftBodyUpdateContext context;
	context.mBody = soft_body;
	context.mMotionProperties = &mp;
	context.mContactListener = inDense || i.Int(0, 2) != 0? &listener : nullptr;
	context.mSimShapeFilter = i.Int(0, 2) == 0? &filter : nullptr;
	context.mCenterOfMassTransform = soft_body->GetCenterOfMassTransform();
	mp.DetermineCollidingShapes(context, system, system.GetBodyLockInterfaceNoLock());

	o(uint32(listener.mLog.size()));
	for (uint32 w : listener.mLog)
		o(w);
	o(uint32(filter.mLog.size()));
	for (uint32 w : filter.mLog)
		o(w);

	o(uint32(mp.mCollidingShapes.size()));
	for (const auto &cs : mp.mCollidingShapes)
	{
		o(cs.mBodyID.GetIndexAndSequenceNumber(), cs.mCenterOfMassTransform);
		sLeaves(o, cs.mShapes);
		o(int(cs.mMotionType), cs.mFriction, cs.mRestitution, cs.mSoftBodyInvMassScale, cs.mUpdateVelocities);
		if (cs.mMotionType == EMotionType::Dynamic)
			o(cs.mInvMass, cs.mInvInertia, cs.mLinearVelocity, cs.mAngularVelocity, cs.mOriginalLinearVelocity, cs.mOriginalAngularVelocity);
	}
	o(uint32(mp.mCollidingSensors.size()));
	for (const auto &cs : mp.mCollidingSensors)
	{
		o(cs.mBodyID.GetIndexAndSequenceNumber(), cs.mCenterOfMassTransform);
		sLeaves(o, cs.mShapes);
	}

	// The planes, in batches
	for (SoftBodyVertex &v : mp.mVertices)
	{
		v.mCollisionPlane = Plane(Vec3::sZero(), 0);
		v.mCollidingShapeIndex = -1;
		v.mLargestPenetration = -FLT_MAX;
	}
	int batch = i.Int(0, 1) != 0? 64 : i.Int(1, 8);
	for (int v = 0; v < num_vertices; v += batch)
		mp.DetermineCollisionPlanes(v, min(batch, num_vertices - v));
	for (const SoftBodyVertex &v : mp.mVertices)
		o(v.mCollisionPlane.GetNormal(), v.mCollisionPlane.GetConstant(), v.mLargestPenetration, v.mCollidingShapeIndex);

	// The sensors. A NaN forgets the penetrations before it, so some vertices get one.
	for (SoftBodyVertex &v : mp.mVertices)
		if (i.Int(0, 7) == 0)
			v.mPosition = Vec3(std::numeric_limits<float>::quiet_NaN(), v.mPosition.GetY(), v.mPosition.GetZ());
	for (auto &cs : mp.mCollidingSensors)
	{
		mp.DetermineSensorCollisions(cs);
		o(cs.mHasContact);
	}
}

Register sSoftBodyCollide("phys.soft_body_collide", {
	{ "collide", [](In &i, Out &o) { sCollide(i, o, false); } },
	// Many bodies close to a soft body with few vertices, or with contacts only after the first batch
	{ "dense", [](In &i, Out &o) { sCollide(i, o, true); } },
	{ "compounds", [](In &i, Out &o) { sCollide(i, o, false, true, sCompound); } } });

// In a second file, or the first would be too large
Register sSoftBodyCollideShapes("phys.soft_body_collide_shapes", {
	{ "height_fields_and_mutable_compounds", [](In &i, Out &o) { sCollide(i, o, false, false, sHeightFieldOrMutable); } } });

} // namespace
