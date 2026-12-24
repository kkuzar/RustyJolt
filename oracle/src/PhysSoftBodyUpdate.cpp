// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyContactListener.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>

// The collision step and the groups are private
#define private public
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#undef private
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyManifold.h>
#include <Jolt/Physics/SoftBody/SoftBodyUpdateContext.h>

namespace {

using Settings = SoftBodySharedSettings;

class Layers final : public BroadPhaseLayerInterface, public ObjectVsBroadPhaseLayerFilter, public ObjectLayerPairFilter
{
public:
	uint				GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer		GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *		GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
	bool				ShouldCollide(ObjectLayer, BroadPhaseLayer) const override	{ return true; }
	bool				ShouldCollide(ObjectLayer, ObjectLayer) const override		{ return true; }
};

/// ApplyCollisionConstraintsAndUpdateVelocities with given planes, for all motion types
void sCollision(In &i, Out &o)
{
	Settings settings;
	SoftBodyMotionProperties mp;
	mp.mSettings = &settings;
	settings.SetEmbedded();
	mp.mVertexRadius = i.Int(0, 1) != 0? i.Range(0, 0.2f) : 0.0f;

	SoftBodyUpdateContext context;
	context.mGravity = i.Int(0, 3) == 0? Vec3::sZero() : i.V3(-10, 10);
	context.mSubStepDeltaTime = i.Range(0.001f, 0.02f);

	int num_shapes = i.Int(1, 3);
	for (int s = 0; s < num_shapes; ++s)
	{
		SoftBodyMotionProperties::CollidingShape cs;
		cs.mCenterOfMassTransform = i.Transform(2);
		cs.mMotionType = EMotionType(i.Int(0, 2));
		cs.mInvMass = i.Int(0, 3) == 0? 0.0f : i.Range(0, 2);
		cs.mFriction = i.Int(0, 3) == 0? 0.0f : i.Range(0, 2);
		cs.mRestitution = i.Int(0, 3) == 0? 0.0f : i.Range(0, 1);
		cs.mSoftBodyInvMassScale = i.Int(0, 3) == 0? 0.0f : i.Range(0, 2);
		cs.mUpdateVelocities = false;
		Vec3 diagonal = i.V3(0, 2);
		if (i.Int(0, 3) == 0)
			diagonal = Vec3::sZero();
		Mat44 rotation = Mat44::sRotation(i.Rot());
		cs.mInvInertia = rotation.Multiply3x3(Mat44::sScale(diagonal)).Multiply3x3RightTransposed(rotation);
		cs.mLinearVelocity = i.V3(-2, 2);
		cs.mAngularVelocity = i.V3(-2, 2);
		if (i.Int(0, 2) == 0)
			cs.mLinearVelocity = cs.mAngularVelocity = Vec3::sZero();
		cs.mOriginalLinearVelocity = cs.mLinearVelocity;
		cs.mOriginalAngularVelocity = cs.mAngularVelocity;
		mp.mCollidingShapes.push_back(cs);
	}

	int num_vertices = i.Int(1, 8);
	for (int n = 0; n < num_vertices; ++n)
	{
		SoftBodyVertex v;
		v.ResetCollision();
		v.mPosition = i.V3(-0.5f, 0.5f);
		v.mPreviousPosition = i.Int(0, 7) == 0? v.mPosition : v.mPosition + i.V3(-0.05f, 0.05f);
		v.mVelocity = i.V3(-3, 3);
		v.mInvMass = i.Int(0, 7) == 0? 0.0f : i.Range(0.1f, 2);
		Vec3 normal = i.Dir();
		v.mCollisionPlane = Plane(normal, i.Range(-0.3f, 0.3f));
		float threshold = i.Range(-3, 0);
		if (n % 2 != 0) // Near the threshold of the restitution
			v.mVelocity = normal * (threshold * context.mGravity.Length() * context.mSubStepDeltaTime);
		int kind = i.Int(0, 7);
		if (kind == 0)
			v.MarkCCDContact(BodyID(uint32(n)), v.mCollisionPlane);
		else if (kind > 1)
			v.mCollidingShapeIndex = i.Int(0, num_shapes - 1);
		mp.mVertices.push_back(v);
	}

	int num_rods = i.Int(0, 2);
	for (int r = 0; r < num_rods; ++r)
	{
		SoftBodyMotionProperties::RodState state;
		state.mRotation = i.Rot();
		state.mPreviousRotationInternal = i.Rot();
		mp.mRodStates.push_back(state);
	}

	mp.ApplyCollisionConstraintsAndUpdateVelocities(context);

	for (const SoftBodyVertex &v : mp.mVertices)
		o(v.mPosition, v.mVelocity, v.mHasContact);
	for (const SoftBodyMotionProperties::CollidingShape &cs : mp.mCollidingShapes)
		o(cs.mLinearVelocity, cs.mAngularVelocity, cs.mUpdateVelocities);
	for (const SoftBodyMotionProperties::RodState &r : mp.mRodStates)
		o(r.mAngularVelocity);
	o(mp.mNeedContactCallback.load());
	mp.mSettings = nullptr;
}

/// The bytes as words. Each word that is a NaN as a float is the same NaN, because its sign differs per CPU.
void sWords(Words &w, const std::string &inBytes)
{
	std::string bytes = inBytes;
	bytes.resize((bytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < bytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, bytes.data() + b, 4);
		w.push_back((word & 0x7fffffffU) > 0x7f800000U? 0x7fc00000U : word);
	}
}

void sState(Out &o, const Body &inBody)
{
	StateRecorderImpl state;
	inBody.SaveState(state);
	sWords(o.mWords, state.GetData());
	o(inBody.GetWorldSpaceBounds().mMin, inBody.GetWorldSpaceBounds().mMax);
}

/// What the listener does with a body, and its calls
class Listener final : public SoftBodyContactListener
{
public:
	SoftBodyValidateResult OnSoftBodyContactValidate(const Body &, const Body &inOtherBody, SoftBodyContactSettings &ioSettings) override
	{
		int mode = int(inOtherBody.GetUserData());
		if (mode == 1)
			ioSettings.mInvMassScale1 = 0.5f;
		else if (mode == 2)
			ioSettings.mInvMassScale2 = ioSettings.mInvInertiaScale2 = 0.25f;
		else if (mode == 3)
			return SoftBodyValidateResult::RejectContact;
		return SoftBodyValidateResult::AcceptContact;
	}

	void				OnSoftBodyContactAdded(const Body &inSoftBody, const SoftBodyManifold &inManifold) override
	{
		// The body has the new vertices, but its bounds and velocity are those before the update
		sPush(mLog, inSoftBody.GetLinearVelocity());
		const SoftBodyMotionProperties &mp = *static_cast<const SoftBodyMotionProperties *>(inSoftBody.GetMotionProperties());
		sPush(mLog, mp.GetLocalBounds().mMin);
		sPush(mLog, mp.GetVertices()[0].mPosition);
		for (const SoftBodyVertex &v : inManifold.GetVertices())
		{
			sPush(mLog, inManifold.HasContact(v));
			sPush(mLog, v.mPosition);
			sPush(mLog, v.mVelocity);
			if (inManifold.HasContact(v))
			{
				sPush(mLog, inManifold.GetContactBodyID(v).GetIndexAndSequenceNumber());
				sPush(mLog, inManifold.GetLocalContactPoint(v));
				sPush(mLog, inManifold.GetContactNormal(v));
			}
		}
		for (uint s = 0; s < inManifold.GetNumSensorContacts(); ++s)
			sPush(mLog, inManifold.GetSensorContactBodyID(s).GetIndexAndSequenceNumber());
	}

	Words				mLog;
};

/// A small soft body with a random part of all constraints
Ref<Settings> sSmall(In &i)
{
	In r(i.Bits()); // Its numbers are not recorded: the Rust test reads the bytes of the settings
	Ref<Settings> s = new Settings;
	int nx = r.Int(2, 4), nz = r.Int(2, 3), num = nx * nz;
	for (int z = 0; z < nz; ++z)
		for (int x = 0; x < nx; ++x)
		{
			Vec3 p = 0.5f * Vec3(float(x) - 0.5f * float(nx - 1), 0, float(z) - 0.5f * float(nz - 1)) + r.V3(-0.1f, 0.1f);
			Settings::Vertex v;
			p.StoreFloat3(&v.mPosition);
			r.V3(-1, 1).StoreFloat3(&v.mVelocity);
			v.mInvMass = r.Range(0.2f, 2);
			s->mVertices.push_back(v);
		}
	if (r.Int(0, 2) == 0)
		s->mVertices[r.Int(0, num - 1)].mInvMass = 0.0f;
	for (int z = 0; z < nz - 1; ++z)
		for (int x = 0; x < nx - 1; ++x)
		{
			uint32 v = uint32(x + z * nx);
			s->AddFace(Settings::Face(v, v + nx, v + nx + 1));
			s->AddFace(Settings::Face(v, v + nx + 1, v + 1));
		}
	Settings::VertexAttributes a;
	a.mCompliance = a.mShearCompliance = r.Int(0, 1) == 0? 0.0f : r.Range(0, 1.0e-3f);
	a.mBendCompliance = r.Range(0, 1.0e-2f);
	a.mLRAType = Settings::ELRAType(r.Int(0, 2));
	Settings::EBendType bend = Settings::EBendType(r.Int(0, 2));
	s->CreateConstraints(&a, 1, bend);
	if (r.Int(0, 2) == 0)
	{
		s->mVolumeConstraints.push_back(Settings::Volume(0, 1, uint32(nx), uint32(nx + 1), r.Range(0, 1.0e-3f)));
		s->CalculateVolumeConstraintVolumes();
	}
	if (r.Int(0, 1) == 0)
	{
		s->mInvBindMatrices.push_back(Settings::InvBind(0, Mat44::sIdentity()));
		for (int v = 0; v < num; v += r.Int(1, 3))
		{
			Settings::Skinned k(uint32(v), r.Int(0, 3) == 0? 0.0f : r.Range(0.05f, 0.5f), r.Range(0, 0.3f), r.Range(0.1f, 2));
			k.mWeights[0] = Settings::SkinWeight(0, 1.0f);
			s->mSkinnedConstraints.push_back(k);
		}
		s->CalculateSkinnedConstraintNormals();
	}
	if (r.Int(0, 1) == 0)
	{
		for (int v = 0; v < nx - 1; ++v)
			s->mRodStretchShearConstraints.push_back(Settings::RodStretchShear(uint32(v), uint32(v + 1), r.Range(0, 1.0e-3f)));
		for (int v = 0; v < nx - 2; ++v)
			s->mRodBendTwistConstraints.push_back(Settings::RodBendTwist(uint32(v), uint32(v + 1), r.Range(0, 1.0e-3f)));
		s->CalculateRodProperties();
	}
	s->Optimize();
	return s;
}

/// Custom updates of a small soft body between other bodies
void sCustom(In &i, Out &o)
{
	Layers layers;
	PhysicsSystem system;
	system.Init(16, 0, 16, 16, layers, layers, layers);
	system.SetGravity(i.Int(0, 3) == 0? Vec3::sZero() : i.V3(-10, 10));
	PhysicsSettings physics_settings;
	physics_settings.mPointVelocitySleepThreshold = i.Range(0, 5);
	system.SetPhysicsSettings(physics_settings);
	BodyInterface &bi = system.GetBodyInterface();

	Ref<Settings> settings = sSmall(i);
	{
		std::ostringstream stream;
		StreamOutWrapper wrapper(stream);
		settings->SaveBinaryState(wrapper);
		std::string bytes = stream.str();
		i.mWords.push_back(uint32(bytes.size()));
		bytes.resize((bytes.size() + 3) & ~size_t(3));
		for (size_t b = 0; b < bytes.size(); b += 4)
		{
			uint32 word;
			memcpy(&word, bytes.data() + b, 4);
			i.mWords.push_back(word);
		}
	}

	RVec3 base = i.Int(0, 3) == 0? RVec3(10000, -10000, 10000) : RVec3::sZero();
	Quat rotation = i.Rot();
	SoftBodyCreationSettings creation(settings, base, rotation, 0);
	creation.mMakeRotationIdentity = i.Int(0, 1) != 0;
	creation.mNumIterations = uint32(i.Int(1, 6));
	creation.mLinearDamping = i.Int(0, 1) != 0? 0.1f : i.Range(0, 100);
	creation.mMaxLinearVelocity = i.Int(0, 1) != 0? 500.0f : i.Range(0.1f, 3);
	creation.mRestitution = i.Range(0, 1);
	creation.mFriction = i.Range(0, 1);
	creation.mPressure = i.Int(0, 1) != 0? 0.0f : i.Range(0, 2);
	creation.mGravityFactor = i.Range(-1, 2);
	creation.mVertexRadius = i.Int(0, 1) != 0? 0.0f : i.Range(0, 0.1f);
	creation.mUpdatePosition = i.Int(0, 3) != 0;
	creation.mAllowSleeping = i.Int(0, 3) != 0;
	Body *body = bi.CreateSoftBody(creation);
	if (i.Int(0, 1) != 0)
		bi.AddBody(body->GetID(), EActivation::Activate);

	std::vector<BodyID> others;
	int num_others = i.Int(0, 5);
	for (int b = 0; b < num_others; ++b)
	{
		RefConst<Shape> shape;
		int kind = i.Int(0, 3);
		if (kind <= 1)
			shape = new SphereShape(i.Range(0.1f, 0.5f));
		else if (kind == 2)
			shape = new BoxShape(i.V3(0.1f, 0.5f), 0.05f);
		else
		{
			StaticCompoundShapeSettings compound;
			for (int c = 0; c < 3; ++c)
			{
				Vec3 child = i.V3(-0.5f, 0.5f);
				Quat child_rotation = i.Rot();
				compound.AddShape(child, child_rotation, new BoxShape(i.V3(0.1f, 0.3f), 0.05f));
			}
			shape = compound.Create().Get();
		}
		Vec3 p = i.V3(-0.6f, 0.6f);
		Quat q = i.Rot();
		BodyCreationSettings other(shape, base + p, q, EMotionType(i.Int(0, 2)), 0);
		if (other.mMotionType != EMotionType::Static)
		{
			other.mLinearVelocity = i.V3(-2, 2);
			other.mAngularVelocity = i.V3(-2, 2);
		}
		other.mIsSensor = i.Int(0, 3) == 0;
		other.mFriction = i.Range(0, 1);
		other.mRestitution = i.Range(0, 1);
		other.mUserData = uint64(i.Int(0, 5));
		others.push_back(bi.CreateAndAddBody(other, i.Int(0, 1) != 0? EActivation::Activate : EActivation::DontActivate));
	}

	Listener listener;
	SoftBodyMotionProperties *mp = static_cast<SoftBodyMotionProperties *>(body->GetMotionProperties());
	TempAllocatorMalloc allocator;
	auto skin = [&](bool inHard)
	{
		Mat44 joint = i.Transform(0.2f);
		mp->SkinVertices(body->GetCenterOfMassTransform(), &joint, 1, inHard, allocator);
	};
	if (!settings->mSkinnedConstraints.empty())
		skin(true); // Before it the skinned positions are NaN

	int num_updates = i.Int(1, 4);
	for (int n = 0; n < num_updates; ++n)
	{
		system.SetSoftBodyContactListener(i.Int(0, 2) != 0? &listener : nullptr);
		if (!settings->mSkinnedConstraints.empty() && i.Int(0, 2) != 0)
			skin(i.Int(0, 3) == 0);
		switch (i.Int(0, 5))
		{
		case 0:
			body->AddForce(i.V3(-50, 50));
			break;
		case 1:
			mp->SetNumIterations(uint32(i.Int(1, 6)));
			mp->SetPressure(i.Range(0, 2));
			mp->SetEnableSkinConstraints(i.Int(0, 1) != 0);
			mp->SetSkinnedMaxDistanceMultiplier(i.Range(0, 2));
			break;
		case 2:
			{
				// As the job for continuous collision detection
				uint v = uint(i.Int(0, int(mp->GetVertices().size()) - 1));
				Vec3 normal = i.Dir();
				Plane plane(normal, i.Range(-0.3f, 0.3f));
				mp->GetVertex(v).MarkCCDContact(BodyID(5, 1), plane);
				if (i.Int(0, 1) != 0)
					mp->RequestContactCallback();
				break;
			}
		case 3:
			mp->GetVertex(0).mVelocity = i.V3(-5, 5);
			break;
		default:
			break;
		}
		mp->CustomUpdate(i.Range(0.005f, 0.05f), *body, system);

		sState(o, *body);
		o(mp->GetSkinnedVertexTransform(), mp->mNeedContactCallback.load());
		for (const BodyID &id : others)
			o(bi.GetLinearVelocity(id), bi.GetAngularVelocity(id), bi.IsActive(id));
		o(uint32(listener.mLog.size()));
		o.mWords.insert(o.mWords.end(), listener.mLog.begin(), listener.mLog.end());
		listener.mLog.clear();
	}
}

/// Many updates of a large body with all constraints and many groups. Both sides make the settings from a few numbers.
void sLarge(In &i, Out &o)
{
	uint nx = uint(i.Int(2, 24)), nz = uint(i.Int(2, 24));
	if (i.Int(0, 7) == 0)
	{
		nx = 50; // More than 5 parallel groups
		nz = 44;
	}
	Ref<Settings> s = new Settings;
	for (uint z = 0; z < nz; ++z)
		for (uint x = 0; x < nx; ++x)
		{
			Settings::Vertex v;
			v.mPosition = Float3(0.1f * float(x), 0.02f * float((7 * x + 3 * z) % 5), 0.1f * float(z));
			v.mInvMass = 1.0f + float((x + z) % 3);
			s->mVertices.push_back(v);
		}
	if (i.Int(0, 1) != 0)
		s->mVertices[0].mInvMass = s->mVertices[nx - 1].mInvMass = 0.0f;
	for (uint z = 0; z < nz - 1; ++z)
		for (uint x = 0; x < nx - 1; ++x)
		{
			uint32 v = x + z * nx;
			s->AddFace(Settings::Face(v, v + nx, v + nx + 1));
			s->AddFace(Settings::Face(v, v + nx + 1, v + 1));
		}
	Settings::VertexAttributes a;
	a.mCompliance = a.mShearCompliance = i.Range(0, 1.0e-4f);
	a.mBendCompliance = i.Range(0, 1.0e-3f);
	a.mLRAType = Settings::ELRAType(i.Int(0, 2));
	s->CreateConstraints(&a, 1, Settings::EBendType(i.Int(0, 2)));
	for (uint z = 0; z < nz - 1; z += 4)
		for (uint x = 0; x < nx - 1; x += 3)
			s->mVolumeConstraints.push_back(Settings::Volume(x + z * nx, x + 1 + z * nx, x + (z + 1) * nx, x + 1 + (z + 1) * nx, 1.0e-4f));
	s->CalculateVolumeConstraintVolumes();
	uint rods_end = i.Int(0, 1) != 0? nz : 0; // Rods and pressure each need all vertices before the first iteration
	for (uint z = 0; z < rods_end; z += 3)
		for (uint x = 0; x < nx - 1; ++x)
		{
			if (x > 0)
			{
				uint32 rod = uint32(s->mRodStretchShearConstraints.size());
				s->mRodBendTwistConstraints.push_back(Settings::RodBendTwist(rod - 1, rod, 1.0e-3f));
			}
			s->mRodStretchShearConstraints.push_back(Settings::RodStretchShear(x + z * nx, x + 1 + z * nx, 1.0e-4f));
		}
	s->CalculateRodProperties();
	s->mInvBindMatrices.push_back(Settings::InvBind(0, Mat44::sIdentity()));
	for (uint v = 0; v < nx * nz; ++v)
	{
		Settings::Skinned k(v, 0.3f, 0.2f, 5.0f);
		k.mWeights[0] = Settings::SkinWeight(0, 1.0f);
		s->mSkinnedConstraints.push_back(k);
	}
	s->CalculateSkinnedConstraintNormals();
	s->Optimize();

	Layers layers;
	PhysicsSystem system;
	system.Init(16, 0, 16, 16, layers, layers, layers);
	BodyInterface &bi = system.GetBodyInterface();
	SoftBodyCreationSettings creation(s, RVec3::sZero(), Quat::sIdentity(), 0);
	creation.mPressure = i.Range(0, 1);
	creation.mVertexRadius = 0.01f;
	Body *body = bi.CreateSoftBody(creation);
	SoftBodyMotionProperties *mp = static_cast<SoftBodyMotionProperties *>(body->GetMotionProperties());
	Vec3 position = Vec3(0.05f * float(nx), -0.4f, 0.05f * float(nz)) + i.V3(-0.1f, 0.1f);
	BodyCreationSettings sphere(new SphereShape(0.5f), RVec3(position), Quat::sIdentity(), EMotionType::Dynamic, 0);
	BodyID other = bi.CreateAndAddBody(sphere, EActivation::Activate);

	o(uint32(s->mUpdateGroups.size()));
	TempAllocatorMalloc allocator;
	for (int n = 0; n < 20; ++n)
	{
		Mat44 joint = Mat44::sTranslation(Vec3(0, -0.01f * float(n), 0));
		mp->SkinVertices(RMat44::sIdentity(), &joint, 1, n == 0, allocator);
		mp->CustomUpdate(1.0f / 60.0f, *body, system);

		// FNV-1a over the words
		Out state;
		sState(state, *body);
		uint32 hash = 2166136261U;
		for (uint32 word : state.mWords)
			hash = (hash ^ word) * 16777619U;
		o(hash, bi.GetLinearVelocity(other));
	}
}

Register sRegister("phys.soft_body_update", { { "collision", sCollision }, { "custom", sCustom }, { "large", sLarge } });

} // namespace
