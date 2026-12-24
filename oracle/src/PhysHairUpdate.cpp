// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// 60 updates of a random hair on the CPU backend. The input is only a seed: hair_update.rs makes the same scene. A record
// has one hash of all results per step, and at the end the positions and the render positions.
//
// The damping is 0 or so large that no velocity stays. Each time step gives iterations of 1/360 s or none, or no gradient
// depends on the step. So exp and pow of the C library get only arguments with an exact result. The strands of a scene
// with a grid have the same length, because C++ adds the unused places of short strands to the grid, and does not
// initialize them.

#include "Oracle.h"
#include <Jolt/Compute/CPU/ComputeSystemCPU.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Hair/Hair.h>
#include <Jolt/Physics/Hair/HairShaders.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Shaders/HairWrapper.h>
#include <cerrno>

namespace {

using Gradient = HairSettings::Gradient;

enum EFeature : uint32
{
	Moves = 1,			///< The head moves and rotates, and is sometimes teleported
	Skin = 2,			///< The roots follow a scalp that this file or the shader skins
	PoseOnly = 4,		///< The strands only follow the modeled pose
	Grid = 8,
	Hulls = 16,			///< Bodies move through the hair
	Times = 32,			///< Each step has another time
	Edges = 64,			///< Times that are no multiple of an iteration, damping, and only the second material collides
	Large = 128,		///< More than one thread group in each dispatch. Records only the hashes
	Changes = 256,		///< The application changes the materials
};

constexpr ObjectLayer cHairLayer = 1;

/// Four layers. The hair does not collide with object layer 2 and with broad phase layer 3.
class Layers : public BroadPhaseLayerInterface, public ObjectVsBroadPhaseLayerFilter, public ObjectLayerPairFilter
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 4; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
	bool		ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2) const override { return inLayer1 != cHairLayer || inLayer2 != BroadPhaseLayer(3); }
	bool		ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const override { return inLayer1 + inLayer2 != 3; }
};

/// mt19937 with ranges that do not depend on the standard library. One draw per statement.
struct Random
{
	explicit	Random(uint32 inSeed)											: mBits(inSeed) { }

	uint32		operator () ()													{ return uint32(mBits()); }
	float		Range(float inMin, float inMax)									{ return inMin + (inMax - inMin) * (float(mBits() >> 8) * 0x1p-24f); }
	Vec3		Range3(float inMin, float inMax)								{ float x = Range(inMin, inMax), y = Range(inMin, inMax), z = Range(inMin, inMax); return Vec3(x, y, z); }
	Quat		Rotation(float inSize)											{ Vec3 v = Range3(-inSize, inSize); return Quat(v.GetX(), v.GetY(), v.GetZ(), 1.0f).Normalized(); }
	Mat44		Transform(float inRotation, float inTranslation)				{ Quat q = Rotation(inRotation); Vec3 t = Range3(-inTranslation, inTranslation); return Mat44::sRotationTranslation(q, t); }
	Gradient	NewGradient(float inMin, float inMax)
	{
		float min = Range(inMin, inMax);
		float max = Range(inMin, inMax);
		float min_fraction = Range(0.0f, 0.4f);
		float max_fraction = Range(0.5f, 1.0f);
		return Gradient(min, max, min_fraction, max_fraction);
	}

	RefConst<Shape> NewHull()
	{
		Array<Vec3> points;
		for (int p = 0; p < 8; ++p)
			points.push_back(Range3(-0.2f, 0.2f));
		return ConvexHullShapeSettings(points).Create().Get();
	}

	RefConst<Shape> NewShape()
	{
		uint32 r = (*this)();
		if (r % 4 == 0)
			return new SphereShape(0.2f);
		RefConst<Shape> hull = NewHull();
		if (r % 4 != 1)
			return hull;
		StaticCompoundShapeSettings compound;
		Vec3 position1 = Range3(-0.2f, 0.2f);
		Quat rotation1 = Rotation(1.0f);
		compound.AddShape(position1, rotation1, hull);
		Vec3 position2 = Range3(-0.2f, 0.2f);
		Quat rotation2 = Rotation(1.0f);
		RefConst<Shape> hull2 = NewHull();
		compound.AddShape(position2, rotation2, new ScaledShape(hull2, Vec3(-1.0f, 0.7f, 1.2f))); // Inside out
		compound.AddShape(Vec3::sZero(), Quat::sIdentity(), new SphereShape(0.1f));
		RefConst<Shape> shape = compound.Create().Get();
		return (r >> 2) % 2 == 0? shape : RefConst<Shape>(new ScaledShape(shape, Vec3::sReplicate(-0.8f)));
	}

	std::mt19937 mBits;
};

HairSettings::Material sMaterial(Random &ioRandom, uint32 inFeatures, bool inFirst)
{
	uint32 r = ioRandom();
	HairSettings::Material m;
	bool pose_only = (inFeatures & PoseOnly) != 0, grid = (inFeatures & Grid) != 0;
	m.mEnableCollision = !pose_only && ((inFeatures & Edges) != 0? !inFirst : inFirst || (r & 1) != 0);
	m.mEnableLRA = (r & 2) != 0;
	m.mLinearDamping = (inFeatures & Edges) != 0 && (r >> 11) % 4 == 0? 1.0e6f : 0.0f;
	m.mAngularDamping = (inFeatures & Edges) != 0 && (r >> 13) % 2 == 0? 1.0e6f : 0.0f;
	m.mMaxLinearVelocity = (r & 4) != 0? 10.0f : 1.0f;
	m.mMaxAngularVelocity = (r & 8) != 0? 50.0f : 5.0f;
	m.mGravityFactor = ioRandom.NewGradient(0.0f, 1.0f);
	m.mFriction = ioRandom.Range(0.0f, 1.0f);
	static const float cBendCompliance[] = { 1.0e-7f, 1.0e-5f, 1.0e-4f, 1.0e-3f };
	m.mBendCompliance = cBendCompliance[(r >> 4) % 4];
	Vec3 multiplier = ioRandom.Range3(0.5f, 100.0f);
	m.mBendComplianceMultiplier = Float4(multiplier.GetX(), multiplier.GetY(), multiplier.GetZ(), 1.0f);
	m.mStretchCompliance = (r & 64) != 0? 1.0e-8f : 1.0e-5f;
	m.mInertiaMultiplier = ioRandom.Range(1.0f, 10.0f);
	m.mHairRadius = ioRandom.NewGradient(0.001f, 0.02f);
	m.mWorldTransformInfluence = ioRandom.NewGradient(0.0f, 1.0f);
	Gradient grid_velocity_factor = ioRandom.NewGradient(0.0f, 0.1f);
	m.mGridVelocityFactor = grid && (r & 128) != 0? grid_velocity_factor : Gradient(0.0f, 0.0f);
	float grid_density_force_factor = ioRandom.Range(0.0f, 0.1f);
	m.mGridDensityForceFactor = grid && (r & 256) != 0? grid_density_force_factor : 0.0f;
	Gradient global_pose = ioRandom.NewGradient(0.0f, 0.05f);
	m.mGlobalPose = pose_only? Gradient(1.0f, 1.0f) : (r & 512) != 0 && (inFeatures & Edges) == 0? global_pose : Gradient(0.0f, 0.0f);
	m.mSkinGlobalPose = ioRandom.NewGradient(0.0f, 1.0f);
	float gravity_preload_factor = ioRandom.Range(0.0f, 1.0f);
	m.mGravityPreloadFactor = (r & 1024) != 0? gravity_preload_factor : 0.0f;
	return m;
}

void sMaterials(Random &ioRandom, uint32 inFeatures, Array<HairSettings::Material> &outMaterials)
{
	uint32 r = (inFeatures & Changes) != 0? ioRandom() : 0;
	uint32 features1 = r % 5 > 2? inFeatures | PoseOnly : inFeatures;
	uint32 features2 = r % 5 == 1 || r % 5 == 3? inFeatures | PoseOnly : inFeatures;
	outMaterials.clear();
	outMaterials.push_back(sMaterial(ioRandom, features1, true));
	outMaterials.push_back(sMaterial(ioRandom, features2, false));
}

constexpr uint32 cJoints = 3, cWeights = 2;

struct Scene
{
	Ref<HairSettings> mSettings = new HairSettings;
	Array<Mat44>	mBindPose;
	bool			mExternalScalp;		///< This file skins the scalp

					Scene(Random &ioRandom, uint32 inFeatures)
	{
		HairSettings &s = *mSettings;
		sMaterials(ioRandom, inFeatures, s.mMaterials);
		bool large = (inFeatures & Large) != 0;

		uint32 num_strands = (large? 70 : 2) + ioRandom() % 3;
		for (uint32 n = 0; n < num_strands; ++n)
		{
			uint32 r = ioRandom();
			uint32 num_vertices = (inFeatures & Grid) != 0 || r % 2 == 0? 8 : 2 + (r >> 1) % 6;
			Vec3 position = ioRandom.Range3(-0.2f, 0.2f);
			Vec3 delta = 0.06f * ioRandom.Range3(-1.0f, 1.0f).NormalizedOr(Vec3::sAxisY());
			uint32 start = uint32(s.mSimVertices.size());
			for (uint32 v = 0; v < num_vertices; ++v)
			{
				uint32 mass = ioRandom();
				float inv_mass = ioRandom.Range(0.5f, 2.0f);
				if ((mass >> 4) % 2 == 0)
					inv_mass = 1.0f;
				if (v == 0 || mass % 16 == 0)
					inv_mass = 0.0f;
				Float3 p;
				position.StoreFloat3(&p);
				s.mSimVertices.push_back(HairSettings::SVertex(p, inv_mass));
				position += delta + ioRandom.Range3(-0.02f, 0.02f);
			}
			s.mSimStrands.push_back(HairSettings::SStrand(start, start + num_vertices, (r >> 8) % 2));
		}

		for (int n = 0, count = large? 150 : 6; n < count; ++n)
		{
			HairSettings::RVertex v;
			ioRandom.Range3(-0.3f, 0.3f).StoreFloat3(&v.mPosition);
			for (HairSettings::SVertexInfluence &influence : v.mInfluences)
			{
				uint32 r = ioRandom();
				if (r % 4 != 0)
					influence.mVertexIndex = (r >> 2) % uint32(s.mSimVertices.size());
			}
			s.mRenderVertices.push_back(v);
		}

		mExternalScalp = ioRandom() % 2 != 0;
		if ((inFeatures & Skin) != 0)
		{
			uint32 size = large? 9 : 3;
			float distance = 0.4f / float(size - 1);
			for (uint32 z = 0; z < size; ++z)
				for (uint32 x = 0; x < size; ++x)
					s.mScalpVertices.push_back(Float3(distance * float(x) - 0.2f, ioRandom.Range(0.0f, 0.05f), distance * float(z) - 0.2f));
			for (uint32 z = 0; z + 1 < size; ++z)
				for (uint32 x = 0; x + 1 < size; ++x)
				{
					uint32 v = x + size * z;
					s.mScalpTriangles.push_back(IndexedTriangleNoMaterial(v, v + size, v + 1));
					s.mScalpTriangles.push_back(IndexedTriangleNoMaterial(v + 1, v + size, v + size + 1));
				}
			for (uint32 j = 0; j < cJoints; ++j)
			{
				mBindPose.push_back(ioRandom.Transform(1.0f, 0.2f));
				if (!mExternalScalp)
					s.mScalpInverseBindPose.push_back(mBindPose.back().InversedRotationTranslation());
			}
			for (size_t v = 0; v < s.mScalpVertices.size(); ++v)
			{
				float weight = ioRandom.Range(0.0f, 1.0f);
				for (uint32 w = 0; w < cWeights; ++w)
				{
					HairSettings::SkinWeight skin_weight;
					skin_weight.mJointIdx = ioRandom() % cJoints;
					skin_weight.mWeight = w == 0? weight : 1.0f - weight;
					if (!mExternalScalp)
						s.mScalpSkinWeights.push_back(skin_weight);
				}
			}
			s.mScalpNumSkinWeightsPerVertex = mExternalScalp? 0 : cWeights;
		}

		uint32 x = 2 + ioRandom() % 6;
		uint32 y = 2 + ioRandom() % 6;
		uint32 z = 2 + ioRandom() % 6;
		s.mGridSize = UVec4(x, y, z, 0);
		s.mSimulationBoundsPadding = ioRandom.Range3(0.05f, 0.3f);
		float max_dist_sq;
		s.Init(max_dist_sq);
	}
};

struct Hash
{
	void			operator () (float inV)
	{
		Words w;
		sPush(w, inV);
		mHash = (((mHash << 5) | (mHash >> 27)) ^ w[0]) * 0x9e3779b1U;
	}
	void			operator () (const Float3 &inV)								{ (*this)(inV.x); (*this)(inV.y); (*this)(inV.z); }

	uint32			mHash = 0;
};

void sUpdate(In &i, Out &o, uint32 inFeatures)
{
	static Ref<ComputeSystem> compute_system = []() {
		Ref<ComputeSystem> s = CreateComputeSystemCPU().Get();
		HairRegisterShaders(static_cast<ComputeSystemCPU *>(s.GetPtr()));
		return s;
	}();
	static Ref<HairShaders> shaders = []() {
		Ref<HairShaders> s = new HairShaders;
		s->Init(compute_system);
		return s;
	}();

	Random random(i.Bits());
	Scene scene(random, inFeatures);
	HairSettings &settings = *scene.mSettings;
	settings.InitCompute(compute_system);
	Ref<ComputeQueue> queue = compute_system->CreateComputeQueue().Get();

	RVec3 position = random() % 2 == 0? RVec3::sZero() : RVec3(1000.0f, -50.0f, 300.0f);
	Quat rotation = random.Rotation(1.0f);

	// The bodies
	Layers layers;
	PhysicsSystem system;
	system.Init(16, 0, 16, 16, layers, layers, layers);
	system.SetGravity(random.Range3(-10.0f, 10.0f));
	BodyInterface &bodies = system.GetBodyInterface();
	Array<BodyID> ids;
	RefConst<Shape> last_shape;
	RVec3 last_position = RVec3::sZero();
	Quat last_rotation = Quat::sIdentity();
	Vec3 last_velocity = Vec3::sZero();
	if ((inFeatures & Hulls) != 0)
		for (int b = 0; b < 8; ++b)
		{
			uint32 r = random();
			RefConst<Shape> shape = random.NewShape();
			RVec3 body_position = position + random.Range3(-0.5f, 0.5f);
			Quat body_rotation = random.Rotation(1.0f);
			Vec3 linear_velocity = random.Range3(-1.0f, 1.0f);
			if (b % 2 != 0 && (r >> 7) % 2 == 0)
			{
				// At the same distance, the order of the hulls decides which angular velocity counts
				shape = last_shape;
				body_position = last_position;
				body_rotation = last_rotation;
				linear_velocity = last_velocity;
			}
			last_shape = shape;
			last_position = body_position;
			last_rotation = body_rotation;
			last_velocity = linear_velocity;
			BodyCreationSettings body(shape, body_position, body_rotation, EMotionType(r % 3), ObjectLayer((r >> 2) % 4));
			body.mIsSensor = (r >> 4) % 8 == 0;
			body.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
			body.mMassPropertiesOverride.mMass = 1.0f;
			body.mMassPropertiesOverride.mInertia = Mat44::sIdentity();
			BodyID id = bodies.CreateAndAddBody(body, EActivation::DontActivate);
			Vec3 angular_velocity = random.Range3(-3.0f, 3.0f);
			bodies.SetLinearAndAngularVelocity(id, linear_velocity, angular_velocity);
			ids.push_back(id);
		}
	if (random() % 2 != 0)
		system.OptimizeBroadPhase();

	Hair hair(&settings, position, rotation, cHairLayer);
	bool skin = (inFeatures & Skin) != 0;
	Ref<ComputeBuffer> scalp;
	if (skin && scene.mExternalScalp)
	{
		scalp = compute_system->CreateComputeBuffer(ComputeBuffer::EType::UploadBuffer, settings.mScalpVertices.size(), sizeof(Float3)).Get();
		hair.SetScalpVerticesCB(scalp);
		hair.SetScalpTrianglesCB(settings.mScalpTrianglesCB);
		hair.SetScalpToHead(random.Transform(0.1f, 0.1f));
	}
	hair.Init(compute_system);

	Mat44 joint_to_hair = random.Transform(0.2f, 0.1f);
	Array<Mat44> joints = scene.mBindPose;
	bool has_grid = false;
	static const float cEdgeTimes[] = { 3.4f / 360.0f, 3.6f / 360.0f, -0.4f / 360.0f, 0.4f / 360.0f, 0.6f / 360.0f, 5.7f / 360.0f };
	static const float cTimes[] = { 1.0f / 60.0f, 1.0f / 30.0f, 1.0f / 120.0f, 1.0f / 360.0f, 0.0f, 1.0f };
	for (int step = 0; step < 60; ++step)
	{
		uint32 r = random();
		float delta_time = (inFeatures & Times) != 0? cTimes[r % 6] : (inFeatures & Edges) != 0? cEdgeTimes[r % 6] : cTimes[0];
		if ((inFeatures & Changes) != 0 && step % 12 == 11)
			sMaterials(random, inFeatures, settings.mMaterials);
		if ((inFeatures & Moves) != 0 && (r >> 4) % 4 == 0)
		{
			position += random.Range3(-0.1f, 0.1f);
			rotation = (random.Rotation(0.2f) * rotation).Normalized();
			uint32 part = (r >> 9) % 3;
			if (part != 1)
				hair.SetPosition(position);
			if (part != 2)
				hair.SetRotation(rotation);
			if ((r >> 6) % 8 == 0)
				hair.OnTeleported();
		}
		for (Mat44 &joint : joints)
			joint = joint * random.Transform(0.02f, 0.01f);
		if (scalp != nullptr)
		{
			Float3 *vertices = scalp->Map<Float3>(ComputeBuffer::EMode::Write);
			for (size_t v = 0; v < settings.mScalpVertices.size(); ++v)
				(Vec3(settings.mScalpVertices[v]) + random.Range3(-0.02f, 0.02f)).StoreFloat3(&vertices[v]);
			scalp->Unmap();
		}
		for (BodyID id : ids)
			bodies.SetPosition(id, bodies.GetPosition(id) + bodies.GetLinearVelocity(id) / 60.0f, EActivation::DontActivate);

		// Without matrices, the last ones count
		const Mat44 *joint_matrices = joints.empty() || (step > 0 && (r >> 11) % 4 == 0)? nullptr : joints.data();
		hair.Update(delta_time, joint_to_hair, joint_matrices, system, *shaders, compute_system, queue);
		hair.ReadBackGPUState(queue);
		hair.LockReadBackBuffers();

		Hash hash;
		for (size_t v = 0; v < settings.mSimVertices.size(); ++v)
		{
			hash(hair.GetPositions()[v]);
			for (int c = 0; c < 4; ++c)
				hash(hair.GetRotations()[v].GetXYZW()[c]);
			hash(hair.GetVelocities()[int(v)]);
			hash(hair.GetAngularVelocities()[int(v)]);
		}
		for (size_t v = 0; v < settings.mRenderVertices.size(); ++v)
			hash(hair.GetRenderPositions()[v]);
		if (skin)
			for (size_t v = 0; v < settings.mScalpVertices.size(); ++v)
				hash(hair.GetScalpVertices()[v]);
		// The grid is not initialized before the first iteration
		has_grid |= (settings.mMaterials[0].NeedsGrid() || settings.mMaterials[1].NeedsGrid()) && delta_time > 0.0f
			&& !(settings.mMaterials[0].GlobalPoseOnly() && settings.mMaterials[1].GlobalPoseOnly());
		if (has_grid)
			for (size_t c = 0; c < settings.mNeutralDensity.size(); ++c)
			{
				const Float4 &cell = hair.GetGridVelocityAndDensity()[c];
				hash(Float3(cell.x, cell.y, cell.z));
				hash(cell.w);
			}
		o(hash.mHash);

		if (step == 59 && (inFeatures & Large) == 0)
		{
			for (size_t v = 0; v < settings.mSimVertices.size(); ++v)
				o(Vec3(hair.GetPositions()[v]));
			for (size_t v = 0; v < settings.mRenderVertices.size(); ++v)
				o(Vec3(hair.GetRenderPositions()[v]));
		}
		hair.UnlockReadBackBuffers();
	}

	// The exp of the damping underflows, and glibc keeps that in errno. ObjectStreamTextIn::ReadIdentifier of a later module
	// looks at errno without clearing it, and would not read its file.
	errno = 0;
}

template <uint32 Features>
void sScene(In &i, Out &o) { sUpdate(i, o, Features); }

static Register sHairUpdate("phys.hair_update", {
	{ "Falling", sScene<0> },
	{ "Moving", sScene<Moves> },
	{ "Skinned", sScene<Skin | Moves> },
	{ "PoseOnly", sScene<PoseOnly | Moves> },
	{ "PoseOnlySkinned", sScene<PoseOnly | Moves | Skin | Times> },
	{ "Grid", sScene<Grid> },
	{ "Hulls", sScene<Hulls> },
	{ "Times", sScene<Times | Moves | Skin> },
	{ "All", sScene<Times | Moves | Skin | Grid | Hulls> },
	{ "Edges", sScene<Edges | Moves | Skin | Hulls> },
	{ "Large", sScene<Large | Moves | Skin | Grid | Hulls> },
	{ "Changes", sScene<Changes | Times | Moves | Skin | Grid | Hulls> },
});

} // namespace
