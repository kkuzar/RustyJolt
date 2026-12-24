// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// What soft bodies draw. The input is a seed and the switches: draw_soft_body.rs makes the same body

#include "DrawLogger.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>

namespace { // Other files have types and functions with these names

class Layers : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

/// One draw per statement
struct Random
{
	uint32		operator () ()													{ mState = mState * 1664525u + 1013904223u; return mState >> 8; }
	uint32		Below(uint32 inCount)											{ return (*this)() % inCount; }
	float		Range(float inMin, float inMax)									{ return inMin + (inMax - inMin) * (float((*this)()) * 0x1p-24f); }
	Vec3		Range3(float inMin, float inMax)								{ float x = Range(inMin, inMax), y = Range(inMin, inMax), z = Range(inMin, inMax); return Vec3(x, y, z); }
	Quat		Rotation()														{ Vec3 v = Range3(-1, 1); return Quat(v.GetX(), v.GetY(), v.GetZ(), 1.0f).Normalized(); }

	uint32		mState;
};

void sDraw(In &i, Out &o)
{
	DrawLogger renderer;
	Random random { uint32(i.Int(0, 1 << 30)) };
	bool large = i.Int(0, 3) == 0;
	uint32 bits = uint32(i.Int(0, 4095));
	int color = i.Int(0, 2);

	Ref<SoftBodySharedSettings> shared = new SoftBodySharedSettings;
	uint32 num_vertices = large? 150 + random.Below(50) : 4 + random.Below(6);
	for (uint32 n = 0; n < num_vertices; ++n)
	{
		Vec3 p = large? Vec3(0.2f * (n % 10), 0, 0.2f * (n / 10)) + random.Range3(-0.05f, 0.05f) : random.Range3(-1, 1);
		Vec3 v = random.Range3(-2, 2);
		SoftBodySharedSettings::Vertex vertex;
		p.StoreFloat3(&vertex.mPosition);
		v.StoreFloat3(&vertex.mVelocity);
		bool fixed = random.Below(4) == 0;
		float inv_mass = random.Range(0.5f, 2.0f);
		vertex.mInvMass = fixed? 0.0f : inv_mass;
		shared->mVertices.push_back(vertex);
	}

	// The neighbours of a vertex, all different
	auto at = [num_vertices, large](uint32 inBase, uint32 inOffset) {
		static const uint32 cNear[] = { 0, 1, 2, 3 }, cGrid[] = { 0, 1, 10, 11 };
		return (inBase + (large? cGrid : cNear)[inOffset]) % num_vertices;
	};
	auto count = [&random, num_vertices, large]() { return large? num_vertices : random.Below(6); };

	for (uint32 n = count(); n > 0; --n)
	{
		uint32 b = random.Below(num_vertices);
		shared->mEdgeConstraints.emplace_back(at(b, 0), at(b, 1), 0.0f);
	}
	for (uint32 n = count(); n > 0; --n)
	{
		uint32 b = random.Below(num_vertices);
		shared->mDihedralBendConstraints.emplace_back(at(b, 0), at(b, 1), at(b, 2), at(b, 3), 0.0f);
	}
	for (uint32 n = count(); n > 0; --n)
	{
		uint32 b = random.Below(num_vertices);
		shared->mVolumeConstraints.emplace_back(at(b, 0), at(b, 1), at(b, 2), at(b, 3), 0.0f);
	}
	for (uint32 n = count(); n > 0; --n)
	{
		uint32 b = random.Below(num_vertices);
		shared->mLRAConstraints.emplace_back(at(b, 0), at(b, 2), random.Range(0.1f, 2.0f));
	}
	for (uint32 n = count(); n > 0; --n)
	{
		uint32 b = random.Below(num_vertices);
		shared->mRodStretchShearConstraints.emplace_back(at(b, 0), at(b, 1), 0.0f);
	}
	uint32 num_rods = uint32(shared->mRodStretchShearConstraints.size());
	for (uint32 n = num_rods < 2? 0 : count(); n > 0; --n)
	{
		uint32 a = random.Below(num_rods);
		shared->mRodBendTwistConstraints.emplace_back(a, (a + 1) % num_rods, 0.0f);
	}
	for (uint32 n = 1 + count(); n > 0; --n)
	{
		uint32 b = random.Below(num_vertices);
		shared->mFaces.emplace_back(at(b, 0), at(b, 1), at(b, 2), 0);
	}
	shared->mInvBindMatrices.emplace_back(0, Mat44::sIdentity());
	for (uint32 n = 0; n < num_vertices; ++n)
		if (random.Below(3) == 0)
		{
			float max_distance = random.Range(0.1f, 1.0f);
			float back_stop = random.Range(0.1f, 1.0f);
			SoftBodySharedSettings::Skinned skinned(n, max_distance, back_stop, random.Range(0.1f, 1.0f));
			skinned.mWeights[0] = SoftBodySharedSettings::SkinWeight(0, 1.0f);
			shared->mSkinnedConstraints.push_back(skinned);
		}
	shared->CalculateEdgeLengths();
	shared->CalculateBendConstraintConstants();
	shared->CalculateVolumeConstraintVolumes();
	shared->CalculateRodProperties();
	shared->CalculateSkinnedConstraintNormals();
	shared->Optimize();

	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter pairs;
	PhysicsSystem system;
	system.Init(4, 0, 16, 16, layers, object_vs_broad_phase, pairs);

	float x = random.Range(-10, 10), y = random.Range(-10, 10), z = random.Range(-10, 10);
	Quat rotation = random.Rotation();
	SoftBodyCreationSettings creation(shared, RVec3(x, y, z), rotation, 0);
	creation.mMakeRotationIdentity = random.Below(2) == 0;
	BodyID id = system.GetBodyInterface().CreateAndAddSoftBody(creation, EActivation::Activate);

	auto skin = [&system, &shared, id](Mat44Arg inJoint, bool inHard) {
		if (shared->mSkinnedConstraints.empty())
			return;
		BodyLockWrite lock(system.GetBodyLockInterface(), id);
		Body &body = lock.GetBody();
		TempAllocatorMalloc temp;
		static_cast<SoftBodyMotionProperties *>(body.GetMotionProperties())->SkinVertices(body.GetCenterOfMassTransform(), &inJoint, 1, inHard, temp);
	};
	skin(Mat44::sIdentity(), true);
	Quat joint_rotation = random.Rotation();
	Vec3 joint_translation = random.Range3(-0.5f, 0.5f);
	skin(Mat44::sRotationTranslation(joint_rotation, joint_translation), false);
	if (random.Below(2) == 0)
	{
		TempAllocatorMalloc temp;
		JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
		o(uint32(system.Update(1.0f / 60.0f, 1, &temp, &jobs)));
	}
	{
		BodyLockWrite lock(system.GetBodyLockInterface(), id);
		SoftBodyMotionProperties *motion = static_cast<SoftBodyMotionProperties *>(lock.GetBody().GetMotionProperties());
		for (uint32 n = 0; n < num_rods; ++n)
		{
			motion->SetRodRotation(n, random.Rotation());
			motion->SetRodAngularVelocity(n, random.Range3(-3, 3));
		}
	}

	BodyManager::DrawSettings settings;
	settings.mDrawSoftBodyVertices = (bits & 1) != 0;
	settings.mDrawSoftBodyVertexVelocities = (bits & 2) != 0;
	settings.mDrawSoftBodyEdgeConstraints = (bits & 4) != 0;
	settings.mDrawSoftBodyBendConstraints = (bits & 8) != 0;
	settings.mDrawSoftBodyVolumeConstraints = (bits & 16) != 0;
	settings.mDrawSoftBodySkinConstraints = (bits & 32) != 0;
	settings.mDrawSoftBodyLRAConstraints = (bits & 64) != 0;
	settings.mDrawSoftBodyRods = (bits & 128) != 0;
	settings.mDrawSoftBodyRodStates = (bits & 256) != 0;
	settings.mDrawSoftBodyRodBendTwistConstraints = (bits & 512) != 0;
	settings.mDrawSoftBodyPredictedBounds = (bits & 1024) != 0;
	settings.mDrawShape = (bits & 2048) != 0;
	settings.mDrawSoftBodyConstraintColor = ESoftBodyConstraintColor(color);
	system.DrawBodies(settings, &renderer);

	renderer.Result(o);
}

Register sRegister("phys.draw_soft_body", {{"draw", sDraw}});

} // namespace
