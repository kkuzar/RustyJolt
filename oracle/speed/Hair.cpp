// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The C++ side of `crates/rustyjolt-perf/src/bin/hair.rs`: the same scenes and hashes.
// cmake --build target/oracle-f --target hair-speed && target/oracle-f/hair-speed

#include <Jolt/Jolt.h>
#include <Jolt/Compute/CPU/ComputeSystemCPU.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Hair/Hair.h>
#include <Jolt/Physics/Hair/HairShaders.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Shaders/HairWrapper.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

using namespace JPH;

constexpr uint32 cVertices = 32;
constexpr int cSteps = 60;

/// The layers of `scene::system`: 1 moves
class Layers : public BroadPhaseLayerInterface, public ObjectVsBroadPhaseLayerFilter, public ObjectLayerPairFilter
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
	bool		ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2) const override { return inLayer1 == 1 || inLayer2 == BroadPhaseLayer(1); }
	bool		ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const override { return inLayer1 == 1 || inLayer2 == 1; }
};

static Ref<HairSettings> sSettings(uint32 inNumStrands)
{
	Ref<HairSettings> settings = new HairSettings;
	HairSettings::Material m;
	m.mEnableCollision = false;
	m.mLinearDamping = 0.0f;
	m.mAngularDamping = 0.0f;
	m.mGridVelocityFactor = HairSettings::Gradient(0.0f);
	m.mGridDensityForceFactor = 0.0f;
	settings->mMaterials.push_back(m);
	for (uint32 s = 0; s < inNumStrands; ++s)
	{
		float x = 0.01f * float(s % 50), z = 0.01f * float(s / 50);
		for (uint32 v = 0; v < cVertices; ++v)
			settings->mSimVertices.push_back(HairSettings::SVertex(Float3(x + 0.002f * float(v % 2), -0.01f * float(v), z), v == 0? 0.0f : 1.0f));
		settings->mSimStrands.push_back(HairSettings::SStrand(cVertices * s, cVertices * (s + 1), 0));
	}
	return settings;
}

static void sAddRenderVertices(HairSettings &ioSettings, uint32 inCount)
{
	uint32 num_vertices = uint32(ioSettings.mSimVertices.size());
	for (uint32 r = 0; r < inCount; ++r)
	{
		uint32 first = r % (num_vertices - 2);
		HairSettings::RVertex vertex;
		vertex.mPosition = ioSettings.mSimVertices[first].mPosition;
		vertex.mPosition.z += 0.001f;
		for (HairSettings::SVertexInfluence &influence : vertex.mInfluences)
			influence.mVertexIndex = first++;
		ioSettings.mRenderVertices.push_back(vertex);
	}
}

static void sAddScalp(HairSettings &ioSettings)
{
	for (uint32 z = 0; z <= 50; ++z)
		for (uint32 x = 0; x <= 100; ++x)
			ioSettings.mScalpVertices.push_back(Float3(0.01f * float(x) - 0.25f, 0.0f, 0.03f * float(z) - 0.25f));
	for (uint32 z = 0; z < 50; ++z)
		for (uint32 x = 0; x < 100; ++x)
		{
			uint32 v = x + 101 * z;
			ioSettings.mScalpTriangles.push_back(IndexedTriangleNoMaterial(v, v + 101, v + 1));
			ioSettings.mScalpTriangles.push_back(IndexedTriangleNoMaterial(v + 1, v + 101, v + 102));
		}
}

static void sAddHulls(PhysicsSystem &ioSystem)
{
	for (int i = 0; i < 4; ++i)
	{
		Array<Vec3> points;
		for (uint32 c = 0; c < 8; ++c)
			points.push_back(Vec3((c & 1) != 0? 0.05f : -0.05f, (c & 2) != 0? 0.05f : -0.05f, (c & 4) != 0? 0.05f : -0.05f));
		BodyCreationSettings body(ConvexHullShapeSettings(points).Create().Get(), RVec3(Real(0.12) * Real(i), Real(-0.2), Real(0.1)), Quat::sIdentity(), EMotionType::Static, 0);
		ioSystem.GetBodyInterface().CreateAndAddBody(body, EActivation::DontActivate);
	}
}

static void sHash(uint32 &ioHash, const Float3 &inV)
{
	uint32 words[3];
	memcpy(words, &inV, sizeof(words));
	for (uint32 w : words)
		ioHash = (((ioHash << 5) | (ioHash >> 27)) ^ w) * 0x9e3779b1U;
}

static double sMilliseconds(std::chrono::steady_clock::time_point inStart)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - inStart).count();
}

static void sPrint(const char *inName, Array<double> &ioTimes, uint32 inHash)
{
	std::sort(ioTimes.begin(), ioTimes.end());
	printf("%s: median %.3f ms, minimum %.3f ms, hash %08x\n", inName, ioTimes[ioTimes.size() / 2], ioTimes[0], inHash);
}

static void sSimulate(const char *inName, HairSettings &ioSettings, bool inHulls)
{
	float max_dist_sq;
	ioSettings.Init(max_dist_sq);
	Ref<ComputeSystem> compute_system = CreateComputeSystemCPU().Get();
	HairRegisterShaders(static_cast<ComputeSystemCPU *>(compute_system.GetPtr()));
	Ref<HairShaders> shaders = new HairShaders;
	shaders->Init(compute_system);
	Layers layers;
	PhysicsSystem system;
	system.Init(16, 0, 16, 16, layers, layers, layers);
	if (inHulls)
		sAddHulls(system);
	Ref<ComputeQueue> queue = compute_system->CreateComputeQueue().Get();
	ioSettings.InitCompute(compute_system);
	Hair hair(&ioSettings, RVec3::sZero(), Quat::sIdentity(), 1);
	hair.Init(compute_system);
	Array<double> times;
	for (int i = 0; i < cSteps; ++i)
	{
		auto start = std::chrono::steady_clock::now();
		hair.Update(1.0f / 60.0f, Mat44::sIdentity(), nullptr, system, *shaders, compute_system, queue);
		queue->ExecuteAndWait();
		times.push_back(sMilliseconds(start));
	}
	hair.ReadBackGPUState(queue);
	hair.LockReadBackBuffers();
	uint32 hash = 0, render_hash = 0;
	for (size_t v = 0; v < ioSettings.mSimVertices.size(); ++v)
		sHash(hash, hair.GetPositions()[v]);
	for (size_t v = 0; v < ioSettings.mRenderVertices.size(); ++v)
		sHash(render_hash, hair.GetRenderPositions()[v]);
	hair.UnlockReadBackBuffers();
	sPrint(inName, times, hash ^ render_hash);
}

int main()
{
	RegisterDefaultAllocator();
	Factory::sInstance = new Factory;
	RegisterTypes();

	Ref<HairSettings> strands = sSettings(1000);
	sSimulate("a: 1000 strands", *strands, false);

	Ref<HairSettings> grid = sSettings(1000);
	grid->mGridSize = UVec4(32, 32, 32, 0);
	grid->mMaterials[0].mGridVelocityFactor = HairSettings::Gradient(0.05f);
	grid->mMaterials[0].mGridDensityForceFactor = 0.1f;
	sSimulate("b: with a grid", *grid, false);

	Ref<HairSettings> hulls = sSettings(1000);
	hulls->mMaterials[0].mEnableCollision = true;
	sSimulate("c: with 4 hulls", *hulls, true);

	Array<double> times;
	uint32 hash = 0;
	for (int i = 0; i < 10; ++i)
	{
		Ref<HairSettings> scalp = sSettings(5000);
		sAddScalp(*scalp);
		float max_dist_sq;
		auto start = std::chrono::steady_clock::now();
		scalp->Init(max_dist_sq);
		times.push_back(sMilliseconds(start));
		hash = 0;
		for (const HairSettings::SVertex &v : scalp->mSimVertices)
			sHash(hash, v.mPosition);
	}
	sPrint("d: init, 5000 strands on a scalp", times, hash);

	Ref<HairSettings> render = sSettings(1000);
	sAddRenderVertices(*render, 100000);
	sSimulate("e: 100000 render vertices", *render, false);

	UnregisterTypes();
	delete Factory::sInstance;
	return 0;
}
