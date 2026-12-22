// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>

using namespace JPH::literals;
using namespace std;

#include <PerformanceTest/RagdollScene.h>
#include <PerformanceTest/ConvexVsMeshScene.h>
#include <PerformanceTest/HighSpeedScene.h>
#include <PerformanceTest/PyramidScene.h>
#include <PerformanceTest/CharacterVirtualScene.h>

static int sFill = -1;

/// Fills all new memory with one byte, so that two runs with different bytes show which state bytes are garbage
void InstallFillAllocator(int inFill)
{
	sFill = inFill;
	Allocate = [](size_t inSize) { void *p = malloc(inSize); memset(p, sFill, inSize); return p; };
	Reallocate = [](void *inBlock, size_t inOldSize, size_t inNewSize) {
		void *p = realloc(inBlock, inNewSize);
		if (inNewSize > inOldSize)
			memset(static_cast<char *>(p) + inOldSize, sFill, inNewSize - inOldSize);
		return p;
	};
	Free = [](void *inBlock) { free(inBlock); };
	AlignedAllocate = [](size_t inSize, size_t inAlignment) {
		void *p = nullptr;
		if (posix_memalign(&p, inAlignment < sizeof(void *)? sizeof(void *) : inAlignment, inSize) != 0)
			abort();
		memset(p, sFill, inSize);
		return p;
	};
	AlignedFree = [](void *inBlock) { free(inBlock); };
}

/// File: "JGT1"; per step: size in bytes as little endian u32, then the bytes of PhysicsSystem::SaveState after the step
/// and the 8 byte hash of the state that the scene itself keeps (characters are not in SaveState).
/// The motion quality of each scene is the one that determinism_check.yml uses.
int TraceScene(const string &inScene, int inSteps, int inThreads, const char *inPath)
{
	unique_ptr<PerformanceTestScene> scene;
	EMotionQuality quality = EMotionQuality::LinearCast;
	if (inScene == "Ragdoll")
		scene = make_unique<RagdollScene>(4, 10, 0.6f);
	else if (inScene == "ConvexVsMesh")
		scene = make_unique<ConvexVsMeshScene>();
	else if (inScene == "HighSpeed")
		scene = make_unique<HighSpeedScene>();
	else if (inScene == "Pyramid")
		scene = make_unique<PyramidScene>();
	else if (inScene == "CharacterVirtual")
	{
		scene = make_unique<CharacterVirtualScene>();
		quality = EMotionQuality::Discrete;
	}
	if (scene == nullptr || !scene->Load("legacy/Assets/"))
	{
		cerr << "Cannot load scene " << inScene << " (run from the repository root)" << endl;
		return 1;
	}

	BPLayerInterfaceImpl broad_phase_layers;
	ObjectVsBroadPhaseLayerFilterImpl object_vs_broad_phase;
	ObjectLayerPairFilterImpl object_vs_object;
	TempAllocatorImpl temp_allocator(scene->GetTempAllocatorSizeMB() * 1024 * 1024);
	JobSystemThreadPool jobs(cMaxPhysicsJobs, cMaxPhysicsBarriers, inThreads - 1);
	PhysicsSystem system;
	system.Init(scene->GetMaxBodies(), 0, scene->GetMaxBodyPairs(), scene->GetMaxContactConstraints(), broad_phase_layers, object_vs_broad_phase, object_vs_object);
	scene->StartTest(system, quality);
	system.OptimizeBroadPhase();

	ofstream file(inPath, ios::binary);
	file.write("JGT1", 4);
	for (int i = 0; i < inSteps; ++i)
	{
		scene->UpdateTest(system, temp_allocator, 1.0f / 60.0f);
		system.Update(1.0f / 60.0f, 1, &temp_allocator, &jobs);
		StateRecorderImpl recorder;
		system.SaveState(recorder);
		uint64 scene_hash = HashBytes(nullptr, 0);
		scene->UpdateHash(scene_hash);
		recorder.Write(scene_hash);
		string data = recorder.GetData();
		uint32 size = uint32(data.size());
		file.write(reinterpret_cast<const char *>(&size), 4);
		file.write(data.data(), streamsize(size));
	}

	uint64 hash = HashBytes(nullptr, 0);
	BodyIDVector ids;
	system.GetBodies(ids);
	for (BodyID id : ids)
	{
		RVec3 position = system.GetBodyInterfaceNoLock().GetPosition(id);
		hash = HashBytes(&position, 3 * sizeof(Real), hash);
		Quat rotation = system.GetBodyInterfaceNoLock().GetRotation(id);
		hash = HashBytes(&rotation, sizeof(Quat), hash);
	}
	scene->UpdateHash(hash);
	printf("%s 0x%llx\n", inScene.c_str(), static_cast<unsigned long long>(hash));
	scene->StopTest(system);
	file.close();
	if (!file.good())
		cerr << "Cannot write " << inPath << endl;
	return file.good()? 0 : 1;
}
