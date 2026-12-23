// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyContactListener.h>
#include <Jolt/Physics/SoftBody/SoftBodyManifold.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>

using namespace JPH::literals;
using namespace std;

#include <PerformanceTest/RagdollScene.h>
#include <PerformanceTest/ConvexVsMeshScene.h>
#include <PerformanceTest/HighSpeedScene.h>
#include <PerformanceTest/PyramidScene.h>
#include <PerformanceTest/CharacterVirtualScene.h>
#include "SceneFile.h"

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

/// Logs the callbacks of one step. Threads call them in any order, so the log is sorted. The words of an entry:
/// - contact validate (0): body 1, sub shape 1, body 2, sub shape 2, base offset, point on 1, point on 2, penetration
///   axis, depth, face of shape 1 and of shape 2 (each: number of points, points)
/// - contact added (1), persisted (2): body 1, sub shape 1, body 2, sub shape 2, base offset, normal, depth, number of
///   points, points on 1, points on 2, and the ContactSettings that the listener gets, without mReportContactSolved
/// - contact removed (3): body 1, sub shape 1, body 2, sub shape 2
/// - body activated (4), deactivated (5): body, user data
/// - contact solved (6): body 1, sub shape 1, body 2, sub shape 2, friction point, normal, linear impulse, angular
///   impulse on 1 and on 2, friction impulse, angular friction impulse, points with impulse, 1 if active for each body
/// - soft body contact validate (7): soft body, other body
/// - soft body contact added (8): soft body; per vertex in contact: index, body, point, normal; the sensors
class CallbackLog : public ContactListener, public BodyActivationListener, public SoftBodyContactListener
{
public:
	SoftBodyValidateResult OnSoftBodyContactValidate(const Body &inSoftBody, const Body &inOtherBody, SoftBodyContactSettings &ioSettings) override
	{
		Out o;
		o(7, ToWord(inSoftBody.GetID()), ToWord(inOtherBody.GetID()));
		Add(o);

		int mode = 0;
		for (const SoftScene::Pair &pair : *mSoftModes)
			if (pair.mSoftBody == inSoftBody.GetID() && pair.mOtherBody == inOtherBody.GetID())
			{
				mode = pair.mMode;
				break;
			}
		// The cases of SoftBodyContactListenerTest
		switch (mode)
		{
		case 1: ioSettings.mInvMassScale2 = ioSettings.mInvInertiaScale2 = 0.1f; break;
		case 2: ioSettings.mInvMassScale1 = 0.1f; break;
		case 3: ioSettings.mInvMassScale2 = ioSettings.mInvInertiaScale2 = 0.0f; break;
		case 4:
		case 8: ioSettings.mInvMassScale1 = 0.0f; break;
		case 5:
		case 9: ioSettings.mIsSensor = true; break;
		case 0:
		case 7: break;
		default: return SoftBodyValidateResult::RejectContact;
		}
		return SoftBodyValidateResult::AcceptContact;
	}

	void				OnSoftBodyContactAdded(const Body &inSoftBody, const SoftBodyManifold &inManifold) override
	{
		Out o;
		o(8, ToWord(inSoftBody.GetID()));
		uint32 index = 0;
		for (const SoftBodyVertex &v : inManifold.GetVertices())
		{
			if (inManifold.HasContact(v))
				o(index, ToWord(inManifold.GetContactBodyID(v)), inManifold.GetLocalContactPoint(v), inManifold.GetContactNormal(v));
			++index;
		}
		for (uint i = 0; i < inManifold.GetNumSensorContacts(); ++i)
			o(ToWord(inManifold.GetSensorContactBodyID(i)));
		Add(o);
	}

	ValidateResult		OnContactValidate(const Body &inBody1, const Body &inBody2, RVec3Arg inBaseOffset, const CollideShapeResult &inResult) override
	{
		Out o;
		o(0, ToWord(inBody1.GetID()), inResult.mSubShapeID1.GetValue(), ToWord(inBody2.GetID()), inResult.mSubShapeID2.GetValue());
		o(inBaseOffset, inResult.mContactPointOn1, inResult.mContactPointOn2, inResult.mPenetrationAxis, inResult.mPenetrationDepth);
		for (const CollideShapeResult::Face *face : { &inResult.mShape1Face, &inResult.mShape2Face })
		{
			o(uint32(face->size()));
			for (Vec3 v : *face)
				o(v);
		}
		Add(o);
		return ValidateResult::AcceptAllContactsForThisBodyPair;
	}

	void				OnContactAdded(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) override
	{
		AddManifold(1, inBody1, inBody2, inManifold, ioSettings);
		Change(inBody1, inBody2, ioSettings);
	}

	void				OnContactPersisted(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) override
	{
		AddManifold(2, inBody1, inBody2, inManifold, ioSettings);
		Change(inBody1, inBody2, ioSettings);
	}

	void				OnContactSolved(const Body &inBody1, const Body &inBody2, const SolvedContactManifold &inManifold) override
	{
		Out o;
		o(6, ToWord(inBody1.GetID()), inManifold.mSubShapeID1.GetValue(), ToWord(inBody2.GetID()), inManifold.mSubShapeID2.GetValue());
		o(inManifold.mFrictionPoint, inManifold.mWorldSpaceNormal, inManifold.mLinearImpulse, inManifold.mAngularImpulse1, inManifold.mAngularImpulse2);
		o(inManifold.mFrictionImpulse, inManifold.mAngularFrictionImpulse);
		for (Vec4 v : inManifold.mRelativeContactPoints)
			o(Vec3(v), v.GetW());
		o(uint32(inBody1.IsActive()), uint32(inBody2.IsActive()));
		Add(o);
	}

	void				OnContactRemoved(const SubShapeIDPair &inPair) override
	{
		Out o;
		o(3, ToWord(inPair.GetBody1ID()), inPair.GetSubShapeID1().GetValue(), ToWord(inPair.GetBody2ID()), inPair.GetSubShapeID2().GetValue());
		Add(o);
	}

	void				OnBodyActivated(const BodyID &inBodyID, uint64 inUserData) override
	{
		Out o;
		o(4, ToWord(inBodyID), inUserData);
		Add(o);
	}

	void				OnBodyDeactivated(const BodyID &inBodyID, uint64 inUserData) override
	{
		Out o;
		o(5, ToWord(inBodyID), inUserData);
		Add(o);
	}

	static uint32		ToWord(const BodyID &inBodyID)								{ return inBodyID.GetIndexAndSequenceNumber(); }

	std::vector<Words>	mEntries;
	bool				mChangeContacts = false;
	const std::vector<SoftScene::Pair> *mSoftModes = nullptr;

private:
	/// Asks for the impulses and changes the masses, see `change_contacts` in oracle/scenes/README.md
	void				Change(const Body &inBody1, const Body &inBody2, ContactSettings &ioSettings) const
	{
		if (!mChangeContacts)
			return;
		static constexpr float cScales[4][4] = { { 1, 1, 1, 1 }, { 0, 0, 0, 0 }, { 0.5f, 2, 2, 0.5f }, { 0, 0, 1, 3 } };
		const float *scales = cScales[(inBody1.GetUserData() + 2 * inBody2.GetUserData()) % 4];
		ioSettings.mReportContactSolved = true;
		ioSettings.mInvMassScale1 = scales[0];
		ioSettings.mInvInertiaScale1 = scales[1];
		ioSettings.mInvMassScale2 = scales[2];
		ioSettings.mInvInertiaScale2 = scales[3];
	}

	void				AddManifold(int inType, const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, const ContactSettings &inSettings)
	{
		Out o;
		o(inType, ToWord(inBody1.GetID()), inManifold.mSubShapeID1.GetValue(), ToWord(inBody2.GetID()), inManifold.mSubShapeID2.GetValue());
		o(inManifold.mBaseOffset, inManifold.mWorldSpaceNormal, inManifold.mPenetrationDepth, uint32(inManifold.mRelativeContactPointsOn1.size()));
		for (Vec3 v : inManifold.mRelativeContactPointsOn1)
			o(v);
		for (Vec3 v : inManifold.mRelativeContactPointsOn2)
			o(v);
		o(inSettings.mCombinedFriction, inSettings.mCombinedRestitution, inSettings.mInvMassScale1, inSettings.mInvInertiaScale1, inSettings.mInvMassScale2, inSettings.mInvInertiaScale2);
		o(inSettings.mIsSensor, inSettings.mRelativeLinearSurfaceVelocity, inSettings.mRelativeAngularSurfaceVelocity);
		Add(o);
	}

	void				Add(const Out &inEntry)
	{
		lock_guard lock(mMutex);
		mEntries.push_back(inEntry.mWords);
	}

	mutex				mMutex;
};

/// File: "JGT2", size of Real in bytes as u32; per step: size in bytes as u32, then
/// - EPhysicsUpdateError as u32
/// - number of bodies in the broad phase; per body, by index: ID, 1 if it has motion properties, bounds (min, max)
/// - number of callbacks since the last step; per callback, sorted: number of words, words (see CallbackLog)
/// - 8 byte hash of the state that the scene itself keeps (characters are not in SaveState), see SceneGroup
/// - the bytes of PhysicsSystem::SaveState
/// All numbers are little endian, and u32 where nothing else is said. A file with the extension "jgh" starts with "JGH2"
/// and has instead of each step only the 8 byte HashBytes of what follows the size.
/// inScene is a file (*.scene) or a scene of PerformanceTest with the motion quality that determinism_check.yml uses.
/// 0 steps: as the file says.
int TraceScene(const string &inScene, int inSteps, int inThreads, const char *inPath)
{
	unique_ptr<PerformanceTestScene> scene;
	SceneFile *scene_file = nullptr;
	string assets = "legacy/Assets/";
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
	else if (filesystem::path(inScene).extension() == ".scene")
	{
		scene_file = new SceneFile;
		scene.reset(scene_file);
		assets = inScene;
	}
	if (scene == nullptr || !scene->Load(assets.c_str()) || (scene_file == nullptr && inSteps == 0))
	{
		cerr << "Cannot load scene " << inScene << " (run from the repository root)" << endl;
		return 1;
	}
	uint64 expect = 0;
	if (scene_file != nullptr)
	{
		if (inSteps == 0 || inSteps == scene_file->mSteps)
			expect = scene_file->mExpect;
		if (inSteps == 0)
			inSteps = scene_file->mSteps;
		inThreads = min(inThreads, scene_file->mMaxThreads);
	}

	BPLayerInterfaceImpl broad_phase_layers;
	ObjectVsBroadPhaseLayerFilterImpl object_vs_broad_phase;
	ObjectLayerPairFilterImpl object_vs_object;
	TempAllocatorImpl temp_allocator(scene->GetTempAllocatorSizeMB() * 1024 * 1024);
	JobSystemThreadPool jobs(cMaxPhysicsJobs, cMaxPhysicsBarriers, inThreads - 1);
	PhysicsSystem system;
	system.Init(scene->GetMaxBodies(), 0, scene->GetMaxBodyPairs(), scene->GetMaxContactConstraints(), broad_phase_layers, object_vs_broad_phase, object_vs_object);
	CallbackLog log;
	log.mChangeContacts = scene_file != nullptr && scene_file->mChangeContacts;
	system.SetContactListener(&log);
	system.SetBodyActivationListener(&log);
	scene->StartTest(system, quality);
	// Only for these scenes: with a listener, sensors are handled differently
	if (scene_file != nullptr && !scene_file->mSoft.mListener.empty())
	{
		log.mSoftModes = &scene_file->mSoft.mListener;
		system.SetSoftBodyContactListener(&log);
	}
	system.OptimizeBroadPhase();

	bool only_hashes = filesystem::path(inPath).extension() == ".jgh";
	ofstream file(inPath, ios::binary);
	file.write(only_hashes? "JGH2" : "JGT2", 4);
	uint32 real_size = sizeof(Real);
	file.write(reinterpret_cast<const char *>(&real_size), 4);
	for (int i = 0; i < inSteps; ++i)
	{
		scene->UpdateTest(system, temp_allocator, 1.0f / 60.0f);
		float delta_time = scene_file != nullptr? scene_file->mDeltaTime : 1.0f / 60.0f;
		int collision_steps = scene_file != nullptr? scene_file->mCollisionSteps : 1;
		EPhysicsUpdateError error = system.Update(delta_time, collision_steps, &temp_allocator, &jobs);
		if (scene_file != nullptr)
			scene_file->AfterUpdate(system);

		Out o;
		uint32 num_bodies = 0;
		BodyIDVector ids;
		system.GetBodies(ids);
		for (BodyID id : ids)
		{
			const Body &body = *system.GetBodyLockInterfaceNoLock().TryGetBody(id);
			if (body.IsInBroadPhase())
			{
				++num_bodies;
				o(CallbackLog::ToWord(id), body.GetMotionPropertiesUnchecked() != nullptr, body.GetWorldSpaceBounds().mMin, body.GetWorldSpaceBounds().mMax);
			}
		}
		o(uint32(log.mEntries.size()));
		std::sort(log.mEntries.begin(), log.mEntries.end());
		for (const Words &entry : log.mEntries)
		{
			o(uint32(entry.size()));
			o.mWords.insert(o.mWords.end(), entry.begin(), entry.end());
		}
		log.mEntries.clear();

		StateRecorderImpl recorder;
		recorder.Write(uint32(error));
		recorder.Write(num_bodies);
		recorder.WriteBytes(o.mWords.data(), o.mWords.size() * sizeof(uint32));
		uint64 scene_hash = HashBytes(nullptr, 0);
		scene->UpdateHash(scene_hash);
		recorder.Write(scene_hash);
		system.SaveState(recorder);
		string data = recorder.GetData();
		uint32 size = uint32(data.size());
		if (only_hashes)
		{
			uint64 step_hash = HashBytes(data.data(), size);
			file.write(reinterpret_cast<const char *>(&step_hash), 8);
		}
		else
		{
			file.write(reinterpret_cast<const char *>(&size), 4);
			file.write(data.data(), streamsize(size));
		}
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
	if (expect != 0 && hash != expect)
	{
		cerr << "Expected hash 0x" << hex << expect << endl;
		return 1;
	}
	file.close();
	if (!file.good())
		cerr << "Cannot write " << inPath << endl;
	return file.good()? 0 : 1;
}
