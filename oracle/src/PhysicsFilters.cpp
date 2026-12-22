// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/AllowedDOFs.h>
#include <Jolt/Physics/Body/BodyPair.h>
#include <Jolt/Physics/Body/MotionQuality.h>
#include <Jolt/Physics/Body/MotionType.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceMask.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterMask.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterMask.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/Shape/SubShapeIDPair.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/StateRecorderImpl.h>

/// The bytes that were recorded, one word for each
static void sData(Out &o, StateRecorderImpl &inRecorder)
{
	o(uint32(inRecorder.GetDataSize()));
	for (char c : inRecorder.GetData())
		o(uint32(uint8(c)));
}

/// A table of 1 to 9 sub groups
static Ref<GroupFilterTable> sGroupFilterTable(In &i, uint32 &outNumSubGroups)
{
	outNumSubGroups = uint32(i.Int(1, 9));
	Ref<GroupFilterTable> table = new GroupFilterTable(outNumSubGroups);
	for (int n = i.Int(0, 12); n > 0; --n)
	{
		uint32 a = uint32(i.Int(0, 8)) % outNumSubGroups, b = uint32(i.Int(0, 8)) % outNumSubGroups;
		bool enable = i.Int(0, 3) == 0;
		if (a == b)
			continue;
		if (enable)
			table->EnableCollision(a, b);
		else
			table->DisableCollision(a, b);
	}
	return table;
}

static void sGroups(In &i, Out &o)
{
	uint32 num_sub_groups;
	Ref<GroupFilterTable> filters[] = { nullptr, sGroupFilterTable(i, num_sub_groups), nullptr };
	filters[2] = new GroupFilterTable(*filters[1]);
	for (uint32 a = 0; a < num_sub_groups; ++a)
		for (uint32 b = 0; b < num_sub_groups; ++b)
			if (a != b)
				o(filters[1]->IsCollisionEnabled(a, b));

	CollisionGroup groups[6];
	for (CollisionGroup &g : groups)
	{
		g.SetGroupFilter(filters[i.Int(0, 2)]);
		g.SetGroupID(uint32(i.Int(-1, 1)));
		g.SetSubGroupID(uint32(i.Int(0, 8)) % num_sub_groups);
	}
	for (const CollisionGroup &a : groups)
		for (const CollisionGroup &b : groups)
			o(a.CanCollide(b), a == b);

	StateRecorderImpl recorder;
	filters[1]->SaveBinaryState(recorder);
	groups[0].SaveBinaryState(recorder);
	sData(o, recorder);
}

static void sLayerMask(In &i, Out &o)
{
	BroadPhaseLayerInterfaceMask bp(uint(i.Int(1, 4)));
	uint num_layers = bp.GetNumBroadPhaseLayers();
	for (uint l = 0; l < num_layers; ++l)
	{
		uint32 include = i.Bits() & 0xff, exclude = i.Bits() & i.Bits() & 0xff;
		if (i.Int(0, 3) != 0)
			bp.ConfigureLayer(BroadPhaseLayer(uint8(l)), include, exclude);
	}
	ObjectVsBroadPhaseLayerFilterMask bp_filter(bp);
	ObjectLayerPairFilterMask filter;
	ObjectLayer layers[4];
	for (ObjectLayer &l : layers)
	{
		// Few groups, so that some layers do not collide
		uint32 group = i.Bits() & i.Bits() & 0xff, mask = i.Bits() & 0xff;
		l = ObjectLayerPairFilterMask::sGetObjectLayer(group, mask);
		o(uint32(l), ObjectLayerPairFilterMask::sGetGroup(l), ObjectLayerPairFilterMask::sGetMask(l), uint32(bp.GetBroadPhaseLayer(l).GetValue()));
	}
	for (ObjectLayer a : layers)
	{
		for (ObjectLayer b : layers)
			o(filter.ShouldCollide(a, b), DefaultObjectLayerFilter(filter, a).ShouldCollide(b), SpecifiedObjectLayerFilter(a).ShouldCollide(b));
		for (uint l = 0; l < num_layers; ++l)
			o(bp_filter.ShouldCollide(a, BroadPhaseLayer(uint8(l))), DefaultBroadPhaseLayerFilter(bp_filter, a).ShouldCollide(BroadPhaseLayer(uint8(l))));
	}
}

static void sLayerTable(In &i, Out &o)
{
	uint num_layers = uint(i.Int(1, 9)), num_bp_layers = uint(i.Int(1, 5));
	ObjectLayerPairFilterTable filter(num_layers);
	for (int n = i.Int(0, 20); n > 0; --n)
	{
		ObjectLayer a = ObjectLayer(uint(i.Int(0, 8)) % num_layers), b = ObjectLayer(uint(i.Int(0, 8)) % num_layers);
		if (i.Int(0, 3) == 0)
			filter.DisableCollision(a, b);
		else
			filter.EnableCollision(a, b);
	}
	BroadPhaseLayerInterfaceTable bp(num_layers, num_bp_layers);
	for (uint l = 0; l < num_layers; ++l)
		bp.MapObjectToBroadPhaseLayer(ObjectLayer(l), BroadPhaseLayer(uint8(uint(i.Int(0, 4)) % num_bp_layers)));
	ObjectVsBroadPhaseLayerFilterTable bp_filter(bp, num_bp_layers, filter, num_layers);
	o(filter.GetNumObjectLayers(), bp.GetNumBroadPhaseLayers(), bp_filter.GetNumBroadPhaseLayers());
	for (uint a = 0; a < num_layers; ++a)
	{
		for (uint b = 0; b < num_layers; ++b)
			o(filter.ShouldCollide(ObjectLayer(a), ObjectLayer(b)));
		for (uint b = 0; b < num_bp_layers; ++b)
			o(bp_filter.ShouldCollide(ObjectLayer(a), BroadPhaseLayer(uint8(b))));
	}
}

/// Everything else that has a binary state, and the comparison of recorders
static void sSaved(In &i, Out &o)
{
	String name;
	for (int n = i.Int(0, 9); n > 0; --n)
		name.push_back(char(i.Int(0, 127)));
	Ref<PhysicsMaterial> materials[] = { new PhysicsMaterial, new PhysicsMaterialSimple(name, Color(i.Bits())), new PhysicsMaterialSimple };
	uint32 index1 = i.Bits() & BodyID::cMaxBodyIndex, sequence1 = i.Bits() & 0xff, index2 = i.Bits() & BodyID::cMaxBodyIndex;
	BodyID a(index1, uint8(sequence1)), b(index2, 0);
	SubShapeID s;
	s.SetValue(i.Bits());
	EMotionType type = EMotionType(i.Int(0, 2));
	EMotionQuality quality = EMotionQuality(i.Int(0, 1));
	EAllowedDOFs dofs = EAllowedDOFs(i.Int(0, 63));
	dofs = (dofs ^ EAllowedDOFs::Plane2D) | (~dofs & EAllowedDOFs::RotationY);

	StateRecorderImpl recorder, other;
	for (const PhysicsMaterial *m : materials)
		m->SaveBinaryState(recorder);
	recorder.Write(a);
	recorder.Write(BodyID());
	recorder.Write(s);
	recorder.Write(BodyPair(a, b));
	recorder.Write(SubShapeIDPair(a, s, b, SubShapeID()));
	recorder.Write(type);
	recorder.Write(quality);
	recorder.Write(dofs);
	sData(o, recorder);

	std::string data = recorder.GetData();
	int change = i.Int(0, 2); // Nothing, a byte or the length
	if (change == 1)
		data[i.Bits() % data.size()] ^= 1;
	else if (change == 2)
		data.pop_back();
	other.WriteBytes(data.data(), data.size());
	o(recorder.IsEqual(other));
}

static void sSettings(In &, Out &o)
{
	PhysicsSettings s;
	o(s.mMaxInFlightBodyPairs, s.mStepListenersBatchSize, s.mStepListenerBatchesPerJob, s.mBaumgarte, s.mSpeculativeContactDistance, s.mPenetrationSlop, s.mLinearCastThreshold, s.mLinearCastMaxPenetration, s.mManifoldTolerance, s.mMaxPenetrationDistance);
	o(s.mBodyPairCacheMaxDeltaPositionSq, s.mBodyPairCacheCosMaxDeltaRotationDiv2, s.mContactNormalCosMaxDeltaRotation, s.mContactPointPreserveLambdaMaxDistSq, s.mInternalEdgeRemovalVertexToleranceSq);
	o(s.mNumVelocitySteps, s.mNumPositionSteps, s.mMinVelocityForRestitution, s.mTimeBeforeSleep, s.mPointVelocitySleepThreshold);
	o(s.mConstraintWarmStart, s.mUseBodyPairContactCache, s.mUseManifoldReduction, s.mUseLargeIslandSplitter, s.mAllowSleeping, s.mCheckActiveEdges);
	o(cDefaultCollisionTolerance, cDefaultPenetrationTolerance, cDefaultConvexRadius, cCapsuleProjectionSlop, cDefaultInternalEdgeRemovalVertexToleranceSq, cMaxPhysicsJobs, cMaxPhysicsBarriers);
	o(JPH_RTTI(CollisionGroup)->GetHash());
}

static Register sFilters("physics.filters", {
	{ "groups", sGroups },
	{ "layer_mask", sLayerMask },
	{ "layer_table", sLayerTable },
	{ "saved", sSaved },
	{ "settings", sSettings },
});
