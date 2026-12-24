// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// What a step draws, and the bodies with all settings

#include "DrawLogger.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace { // Other files have types and functions with these names

class Layers : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

Ref<Shape> sBodyShape(In &i)
{
	switch (i.Int(0, 5))
	{
	case 0:		return new SphereShape(i.Range(0.3f, 0.8f));
	case 1:		return new BoxShape(i.V3(0.3f, 1), 0.05f);
	case 2:		{ float h = i.Range(0.2f, 0.8f), r = i.Range(0.2f, 0.5f); return new CapsuleShape(h, r); }
	case 3:		{ float h = i.Range(0.2f, 0.8f), r = i.Range(0.3f, 0.8f); return new CylinderShape(h, r, 0.05f); }
	case 4:
		{
			Array<Vec3> points;
			for (int n = i.Int(4, 12); n > 0; --n)
				points.push_back(i.V3(-1, 1));
			return ConvexHullShapeSettings(points.data(), int(points.size()), 0.05f).Create().Get();
		}
	default:
		{
			StaticCompoundShapeSettings compound;
			compound.AddShape(Vec3(-0.5f, 0, 0), Quat::sIdentity(), new BoxShape(i.V3(0.3f, 0.6f), 0.05f));
			compound.AddShape(Vec3(0.5f, 0, 0), Quat::sIdentity(), new BoxShape(i.V3(0.3f, 0.6f), 0.05f));
			return compound.Create().Get();
		}
	}
}

/// Does not draw one body
class Skip : public BodyDrawFilter
{
public:
	bool		ShouldDraw(const Body &inBody) const override		{ return inBody.GetID().GetIndex() != mIndex; }

	uint32		mIndex;
};

/// Boxes in a grid, so that on the floor one manifold gets more than 32 points
Ref<Shape> sPlate()
{
	StaticCompoundShapeSettings plate;
	for (int x = 0; x < 4; ++x)
		for (int z = 0; z < 3; ++z)
			plate.AddShape(Vec3(0.3f * x - 0.45f, 0, 0.3f * z - 0.3f), Quat::sIdentity(), new BoxShape(Vec3::sReplicate(0.1f), 0.02f));
	return plate.Create().Get();
}

void sStep(In &i, Out &o)
{
	DrawLogger renderer;
	uint32 switches = uint32(i.Int(0, 31));
	ContactConstraintManager::sDrawContactPoint = (switches & 1) != 0;
	ContactConstraintManager::sDrawSupportingFaces = (switches & 2) != 0;
	ContactConstraintManager::sDrawContactPointReduction = (switches & 4) != 0;
	ContactConstraintManager::sDrawContactManifolds = (switches & 8) != 0;
	PhysicsSystem::sDrawMotionQualityLinearCast = (switches & 16) != 0;

	uint32 bits = uint32(i.Int(0, 2047));
	BodyManager::DrawSettings settings;
	settings.mDrawGetSupportFunction = (bits & 1) != 0 && (bits & 2) != 0;
	settings.mDrawSupportDirection = (bits & 4) != 0;
	settings.mDrawGetSupportingFace = (bits & 8) != 0;
	settings.mDrawShape = (bits & 16) == 0;
	settings.mDrawShapeWireframe = (bits & 32) != 0;
	settings.mDrawBoundingBox = (bits & 64) != 0;
	settings.mDrawCenterOfMassTransform = (bits & 128) != 0;
	settings.mDrawWorldTransform = (bits & 256) != 0;
	settings.mDrawVelocity = (bits & 512) != 0;
	settings.mDrawMassAndInertia = (bits & 1024) != 0;
	settings.mDrawSleepStats = i.Int(0, 1) != 0;
	settings.mDrawShapeColor = BodyManager::EShapeColor(i.Int(0, 5));

	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter pairs;
	PhysicsSystem system;
	system.Init(32, 0, 64, 1024, layers, object_vs_broad_phase, pairs);
	PhysicsSettings physics = system.GetPhysicsSettings();
	physics.mUseManifoldReduction = i.Int(0, 3) != 0;
	physics.mTimeBeforeSleep = i.Range(0.05f, 0.5f);
	system.SetPhysicsSettings(physics);

	BodyInterface &bodies = system.GetBodyInterface();
	bodies.CreateAndAddBody(BodyCreationSettings(new BoxShape(Vec3(10, 1, 10)), RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, 0), EActivation::DontActivate);
	for (int n = i.Int(2, 6); n > 0; --n)
	{
		Ref<Shape> shape = sBodyShape(i);
		float x = i.Range(-1.5f, 1.5f), y = i.Range(0.2f, 2.5f), z = i.Range(-1.5f, 1.5f);
		Quat rotation = i.Int(0, 2) == 0? Quat::sIdentity() : i.Rot();
		int type = i.Int(0, 7);
		BodyCreationSettings body(shape, RVec3(x, y, z), rotation, type == 0? EMotionType::Kinematic : EMotionType::Dynamic, 1);
		body.mIsSensor = type == 1;
		body.mLinearVelocity = i.V3(-2, 2);
		body.mAngularVelocity = i.V3(-2, 2);
		if (i.Int(0, 3) == 0) // A body that can fall asleep
			{
			body.mLinearVelocity = body.mAngularVelocity = Vec3::sZero();
			body.mGravityFactor = 0;
		}
		if (i.Int(0, 7) == 0) // Without translation the inverse mass is 0
			body.mAllowedDOFs = EAllowedDOFs::RotationX | EAllowedDOFs::RotationY | EAllowedDOFs::RotationZ;
		if (i.Int(0, 3) == 0)
		{
			body.mMotionQuality = EMotionQuality::LinearCast;
			body.mLinearVelocity.SetY(i.Range(-200, -50));
		}
		bodies.CreateAndAddBody(body, EActivation::Activate);
	}
	// A body that is not in the broad phase is not drawn
	bodies.CreateBody(BodyCreationSettings(new SphereShape(0.5f), RVec3(3, 3, 3), Quat::sIdentity(), EMotionType::Dynamic, 1));
	if (i.Int(0, 1) == 0)
		bodies.CreateAndAddBody(BodyCreationSettings(sPlate(), RVec3(4, Real(0.1f), 4), Quat::sIdentity(), EMotionType::Dynamic, 1), EActivation::Activate);
	Skip skip;
	skip.mIndex = uint32(i.Int(0, 7));
	system.OptimizeBroadPhase();

	TempAllocatorImpl temp(1024 * 1024);
	JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
	for (int step = 0; step < 16; ++step)
	{
		system.Update(1.0f / 60.0f, 1, &temp, &jobs);
		system.DrawBodies(settings, &renderer, &skip);
		renderer.Result(o);
	}

	ContactConstraintManager::sDrawContactPoint = false;
	ContactConstraintManager::sDrawSupportingFaces = false;
	ContactConstraintManager::sDrawContactPointReduction = false;
	ContactConstraintManager::sDrawContactManifolds = false;
	PhysicsSystem::sDrawMotionQualityLinearCast = false;
}

/// What the buoyancy draws of the submerged volumes
void sSubmerged(In &i, Out &o)
{
	DrawLogger renderer;
	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter pairs;
	PhysicsSystem system;
	system.Init(8, 0, 8, 8, layers, object_vs_broad_phase, pairs);
	Ref<Shape> shape = sBodyShape(i);
	if (i.Int(0, 2) == 0) // Inside out
		shape = new ScaledShape(shape, Vec3(-1, 1, 1));
	Vec3 position = i.V3(-1, 1);
	BodyCreationSettings settings(shape, RVec3(position), i.Rot(), EMotionType::Dynamic, 1);
	Body &body = *system.GetBodyInterface().CreateBody(settings);
	Shape::sDrawSubmergedVolumes = true;
	for (int n = 0; n < 4; ++n)
	{
		float height = i.Range(-2, 2);
		Vec3 normal = i.Int(0, 1) == 0? Vec3::sAxisY() : i.Dir();
		body.ApplyBuoyancyImpulse(body.GetCenterOfMassPosition() + height * normal, normal, 1.1f, 0.3f, 0.05f, Vec3::sZero(), Vec3(0, -9.81f, 0), 1.0f / 60.0f);
		renderer.Result(o);
	}
	Shape::sDrawSubmergedVolumes = false;
}

Register sRegister("phys.draw_step", {
	{ "step", sStep },
	{ "submerged", sSubmerged },
});

} // namespace
