// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/EstimateCollisionResponse.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace {

class Layers : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

/// Two bodies with any motion types and locked axes, and points near them. The numbers of points are those of a manifold,
/// or up to 64. A quarter has one point without friction, which always gets one iteration.
void sEstimate(In &i, Out &o)
{
	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter object_vs_object;
	PhysicsSystem system;
	system.Init(2, 0, 64, 64, layers, object_vs_broad_phase, object_vs_object);
	bool is_one_point = i.Int(0, 3) == 0;
	RVec3 base = i.Int(0, 1) != 0? RVec3(1000, 0, -1000) : RVec3::sZero();
	const Body *bodies[2];
	for (const Body *&body : bodies)
	{
		RefConst<Shape> shape = new BoxShape(i.V3(0.2f, 2.0f));
		RVec3 position = base + i.V3(-1, 1);
		Quat rotation = i.Rot();
		EMotionType motion = EMotionType(min(i.Int(0, 5), 2)); // Most are dynamic
		BodyCreationSettings settings(shape, position, rotation, motion, 0);
		if (i.Int(0, 1) == 0)
			settings.mAllowedDOFs = EAllowedDOFs(i.Int(1, 63));
		Vec3 linear_velocity = i.V3(-5, 5), angular_velocity = i.V3(-3, 3);
		if (motion != EMotionType::Static)
		{
			settings.mLinearVelocity = linear_velocity;
			settings.mAngularVelocity = angular_velocity;
		}
		body = system.GetBodyInterface().CreateBody(settings);
	}

	ContactManifold manifold;
	manifold.mBaseOffset = base;
	manifold.mWorldSpaceNormal = i.Dir();
	int num_points = is_one_point? 1 : i.Int(0, 7) == 0? i.Int(5, 64) : i.Int(0, 4);
	for (int p = 0; p < num_points; ++p)
	{
		manifold.mRelativeContactPointsOn1.push_back(i.V3(-1, 1));
		manifold.mRelativeContactPointsOn2.push_back(i.V3(-1, 1));
	}
	ContactSettings settings;
	settings.mCombinedFriction = is_one_point || i.Int(0, 3) == 0? 0.0f : i.Range(0, 1);
	settings.mCombinedRestitution = i.Int(0, 1) == 0? 0.0f : i.Range(0, 1);
	if (i.Int(0, 1) != 0)
	{
		settings.mInvMassScale1 = i.Range(0, 2);
		settings.mInvInertiaScale1 = i.Range(0, 2);
		settings.mInvMassScale2 = i.Range(0, 2);
		settings.mInvInertiaScale2 = i.Range(0, 2);
	}
	settings.mIsSensor = i.Int(0, 15) == 0;
	if (i.Int(0, 1) != 0)
	{
		settings.mRelativeLinearSurfaceVelocity = i.V3(-2, 2);
		settings.mRelativeAngularSurfaceVelocity = i.V3(-2, 2);
	}
	float min_velocity = i.Range(0, 2);
	uint iterations = is_one_point? 0 : uint(i.Int(0, 10)); // One point gets one iteration, and more give the same

	CollisionEstimationResult result;
	EstimateCollisionResponse(*bodies[0], *bodies[1], manifold, result, settings, min_velocity, iterations);
	o(result.mLinearVelocity1, result.mAngularVelocity1, result.mLinearVelocity2, result.mAngularVelocity2);
	o(result.mFrictionPoint, result.mFrictionImpulse, result.mAngularFrictionImpulse, uint32(result.mContactImpulse.size()));
	for (float impulse : result.mContactImpulse)
		o(impulse);
}

Register sCollisionResponse("phys.collision_response", { { "estimate", sEstimate } });

} // namespace
