// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include "OffsetShape.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Constraints/MotorSettings.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>

/// Runs a constraint without a step: the constructor, the setters and the functions that the solver calls. T is a class
/// with the types Settings and Constraint and the functions sFill (the settings), sChange (one setter), sMotor and sResult
/// (what the getters return).
namespace ConstraintCase {

struct Layers final : BroadPhaseLayerInterface
{
	uint			GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer	GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *	GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

inline SpringSettings sSpring(In &i)
{
	SpringSettings s;
	s.mMode = ESpringMode(i.Int(0, 2));
	float scale = s.mMode == ESpringMode::FrequencyAndDamping? 1.0f : 100.0f;
	s.mFrequency = i.Int(0, 2) == 0? 0.0f : scale * i.Range(0.5f, 10);
	s.mDamping = i.Int(0, 2) == 0? 0.0f : scale * i.Range(0.1f, 2);
	return s;
}

inline MotorSettings sMotorSettings(In &i)
{
	MotorSettings s;
	s.mSpringSettings = sSpring(i);
	if (i.Int(0, 1) == 0)
	{
		s.mMinForceLimit = -i.Range(0, 1000);
		s.mMaxForceLimit = i.Range(0, 1000);
		s.mMinTorqueLimit = -i.Range(0, 1000);
		s.mMaxTorqueLimit = i.Range(0, 1000);
	}
	return s;
}

/// inNone: the limit that does not limit
inline void sLimits(In &i, float inMax, float inNone, float &outMin, float &outMax)
{
	int kind = i.Int(0, 4);
	outMin = kind == 0 || kind == 3? -inNone : kind == 4? 0.0f : -i.Range(0, inMax);
	outMax = kind == 0 || kind == 2? inNone : kind == 4? 0.0f : i.Range(0, inMax);
}

/// The frames on both bodies. In world space the bodies are around (inOffset, inOffset, inOffset).
template <class T>
void sFrames(In &i, float inOffset, T &o, Vec3 &outAxis1, Vec3 &outNormal1, Vec3 &outAxis2, Vec3 &outNormal2)
{
	o.mSpace = EConstraintSpace(i.Int(0, 1));
	Vec3 center = Vec3::sReplicate(o.mSpace == EConstraintSpace::WorldSpace? inOffset : 0.0f);
	Vec3 point1 = center + i.V3(-1.5f, 1.5f);
	Vec3 point2 = i.Int(0, 1) == 0? point1 : center + i.V3(-1.5f, 1.5f);
	o.mPoint1 = RVec3(point1);
	o.mPoint2 = RVec3(point2);
	outAxis1 = i.Dir();
	outNormal1 = outAxis1.GetNormalizedPerpendicular();
	outAxis2 = outAxis1;
	outNormal2 = outNormal1;
	switch (i.Int(0, 3))
	{
	case 0:		break;
	case 1:		outAxis2 = (outAxis1 + i.V3(-0.2f, 0.2f)).Normalized(); outNormal2 = outAxis2.GetNormalizedPerpendicular(); break;
	case 2:		outNormal2 = outNormal1 * -1.0f; break;
	default:	outAxis2 = i.Dir(); outNormal2 = outAxis2.GetNormalizedPerpendicular(); break;
	}
}

inline Body *sBody(In &i, BodyInterface &inInterface, float inOffset, EMotionType inType)
{
	Vec3 half_extent = i.V3(0.5f, 1.5f);
	Vec3 position = Vec3::sReplicate(inOffset) + i.V3(-1, 1);
	Quat rotation = i.Rot();
	BodyCreationSettings b(sOffsetShape(i.Int(0, 2), half_extent), RVec3(position), rotation, inType, 0);
	if (i.Int(0, 3) == 0)
		b.mAllowedDOFs = EAllowedDOFs(i.Int(1, 63));
	b.mLinearVelocity = i.V3(-3, 3);
	b.mAngularVelocity = i.V3(-3, 3);
	return inInterface.CreateBody(b);
}

inline void sHash(Out &o, const std::string &inBytes)	{ o(uint32(inBytes.size()), HashBytes(inBytes.data(), uint(inBytes.size()))); }

template <class T>
void sCase(In &i, Out &o, Body &b1, Body &b2, float inOffset)
{
	typename T::Settings settings;
	settings.mEnabled = i.Int(0, 1) != 0;
	settings.mConstraintPriority = i.Bits();
	settings.mNumVelocityStepsOverride = i.Int(0, 255);
	settings.mNumPositionStepsOverride = i.Int(0, 255);
	T::sFill(i, inOffset, settings);
	auto create = [&] { return Ref<typename T::Constraint>(static_cast<typename T::Constraint *>(settings.Create(b1, b2))); };
	Ref<typename T::Constraint> c = create();
	o(c->GetConstraintToBody1Matrix(), c->GetConstraintToBody2Matrix());
	T::sResult(*c, o);

	Out log; // The hash is enough for these
	for (int step = 0; step < 3; ++step)
	{
		int change = i.Int(0, 7);
		if (change < 2)
			T::sChange(i, *c);
		else if (change == 2 || change == 3)
		{
			// The world never changes its shape
			Vec3 delta = i.V3(-0.5f, 0.5f);
			BodyID id = (change == 2? b1 : b2).GetID();
			if (!id.IsInvalid())
				c->NotifyShapeChanged(id, delta);
		}
		else if (change == 4)
			c->ResetWarmStart();
		else if (change == 5)
		{
			StateRecorderImpl state;
			c->SaveState(state);
			c = create();
			c->RestoreState(state);
		}
		T::sMotor(i, *c);

		auto velocities = [&](bool inApplied) { log(inApplied, b1.GetLinearVelocity(), b1.GetAngularVelocity(), b2.GetLinearVelocity(), b2.GetAngularVelocity()); };
		float delta_time = 1.0f / float(i.Int(1, 4) * 30);
		c->SetupVelocityConstraint(delta_time);
		c->WarmStartVelocityConstraint(i.Int(0, 1) == 0? 1.0f : i.Range(0, 1));
		velocities(false);
		for (int k = 0; k < 3; ++k)
			velocities(c->SolveVelocityConstraint(delta_time));
		T::sResult(*c, o);
		for (int k = 0; k < 2; ++k)
		{
			bool applied = c->SolvePositionConstraint(delta_time, 0.2f);
			log(applied, b1.GetCenterOfMassPosition(), b1.GetRotation(), b2.GetCenterOfMassPosition(), b2.GetRotation());
		}
		StateRecorderImpl state;
		c->SaveState(state);
		sHash(log, sCanonicalState(state.GetData()));
	}
	o(uint32(log.mWords.size()), HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
	T::sResult(*c, o);

	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	c->GetConstraintSettings()->SaveBinaryState(wrapper);
	sHash(o, stream.str());
}

struct World
{
	Layers							mLayers;
	ObjectVsBroadPhaseLayerFilter	mObjectVsBroadPhase;
	ObjectLayerPairFilter			mObjectPairs;
	PhysicsSystem					mSystem;

					World()														{ mSystem.Init(2, 0, 1, 1, mLayers, mObjectVsBroadPhase, mObjectPairs); }

	/// A dynamic body that is not rotated, for the cases that random numbers do not hit
	Body &			Add(Vec3 inPosition, Vec3 inVelocity = Vec3::sZero(), EAllowedDOFs inDOFs = EAllowedDOFs::All)
	{
		BodyCreationSettings b(new BoxShape(Vec3::sOne()), RVec3(inPosition), Quat::sIdentity(), EMotionType::Dynamic, 0);
		b.mLinearVelocity = inVelocity;
		b.mAllowedDOFs = inDOFs;
		return *mSystem.GetBodyInterface().CreateBody(b);
	}
};

/// Body 1 becomes kinematic and dynamic again, then with another mass, and a velocity that the constraint must change
template <class T>
void sChangedBody(In &i, Out &o)
{
	World world;
	Body &b1 = world.Add(i.V3(-1, 1), i.V3(-3, 3));
	Body &b2 = world.Add(i.V3(-1, 1), i.V3(-3, 3));
	typename T::Settings settings;
	Ref<typename T::Constraint> c = static_cast<typename T::Constraint *>(settings.Create(b1, b2));
	for (int step = 0; step < 3; ++step)
	{
		b1.SetMotionType(step == 1? EMotionType::Kinematic : EMotionType::Dynamic);
		if (step == 2)
		{
			b1.GetMotionProperties()->SetInverseMass(0.01f);
			b1.SetLinearVelocity(Vec3(1, 2, 3));
		}
		c->SetupVelocityConstraint(1.0f / 60.0f);
		c->SolveVelocityConstraint(1.0f / 60.0f);
		o(b1.GetLinearVelocity(), b1.GetAngularVelocity(), b2.GetLinearVelocity(), b2.GetAngularVelocity());
	}
}

/// Each pair of motion types. The world is one too.
template <class T>
void sCases(In &i, Out &o)
{
	constexpr EMotionType S = EMotionType::Static, K = EMotionType::Kinematic, D = EMotionType::Dynamic;
	static constexpr EMotionType cPairs[][2] = { { D, D }, { D, K }, { D, S }, { K, D }, { S, D }, { S, D }, { D, S } };

	World world;
	BodyInterface &bodies = world.mSystem.GetBodyInterface();
	for (int n = 0; n < 7; ++n)
	{
		float offset = i.Int(0, 1) == 0? 0.0f : 1000.0f;
		Body &b1 = n == 5? Body::sFixedToWorld : *sBody(i, bodies, offset, cPairs[n][0]);
		Body &b2 = n == 6? Body::sFixedToWorld : *sBody(i, bodies, offset, cPairs[n][1]);
		sCase<T>(i, o, b1, b2, offset);
		for (const Body *b : { &b1, &b2 })
			if (b != &Body::sFixedToWorld)
				bodies.DestroyBody(b->GetID());
	}
}

} // namespace ConstraintCase
