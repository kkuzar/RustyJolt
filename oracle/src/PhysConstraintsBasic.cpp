// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "ConstraintCase.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>

namespace {

/// The golden file holds only the seed of a case, as in PhysConstraintParts.cpp. Each draw is a statement.
struct Script
{
	uint32		operator () (uint32 inMax)			{ mSeed = mSeed * 1664525 + 1013904223; return (mSeed >> 8) % inMax; }
	float		F(float inMin, float inMax)			{ return inMin + (inMax - inMin) * (float((*this)(1 << 24)) / 16777216.0f); }
	Vec3		V(float inMax)						{ float x = F(-inMax, inMax), y = F(-inMax, inMax), z = F(-inMax, inMax); return Vec3(x, y, z); }
	Vec3		Dir()								{ if ((*this)(3) == 0) return Vec3::sAxisY(); Vec3 v = V(1); return v.LengthSq() > 0.01f? v.Normalized() : Vec3::sAxisX(); }
	Quat		Rot()								{ if ((*this)(4) == 0) return Quat::sIdentity(); Vec3 axis = Dir(); return Quat::sRotation(axis, F(-3, 3)); }

	/// Often 0 or -0
	Vec3		Special(float inMax)
	{
		Vec3 v = V(inMax);
		switch ((*this)(8))
		{
		case 0:		return Vec3::sZero();
		case 1:		return Vec3::sReplicate(-0.0f);
		case 2:		return Vec3(-0.0f, v.GetY(), v.GetZ());
		case 3:		return Vec3(v.GetX(), 0.0f, -0.0f);
		default:	return v;
		}
	}

	/// The space and a point for each body. In world space the bodies are around mCenter.
	template <class T>
	void		Points(T &o)
	{
		o.mSpace = EConstraintSpace((*this)(2));
		Vec3 center = o.mSpace == EConstraintSpace::WorldSpace? mCenter : Vec3::sZero();
		Vec3 point1 = center + Special(1.5f);
		Vec3 point2 = center + Special(1.5f);
		if ((*this)(2) == 0)
			point2 = point1;
		o.mPoint1 = RVec3(point1);
		o.mPoint2 = RVec3(point2);
	}

	SpringSettings Spring()
	{
		SpringSettings o;
		o.mMode = ESpringMode((*this)(3));
		float scale = o.mMode == ESpringMode::FrequencyAndDamping? 1.0f : 100.0f;
		uint32 stiffness = (*this)(6);
		o.mFrequency = stiffness < 3? 0.0f : stiffness == 3? -1.0f : scale * F(0.5f, 10);
		o.mDamping = (*this)(3) == 0? 0.0f : scale * F(0.1f, 2);
		return o;
	}

	uint32		mSeed;
	Vec3		mCenter = Vec3::sZero();
};

struct PointCase
{
	using Settings = PointConstraintSettings;
	using Constraint = PointConstraint;

	static void	sFill(Script &s, Settings &o)		{ s.Points(o); }
	static void	sChange(Script &s, Constraint &c)
	{
		PointConstraintSettings o;
		s.Points(o);
		if (s(2) == 0)
			c.SetPoint1(o.mSpace, o.mPoint1);
		else
			c.SetPoint2(o.mSpace, o.mPoint2);
	}
	static void	sResult(const Constraint &c, Out &o)	{ o(c.GetTotalLambdaPosition(), c.GetLocalSpacePoint1(), c.GetLocalSpacePoint2()); }
};

struct FixedCase
{
	using Settings = FixedConstraintSettings;
	using Constraint = FixedConstraint;

	static void	sFill(Script &s, Settings &o)
	{
		s.Points(o);
		o.mAutoDetectPoint = s(2) == 0;
		o.mAxisX1 = s.Dir();
		o.mAxisY1 = o.mAxisX1.GetNormalizedPerpendicular();
		o.mAxisX2 = o.mAxisX1;
		o.mAxisY2 = o.mAxisY1;
		switch (s(4))
		{
		case 0:		o.mAxisX2 = s.Dir(); o.mAxisY2 = o.mAxisX2.GetNormalizedPerpendicular(); break;
		case 1:		o.mAxisY2 = o.mAxisY1 * -1.0f; break;
		default:	break;
		}
	}
	static void	sChange(Script &, Constraint &)		{ }
	static void	sResult(const Constraint &c, Out &o)	{ o(c.GetTotalLambdaPosition(), c.GetTotalLambdaRotation()); }
};

struct DistanceCase
{
	using Settings = DistanceConstraintSettings;
	using Constraint = DistanceConstraint;

	/// Negative: the distance of the points, so exactly at the limit
	static void	sLimits(Script &s, float &outMin, float &outMax)
	{
		uint32 kind = s(8);
		float a = s.F(0, 2);
		float b = s.F(0, 2);
		outMin = kind < 2 || kind == 4? -1.0f : kind == 3? 0.0f : kind == 5? a : min(a, b);
		outMax = kind < 2 || kind == 5? -1.0f : kind == 3? 0.0f : kind == 4 || kind == 2? 5.0f : kind == 6? outMin : max(a, b);
	}
	static void	sFill(Script &s, Settings &o)
	{
		s.Points(o);
		sLimits(s, o.mMinDistance, o.mMaxDistance);
		o.mLimitsSpringSettings = s.Spring();
	}
	static void	sChange(Script &s, Constraint &c)
	{
		switch (s(3))
		{
		case 0:
			{
				float min_distance, max_distance;
				sLimits(s, min_distance, max_distance);
				c.SetDistance(max(min_distance, 0.0f), max(max_distance, max(min_distance, 0.0f)));
				break;
			}

		case 1:		c.SetLimitsSpringSettings(s.Spring()); break;
		default:	c.GetLimitsSpringSettings().mFrequency = 0; break;
		}
	}
	static void	sResult(const Constraint &c, Out &o)	{ o(c.GetTotalLambdaPosition(), c.GetMinDistance(), c.GetMaxDistance(), c.GetLimitsSpringSettings().mFrequency); }
};

struct ConeCase
{
	using Settings = ConeConstraintSettings;
	using Constraint = ConeConstraint;

	static float sAngle(Script &s)					{ uint32 kind = s(5); float angle = s.F(0, 1.5f); return kind == 0? 0.0f : kind == 1? JPH_PI : angle; }
	static void	sFill(Script &s, Settings &o)
	{
		s.Points(o);
		o.mTwistAxis1 = s.Dir();
		switch (s(5))
		{
		case 0:		o.mTwistAxis2 = o.mTwistAxis1; break;
		case 1:		o.mTwistAxis2 = o.mTwistAxis1 * -1.0f; break;
		case 2:		o.mTwistAxis2 = (o.mTwistAxis1 + s.V(0.2f)).Normalized(); break;
		default:	o.mTwistAxis2 = s.Dir(); break;
		}
		o.mHalfConeAngle = sAngle(s);
	}
	static void	sChange(Script &s, Constraint &c)	{ c.SetHalfConeAngle(sAngle(s)); }
	static void	sResult(const Constraint &c, Out &o)	{ o(c.GetTotalLambdaPosition(), c.GetTotalLambdaRotation(), c.GetCosHalfConeAngle()); }
};

struct Layers final : BroadPhaseLayerInterface
{
	uint		GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override			{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

/// inAt: both bodies at one place without rotation, so that the points can be equal and a distance exact. inNoMass: a body
/// can have no inverse mass, which makes most constraints almost singular.
Body *sCreate(Script &s, BodyInterface &inInterface, bool inAt, bool inNoMass, EMotionType inType)
{
	Vec3 half_extent = Vec3::sReplicate(1) + s.V(0.5f);
	Vec3 position = s.mCenter + s.Special(2);
	Quat rotation = s.Rot();
	uint32 shape = s(4);
	if (inAt)
	{
		shape = 0;
		position = s.mCenter;
		rotation = Quat::sIdentity();
	}
	BodyCreationSettings b(sOffsetShape(shape, half_extent), RVec3(position), rotation, inType, 0);
	b.mAllowDynamicOrKinematic = s(2) == 0;
	uint32 dofs = s(6);
	uint32 any = 1 + s(63);
	if (dofs == 0)
		b.mAllowedDOFs = EAllowedDOFs(inNoMass? any : any | 1);
	else if (dofs == 1 && inNoMass)
		b.mAllowedDOFs = EAllowedDOFs::RotationX | EAllowedDOFs::RotationY | EAllowedDOFs::RotationZ;
	b.mLinearVelocity = s.Special(3);
	b.mAngularVelocity = s.Special(3);
	return inInterface.CreateBody(b);
}

/// The constructor, the setters and 3 steps. Writes hashes, and the getters at the end. Nothing when a value is not
/// finite, as in PhysConstraintParts.cpp, or when an impulse is very large: locked axes can make a constraint almost
/// singular, and a rotation of more than 1.0e9 radians differs between NEON and SSE4.1.
template <class T>
bool sCase(Script s, BodyInterface &inInterface, int inPair, Out &o)
{
	constexpr EMotionType S = EMotionType::Static, K = EMotionType::Kinematic, D = EMotionType::Dynamic;
	static constexpr EMotionType cPairs[][2] = { { D, D }, { D, K }, { D, S }, { K, D }, { S, D }, { S, D }, { D, S } };

	if (s(2) == 0)
		s.mCenter = Vec3::sReplicate(1000.0f);
	bool at = s(4) == 0;
	constexpr bool no_mass = std::is_same_v<T, FixedCase>;
	Body &b1 = inPair == 5? Body::sFixedToWorld : *sCreate(s, inInterface, at, no_mass, cPairs[inPair][0]);
	Body &b2 = inPair == 6? Body::sFixedToWorld : *sCreate(s, inInterface, at, no_mass, cPairs[inPair][1]);

	typename T::Settings settings;
	settings.mEnabled = s(2) == 0;
	settings.mConstraintPriority = s(1000);
	settings.mNumVelocityStepsOverride = s(256);
	settings.mNumPositionStepsOverride = s(256);
	T::sFill(s, settings);
	auto create = [&] { return Ref<typename T::Constraint>(static_cast<typename T::Constraint *>(settings.Create(b1, b2))); };
	Ref<typename T::Constraint> c = create();

	Out log;
	log(c->GetConstraintToBody1Matrix(), c->GetConstraintToBody2Matrix(), uint32(c->GetSubType()));
	T::sResult(*c, log);
	bool valid = true;
	for (int step = 0; step < 3; ++step)
	{
		uint32 change = s(10);
		if (change < 3)
			T::sChange(s, *c);
		else if (change < 5)
		{
			Vec3 delta = s.V(0.5f);
			BodyID id = (change == 3? b1 : b2).GetID();
			if (!id.IsInvalid()) // The world never changes its shape
				c->NotifyShapeChanged(id, delta);
			c->NotifyShapeChanged(BodyID(7), delta); // Another body
		}
		else if (change == 5)
			c->ResetWarmStart();
		else if (change == 6)
		{
			StateRecorderImpl state;
			c->SaveState(state);
			c = create();
			c->RestoreState(state);
		}

		auto velocities = [&](bool inApplied) { log(inApplied, b1.GetLinearVelocity(), b1.GetAngularVelocity(), b2.GetLinearVelocity(), b2.GetAngularVelocity()); };
		float delta_time = s(2) == 0? 1.0f / 60.0f : 1.0f / 30.0f;
		c->SetupVelocityConstraint(delta_time);
		c->WarmStartVelocityConstraint(s(2) == 0? 1.0f : 0.5f);
		velocities(false);
		for (int k = 0; k < 3; ++k)
		{
			bool applied = c->SolveVelocityConstraint(delta_time);
			velocities(applied);
		}
		size_t result = log.mWords.size();
		T::sResult(*c, log);
		for (; result < log.mWords.size(); ++result)
			valid &= abs(BitCast<float>(log.mWords[result])) < 1.0e7f;
		for (int k = 0; k < 2; ++k)
		{
			bool applied = c->SolvePositionConstraint(delta_time, 0.2f);
			log(applied, b1.GetCenterOfMassPosition(), b1.GetRotation(), b2.GetCenterOfMassPosition(), b2.GetRotation());
		}
		StateRecorderImpl state;
		c->SaveState(state);
		std::string data = state.GetData();
		log(uint32(data.size()), HashBytes(data.data(), uint(data.size())));
		for (const Body *b : { &b1, &b2 })
			valid &= isfinite(b->GetLinearVelocity().LengthSq() + b->GetAngularVelocity().LengthSq() + Vec3(b->GetCenterOfMassPosition()).LengthSq() + b->GetRotation().LengthSq());
	}
	if (valid)
	{
		o(uint32(log.mWords.size()), HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
		T::sResult(*c, o);
		std::ostringstream stream;
		StreamOutWrapper wrapper(stream);
		c->GetConstraintSettings()->SaveBinaryState(wrapper);
		std::string data = stream.str();
		o(uint32(data.size()), HashBytes(data.data(), uint(data.size())));
	}
	c = nullptr;
	for (const Body *b : { &b1, &b2 })
		if (b != &Body::sFixedToWorld)
			inInterface.DestroyBody(b->GetID());
	return valid;
}

/// Each pair of motion types 3 times. The world is one too.
template <class T>
void sCases(In &i, Out &o)
{
	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter object_pairs;
	PhysicsSystem system;
	system.Init(2, 0, 1, 1, layers, object_vs_broad_phase, object_pairs);
	for (int n = 0; n < 21; ++n)
		while (!sCase<T>(Script { i.Bits() }, system.GetBodyInterface(), n % 7, o))
			i.mWords.pop_back();
}

Register sRegister("phys.constraints_basic", {
	{ "point", sCases<PointCase> },
	{ "fixed", sCases<FixedCase> },
	{ "distance", sCases<DistanceCase> },
	{ "cone", sCases<ConeCase> },
	{ "point_changed_body", ConstraintCase::sChangedBody<PointCase> },
	{ "fixed_changed_body", ConstraintCase::sChangedBody<FixedCase> },
	{ "distance_changed_body", ConstraintCase::sChangedBody<DistanceCase> },
	{ "cone_changed_body", ConstraintCase::sChangedBody<ConeCase> },
});

} // namespace
