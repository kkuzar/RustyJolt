// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Constraints/ConstraintPart/AngleConstraintPart.h>
#include <Jolt/Physics/Constraints/ConstraintPart/AxisConstraintPart.h>
#include <Jolt/Physics/Constraints/ConstraintPart/DualAxisConstraintPart.h>
#include <Jolt/Physics/Constraints/ConstraintPart/HingeRotationConstraintPart.h>
#include <Jolt/Physics/Constraints/ConstraintPart/PointConstraintPart.h>
#include <Jolt/Physics/Constraints/ConstraintPart/RotationEulerConstraintPart.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>

namespace {

/// The golden file holds only the seed of a case, because a case needs thousands of numbers. Each draw is a statement
/// or stands in a braced list, so that the order is defined.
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

	float		Lambda()
	{
		float v = F(-1, 1);
		switch ((*this)(6))
		{
		case 0:		return 0.0f;
		case 1:		return -0.0f;
		case 2:		return 1.0e10f * v;
		case 3:		return 1.0e-20f * v;
		default:	return 10.0f * v;
		}
	}

	uint32		mSeed;
};

/// The arguments of the functions with a spring
struct Spring
{
	explicit	Spring(Script &s)
	{
		mKind = s(5);
		mDeltaTime = s(2) == 0? 1.0f / 60.0f : 1.0f / 30.0f;
		mBias = s(2) == 0? 0.0f : s.F(-2, 2);
		mC = s(4) == 0? 0.0f : s.F(-0.5f, 0.5f);
		mSettings.mMode = ESpringMode(s(3));
		float scale = mKind == 2 || (mKind > 2 && mSettings.mMode != ESpringMode::FrequencyAndDamping)? 100.0f : 1.0f;
		uint32 stiffness = s(6);
		mSettings.mFrequency = stiffness < 2? 0.0f : stiffness == 2? -1.0f : scale * s.F(0.1f, 20);
		mSettings.mDamping = s(3) == 0? 0.0f : scale * s.F(0.1f, 2);
		if (mKind == 4 && !mSettings.HasStiffnessOrDamping())
			mSettings.mFrequency = 1.5f;
	}

	template <class T, class... Args>
	void		Calculate(T &ioPart, const Args &... inArgs) const
	{
		switch (mKind)
		{
		case 0:		ioPart.CalculateConstraintProperties(inArgs..., mBias); break;
		case 1:		ioPart.CalculateConstraintPropertiesWithFrequencyAndDamping(mDeltaTime, inArgs..., mBias, mC, mSettings.mFrequency, mSettings.mDamping); break;
		case 2:		ioPart.CalculateConstraintPropertiesWithStiffnessAndDamping(mDeltaTime, inArgs..., mBias, mC, mSettings.mStiffness, mSettings.mDamping); break;
		case 3:		ioPart.CalculateConstraintPropertiesWithSettingsForLimit(mDeltaTime, inArgs..., mBias, mC, mSettings); break;
		default:	ioPart.CalculateConstraintPropertiesWithSettingsForMotor(mDeltaTime, inArgs..., mBias, mC, mSettings); break;
		}
	}

	uint32		mKind;
	float		mDeltaTime, mBias, mC;
	SpringSettings mSettings;
};

struct Limits
{
	explicit	Limits(Script &s)
	{
		uint32 kind = s(4);
		float v = s.F(0, 5);
		mMin = kind == 0? 0.0f : kind == 1? -v : -FLT_MAX;
		mMax = kind == 2? 0.0f : kind == 1? v : FLT_MAX;
	}

	float		mMin, mMax;
};

Mat44 sRotation(const Body &inBody)					{ return Mat44::sRotation(inBody.GetRotation()); }

struct AxisCase
{
	void		Setup(Script &s, Body &b1, Body &b2)
	{
		mAxis = s.Dir();
		// Parallel to the axis: no rotation
		Vec3 r1 = s.Special(2);
		if (s(4) == 0)
			r1 = 0.5f * mAxis;
		Vec3 r2 = s.Special(2);
		if (s(4) == 0)
			r2 = -0.5f * mAxis;
		Spring(s).Calculate(mPart, b1, r1, b2, r2, mAxis);
	}
	void		Warm(Body &b1, Body &b2, float inRatio)	{ mPart.WarmStart(b1, b2, mAxis, inRatio); }
	bool		Solve(Script &s, Body &b1, Body &b2)	{ Limits l(s); return mPart.SolveVelocityConstraint(b1, b2, mAxis, l.mMin, l.mMax); }
	bool		Position(Script &s, Body &b1, Body &b2)	{ float c = s(4) == 0? 0.0f : s.F(-0.1f, 0.1f); return mPart.SolvePositionConstraint(b1, b2, mAxis, c, 0.2f); }
	bool		IsActive() const						{ return mPart.IsActive(); }

	AxisConstraintPart mPart;
	Vec3		mAxis;
};

struct AngleCase
{
	void		Setup(Script &s, Body &b1, Body &b2)	{ mAxis = s.Dir(); Spring(s).Calculate(mPart, b1, b2, mAxis); }
	void		Warm(Body &b1, Body &b2, float inRatio)	{ mPart.WarmStart(b1, b2, inRatio); }
	bool		Solve(Script &s, Body &b1, Body &b2)	{ Limits l(s); return mPart.SolveVelocityConstraint(b1, b2, mAxis, l.mMin, l.mMax); }
	bool		Position(Script &s, Body &b1, Body &b2)	{ float c = s(4) == 0? 0.0f : s.F(-0.1f, 0.1f); return mPart.SolvePositionConstraint(b1, b2, c, 0.2f); }
	bool		IsActive() const						{ return mPart.IsActive(); }

	AngleConstraintPart mPart;
	Vec3		mAxis;
};

struct PointCase
{
	void		Setup(Script &s, Body &b1, Body &b2)
	{
		Vec3 r1 = s.Special(2);
		Vec3 r2 = s.Special(2);
		mPart.CalculateConstraintProperties(b1, sRotation(b1), r1, b2, sRotation(b2), r2);
	}
	void		Warm(Body &b1, Body &b2, float inRatio)	{ mPart.WarmStart(b1, b2, inRatio); }
	bool		Solve(Script &, Body &b1, Body &b2)		{ return mPart.SolveVelocityConstraint(b1, b2); }
	bool		Position(Script &, Body &b1, Body &b2)	{ return mPart.SolvePositionConstraint(b1, b2, 0.2f); }
	bool		IsActive() const						{ return mPart.IsActive(); }

	PointConstraintPart mPart;
};

struct RotationEulerCase
{
	void		Setup(Script &, Body &b1, Body &b2)		{ mPart.CalculateConstraintProperties(b1, sRotation(b1), b2, sRotation(b2)); }
	void		Warm(Body &b1, Body &b2, float inRatio)	{ mPart.WarmStart(b1, b2, inRatio); }
	bool		Solve(Script &, Body &b1, Body &b2)		{ return mPart.SolveVelocityConstraint(b1, b2); }
	bool		Position(Script &s, Body &b1, Body &b2)
	{
		Quat inv_initial_orientation = s(3) == 0? RotationEulerConstraintPart::sGetInvInitialOrientation(b1, b2) : s.Rot();
		return mPart.SolvePositionConstraint(b1, b2, inv_initial_orientation, 0.2f);
	}
	bool		IsActive() const						{ return mPart.IsActive(); }

	RotationEulerConstraintPart mPart;
};

struct DualAxisCase
{
	void		Setup(Script &s, Body &b1, Body &b2)
	{
		mN1 = s.Dir();
		mN2 = mN1.GetNormalizedPerpendicular();
		Vec3 r1 = s.Special(2);
		Vec3 r2 = s.Special(2);
		mPart.CalculateConstraintProperties(b1, sRotation(b1), r1, b2, sRotation(b2), r2, mN1, mN2);
		if (s(5) == 0)
		{
			Vector<2> lambda;
			lambda[0] = s.Lambda();
			lambda[1] = s.Lambda();
			mPart.SetTotalLambda(lambda);
		}
	}
	void		Warm(Body &b1, Body &b2, float inRatio)	{ mPart.WarmStart(b1, b2, mN1, mN2, inRatio); }
	bool		Solve(Script &, Body &b1, Body &b2)		{ return mPart.SolveVelocityConstraint(b1, b2, mN1, mN2); }
	bool		Position(Script &s, Body &b1, Body &b2)	{ Vec3 u = s.Special(0.1f); return mPart.SolvePositionConstraint(b1, b2, u, mN1, mN2, 0.2f); }
	bool		IsActive() const						{ return mPart.IsActive(); }

	DualAxisConstraintPart mPart;
	Vec3		mN1, mN2;
};

struct HingeRotationCase
{
	void		Setup(Script &s, Body &b1, Body &b2)
	{
		Vec3 a1 = s.Dir();
		Vec3 a2 = a1;
		switch (s(5))
		{
		case 0:		break;
		case 1:		a2 = a1 * -1.0f; break;
		case 2:		a2 = (a1 * -1.0f + s.V(0.0005f)).Normalized(); break;
		case 3:		a2 = (a1 + s.V(0.1f)).Normalized(); break;
		default:	a2 = s.Dir(); break;
		}
		mPart.CalculateConstraintProperties(b1, sRotation(b1), a1, b2, sRotation(b2), a2);
	}
	void		Warm(Body &b1, Body &b2, float inRatio)	{ mPart.WarmStart(b1, b2, inRatio); }
	bool		Solve(Script &, Body &b1, Body &b2)		{ return mPart.SolveVelocityConstraint(b1, b2); }
	bool		Position(Script &, Body &b1, Body &b2)	{ return mPart.SolvePositionConstraint(b1, b2, 0.2f); }
	bool		IsActive() const						{ return false; } // Does not exist

	HingeRotationConstraintPart mPart;
};

struct Layers final : BroadPhaseLayerInterface
{
	uint		GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override			{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

Body *sCreate(Script &s, BodyInterface &inInterface, float inOffset, EMotionType inType)
{
	Vec3 half_extent = Vec3::sReplicate(1) + s.V(0.5f);
	Vec3 position = Vec3::sReplicate(inOffset) + s.Special(2);
	Quat rotation = s.Rot();
	BodyCreationSettings b(new BoxShape(half_extent), RVec3(position), rotation, inType, 0);
	if (s(3) == 0)
		b.mAllowedDOFs = EAllowedDOFs(1 + s(63));
	b.mLinearVelocity = s.Special(3);
	b.mAngularVelocity = s.Special(3);
	return inInterface.CreateBody(b);
}

/// Two steps with one part. Writes a hash of all values and the last impulse, but nothing when a value is not finite: a
/// matrix that is almost singular can give that. C++ and Rust then give NaN in the same places, but debug builds assert
/// that a velocity is not NaN, and the sign of a NaN can differ.
template <class T>
bool sCase(Script s, BodyInterface &inInterface, EMotionType inType1, EMotionType inType2, Out &o)
{
	float offset = s(2) == 0? 0.0f : 1000.0f;
	Body &b1 = *sCreate(s, inInterface, offset, inType1);
	Body &b2 = *sCreate(s, inInterface, offset, inType2);
	Out log;
	auto velocities = [&] { log(b1.GetLinearVelocity(), b1.GetAngularVelocity(), b2.GetLinearVelocity(), b2.GetAngularVelocity()); };
	T c;
	auto save = [&] {
		StateRecorderImpl recorder;
		c.mPart.SaveState(recorder);
		std::string data = recorder.GetData();
		std::vector<float> lambda(data.size() / sizeof(float));
		memcpy(lambda.data(), data.data(), data.size());
		return lambda;
	};
	if (s(3) == 0)
	{
		StateRecorderImpl recorder;
		for (size_t l = 0, size = save().size(); l < size; ++l)
			recorder.Write(s.Lambda());
		c.mPart.RestoreState(recorder);
	}
	bool finite = true;
	for (int step = 0; step < 2; ++step)
	{
		c.Setup(s, b1, b2);
		log(c.IsActive());
		uint32 ratio = s(4);
		c.Warm(b1, b2, ratio == 0? 0.0f : ratio == 1? 0.5f : 1.0f);
		velocities();
		for (int k = 0; k < 3; ++k)
		{
			bool applied = c.Solve(s, b1, b2);
			log(applied);
			velocities();
		}
		for (float l : save())
			log(l);
		for (int k = 0; k < 2; ++k)
		{
			bool applied = c.Position(s, b1, b2);
			log(applied, b1.GetCenterOfMassPosition(), b1.GetRotation(), b2.GetCenterOfMassPosition(), b2.GetRotation());
			c.Setup(s, b1, b2);
		}
		for (const Body *b : { &b1, &b2 })
			finite &= isfinite(b->GetLinearVelocity().LengthSq() + b->GetAngularVelocity().LengthSq() + Vec3(b->GetCenterOfMassPosition()).LengthSq() + b->GetRotation().LengthSq());
	}
	if (finite)
	{
		o(uint32(log.mWords.size()), HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
		for (float l : save())
			o(l);
	}
	inInterface.DestroyBody(b1.GetID());
	inInterface.DestroyBody(b2.GetID());
	return finite;
}

/// Each pair of motion types 4 times
template <class T>
void sPart(In &i, Out &o)
{
	constexpr EMotionType S = EMotionType::Static, K = EMotionType::Kinematic, D = EMotionType::Dynamic;
	static constexpr EMotionType cPairs[][2] = { { D, D }, { D, K }, { D, S }, { K, D }, { S, D } };

	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter object_pairs;
	PhysicsSystem system;
	system.Init(2, 0, 1, 1, layers, object_vs_broad_phase, object_pairs);
	for (int n = 0; n < 20; ++n)
		while (!sCase<T>(Script { i.Bits() }, system.GetBodyInterface(), cPairs[n % 5][0], cPairs[n % 5][1], o))
			i.mWords.pop_back();
}

Register sRegister("phys.constraint_parts", {
	{ "spring", [](In &i, Out &o) {
		Script s { i.Bits() };
		for (int n = 0; n < 4; ++n)
		{
			Spring p(s);
			float inv_effective_mass = s(8) == 0? FLT_MIN : s.F(0.01f, 5);
			float frequency = max(p.mSettings.mFrequency, 0.0f) + 0.5f;
			SpringPart part;
			auto log = [&](float inEffectiveMass) { o(inEffectiveMass, part.IsActive(), part.GetBias(0), part.GetBias(3)); };
			float m = 0;
			log(m);
			part.CalculateSpringPropertiesWithFrequencyAndDamping(p.mDeltaTime, inv_effective_mass, p.mBias, p.mC, frequency, p.mSettings.mDamping, m);
			log(m);
			part.CalculateSpringPropertiesWithStiffnessAndDamping(p.mDeltaTime, inv_effective_mass, p.mBias, p.mC, frequency, p.mSettings.mDamping, m);
			log(m);
			part.CalculateSpringPropertiesWithMassNormalizedStiffnessAndDamping(p.mDeltaTime, inv_effective_mass, p.mBias, p.mC, frequency, p.mSettings.mDamping, m);
			log(m);
			if (p.mSettings.HasStiffnessOrDamping())
				part.CalculateSpringPropertiesWithSettings(p.mDeltaTime, inv_effective_mass, p.mBias, p.mC, p.mSettings, m);
			log(m);
			part.CalculateSpringPropertiesWithBias(p.mBias);
			log(m);
		}
	} },
	{ "axis", sPart<AxisCase> },
	{ "angle", sPart<AngleCase> },
	{ "point", sPart<PointCase> },
	{ "rotation_euler", sPart<RotationEulerCase> },
	{ "dual_axis", sPart<DualAxisCase> },
	{ "hinge_rotation", sPart<HingeRotationCase> },
	{ "inv_initial_orientation", [](In &i, Out &o) {
		Script s { i.Bits() };
		for (int n = 0; n < 8; ++n)
		{
			Vec3 x1 = s.Dir(), y1 = x1.GetNormalizedPerpendicular();
			Vec3 x2 = s(2) == 0? x1 : s.Dir(), y2 = x2.GetNormalizedPerpendicular();
			if (s(2) == 0)
				y2 = y2 * -1.0f;
			o(RotationEulerConstraintPart::sGetInvInitialOrientationXY(x1, y1, x2, y2), RotationEulerConstraintPart::sGetInvInitialOrientationXZ(x1, y1, x2, y2));
		}
	} },
});

} // namespace
