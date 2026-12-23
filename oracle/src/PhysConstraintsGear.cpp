// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>
#define private public // For sAngle
#include <Jolt/Physics/Constraints/ConstraintPart/GearConstraintPart.h>
#include <Jolt/Physics/Constraints/ConstraintPart/IndependentAxisConstraintPart.h>
#include <Jolt/Physics/Constraints/ConstraintPart/RackAndPinionConstraintPart.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/RackAndPinionConstraint.h>
#undef private

namespace {

constexpr EMotionType S = EMotionType::Static, K = EMotionType::Kinematic, D = EMotionType::Dynamic;

/// The golden file holds only the seed of a case. Each draw is a statement or stands in a braced list, so that the order is
/// defined.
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
		switch ((*this)(6))
		{
		case 0:		return Vec3::sZero();
		case 1:		return Vec3::sReplicate(-0.0f);
		case 2:		return Vec3(v.GetX(), 0.0f, -0.0f);
		default:	return v;
		}
	}

	/// Below 0, 0, above 1 and very large. The square of the last ones is infinite, and that gives an effective mass of 0.
	float		Ratio()
	{
		static constexpr float cRatios[] = { 0.0f, -0.0f, 1.0f, -1.0f, 1.0e-3f, 40.0f, -40.0f, 1.0e4f, 1.0e10f, -1.0e25f, 1.0e25f };
		uint32 kind = (*this)(22);
		float v = F(-4, 4);
		return kind < 11? cRatios[kind] : v;
	}

	float		Lambda()							{ uint32 kind = (*this)(5); float v = F(-5, 5); return kind == 0? 0.0f : kind == 1? -0.0f : v; }

	uint32		mSeed;
};

struct Layers final : BroadPhaseLayerInterface
{
	uint		GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override			{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

/// The most that a position step with this error can rotate a body
float sAngle(const GearConstraintPart &inPart, float inError)				{ return inPart.mEffectiveMass * inError * max(inPart.mInvI1_A.Length(), inPart.mRatio_InvI2_B.Length()); }
float sAngle(const RackAndPinionConstraintPart &inPart, float inError)		{ return inPart.mEffectiveMass * inError * inPart.mInvI1_A.Length(); }
float sAngle(const IndependentAxisConstraintPart &inPart, float inError)	{ return inPart.mEffectiveMass * inError * max(inPart.mInvI1_R1xN1.Length(), inPart.mInvI2_RatioR2xN2.Length()); }
float sAngle(const GearConstraint &inConstraint)							{ return sAngle(inConstraint.mGearConstraintPart, 2.0f * JPH_PI); }
float sAngle(const RackAndPinionConstraint &inConstraint)					{ return sAngle(inConstraint.mRackAndPinionConstraintPart, 2.0f * JPH_PI); }
/// The part asserts that the normals have length 1, but a length of infinity gives a normal of 0
float sAngle(const PulleyConstraint &inConstraint)
{
	if (!inConstraint.mWorldSpaceNormal1.IsNormalized(1.0e-4f) || !inConstraint.mWorldSpaceNormal2.IsNormalized(1.0e-4f))
		return FLT_MAX;
	return sAngle(inConstraint.mIndependentAxisConstraintPart, abs(inConstraint.GetCurrentLength()) + inConstraint.mMaxLength);
}

/// The bodies of a case and what is hashed
struct Case
{
				Case()														{ mSystem.Init(4, 0, 1, 1, mLayers, mObjectVsBroadPhase, mObjectPairs); }

	void		Start(uint32 inSeed)
	{
		for (Body *b : mBodies)
			if (b != &Body::sFixedToWorld)
				mSystem.GetBodyInterface().DestroyBody(b->GetID());
		mBodies.clear();
		s = { inSeed };
		mLog.mWords.clear();
		mValid = true;
		mChanged = -1;
		mPlain = s(8) == 0;
		mOffset = s(3) == 0? 1000.0f : 0.0f;
	}

	/// One in eight cases has only bodies that are not rotated: then an angle is exactly 0
	Body &		Add(EMotionType inType)
	{
		RefConst<Shape> shape = new BoxShape(Vec3::sReplicate(1) + s.V(0.5f));
		Vec3 offset = s.V(0.5f);
		if (s(2) == 0)
			shape = new OffsetCenterOfMassShape(shape, offset);
		Vec3 position = Vec3::sReplicate(mOffset) + s.Special(2);
		Quat rotation = s.Rot();
		BodyCreationSettings b(shape, RVec3(position), mPlain? Quat::sIdentity() : rotation, inType, 0);
		uint32 dofs = s(6);
		if (dofs == 0)
			b.mAllowedDOFs = EAllowedDOFs(1 + s(63));
		else if (dofs == 1)
			b.mAllowedDOFs = EAllowedDOFs(56); // Only rotates: the inverse mass is 0
		b.mLinearVelocity = s.Special(3);
		b.mAngularVelocity = s.Special(3);
		mBodies.push_back(mSystem.GetBodyInterface().CreateBody(b));
		return *mBodies.back();
	}

	/// The frame of a hinge or slider
	Body &		AddFrame()
	{
		uint32 kind = s(4);
		if (kind != 0)
			return Add(kind == 1? S : kind == 2? K : D);
		mBodies.push_back(&Body::sFixedToWorld);
		return Body::sFixedToWorld;
	}

	void		Velocities(bool inApplied)
	{
		mLog(inApplied);
		for (const Body *b : mBodies)
			mLog(b->GetLinearVelocity(), b->GetAngularVelocity());
	}

	void		Poses(bool inApplied)
	{
		mLog(inApplied);
		for (const Body *b : mBodies)
		{
			mLog(b->GetCenterOfMassPosition(), b->GetRotation());
			mValid &= isfinite(b->GetLinearVelocity().LengthSq() + b->GetAngularVelocity().LengthSq() + Vec3(b->GetCenterOfMassPosition()).LengthSq() + b->GetRotation().LengthSq());
		}
	}

	void		Bytes(const std::string &inBytes)							{ mLog(uint32(inBytes.size()), HashBytes(inBytes.data(), uint(inBytes.size()))); }

	/// Setup, warm start, velocities and positions of a constraint
	template <class T>
	void		Step(T &ioConstraint)
	{
		uint32 ratio = s(4);
		ioConstraint.SetupVelocityConstraint(1.0f / 60.0f);
		ioConstraint.WarmStartVelocityConstraint(ratio == 0? 0.5f : 1.0f);
		Velocities(false);
		for (int k = 0; k < 3; ++k)
		{
			bool applied = ioConstraint.SolveVelocityConstraint(1.0f / 60.0f);
			Velocities(applied);
		}
		for (int k = 0; k < 2; ++k)
		{
			bool applied = ioConstraint.SolvePositionConstraint(1.0f / 60.0f, 0.2f);
			mValid &= cAngle(sAngle(ioConstraint));
			Poses(applied);
		}
		StateRecorderImpl state;
		ioConstraint.SaveState(state);
		Bytes(sCanonicalState(state.GetData()));
	}

	void		End(const TwoBodyConstraint &inConstraint)
	{
		mLog(inConstraint.GetConstraintToBody1Matrix(), inConstraint.GetConstraintToBody2Matrix());
		std::ostringstream stream;
		StreamOutWrapper wrapper(stream);
		inConstraint.GetConstraintSettings()->SaveBinaryState(wrapper);
		Bytes(stream.str());
	}

	template <class T>
	void		Base(T &ioSettings)
	{
		ioSettings.mSpace = EConstraintSpace(s(2));
		ioSettings.mConstraintPriority = s(1000);
		ioSettings.mEnabled = s(2) != 0;
	}

	Script		s { 0 };
	bool		mPlain, mValid;
	int			mChanged; ///< The body that sPart changes, or -1
	float		mOffset;
	Out			mLog;
	std::vector<Body *> mBodies;
	Layers		mLayers;
	ObjectVsBroadPhaseLayerFilter mObjectVsBroadPhase;
	ObjectLayerPairFilter mObjectPairs;
	PhysicsSystem mSystem;
};

/// Writes a hash and the impulse of n cases. A case that cannot be compared (mValid) is drawn again: debug builds of Rust
/// assert that a velocity is not NaN, and the sine of a very large angle on NEON differs from SSE4.1.
void sRun(In &i, Out &o, int inCount, const std::function<float(Case &, int)> &inF)
{
	Case c;
	for (int n = 0; n < inCount; ++n)
		for (;;)
		{
			c.Start(i.Bits());
			float lambda = inF(c, n);
			if (c.mValid && isfinite(lambda))
			{
				o(uint32(c.mLog.mWords.size()), HashBytes(c.mLog.mWords.data(), uint(c.mLog.mWords.size() * sizeof(uint32))), lambda);
				break;
			}
			i.mWords.pop_back();
		}
	c.Start(0);
}

/// Body mChanged is static for a while, and the part is then used without a new setup: it still has the values from before.
/// Only the independent axis part can have a setup with a static body.
template <class F1, class F3>
void sChangeBody(Case &c, bool inStaticSetup, F1 inSetup, F3 inSolve)
{
	Body &body = *c.mBodies[c.mChanged];
	body.SetMotionType(S);
	if (inStaticSetup)
	{
		inSetup();
		bool applied = inSolve();
		c.Velocities(applied);
	}
	body.SetMotionType(D);
	Vec3 v = c.s.V(3), w = c.s.V(3);
	body.SetLinearVelocity(v);
	body.SetAngularVelocity(w);
	body.GetMotionProperties()->SetInverseMass(0.01f);
}

/// Two steps of a part. The functions calculate, warm start, and solve velocities and positions.
template <class P, class F1, class F2, class F3, class F4>
float sPart(Case &c, P &ioPart, F1 inSetup, F2 inWarm, F3 inSolve, F4 inPosition)
{
	Script &s = c.s;
	if (s(3) == 0)
	{
		StateRecorderImpl recorder;
		recorder.Write(s.Lambda());
		ioPart.RestoreState(recorder);
	}
	for (int step = 0; step < 2; ++step)
	{
		if (step == 1 && c.mChanged >= 0)
			sChangeBody(c, std::is_same_v<P, IndependentAxisConstraintPart>, inSetup, inSolve);
		else
			inSetup();
		c.mLog(ioPart.IsActive(), ioPart.GetTotalLambda());
		inWarm(s(3) == 0? 0.5f : 1.0f);
		c.Velocities(false);
		for (int k = 0; k < 3; ++k)
		{
			bool applied = inSolve();
			c.Velocities(applied);
		}
		c.mLog(ioPart.GetTotalLambda());
		for (int k = 0; k < 2; ++k)
		{
			float error = s(4) == 0? 0.0f : s.F(-0.3f, 0.3f);
			c.mValid &= cAngle(sAngle(ioPart, error));
			bool applied = inPosition(error);
			c.Poses(applied);
			inSetup();
		}
	}
	return ioPart.GetTotalLambda();
}

template <class P>
float sGearPart(Case &c, int)
{
	Body &b1 = c.Add(D), &b2 = c.Add(D);
	Vec3 a1 = c.s.Dir(), a2 = c.s.Dir();
	float ratio = c.s.Ratio();
	P part = P();
	return sPart(c, part,
		[&] { part.CalculateConstraintProperties(b1, a1, b2, a2, ratio); },
		[&](float inRatio) { part.WarmStart(b1, b2, inRatio); },
		[&] { return part.SolveVelocityConstraint(b1, a1, b2, a2, ratio); },
		[&](float inC) { return part.SolvePositionConstraint(b1, b2, inC, 0.2f); });
}

float sIndependentAxisPart(Case &c, EMotionType inType1, EMotionType inType2)
{
	Script &s = c.s;
	Body &b1 = c.Add(inType1), &b2 = c.Add(inType2);
	Vec3 n1 = s.Dir(), n2 = s.Dir();
	Vec3 r1 = s.Special(2), r2 = s.Special(2);
	float ratio = s.Ratio();
	uint32 kind = s(4);
	float limit = s.F(0, 5);
	float min_lambda = kind == 0? 0.0f : kind == 1? -limit : -FLT_MAX;
	float max_lambda = kind == 2? 0.0f : kind == 1? limit : FLT_MAX;
	IndependentAxisConstraintPart part = IndependentAxisConstraintPart(); // Sets the memory to 0, see sPulley
	float setup = 0; // Each setup has other points, so that an old value is seen
	return sPart(c, part,
		[&] { setup += 1; part.CalculateConstraintProperties(b1, b2, setup * r1, n1, setup * r2, n2, ratio); },
		[&](float inRatio) { part.WarmStart(b1, b2, n1, n2, ratio, inRatio); },
		[&] { return part.SolveVelocityConstraint(b1, b2, n1, n2, ratio, min_lambda, max_lambda); },
		[&](float inC) { return part.SolvePositionConstraint(b1, b2, n1, n2, ratio, inC, 0.2f); });
}

/// A hinge or slider between a frame and a body, in one of both orders, with any angle at the start
template <class T, class Settings>
Ref<T> sReference(Case &c, Vec3 Settings::*inAxis1, Vec3 Settings::*inAxis2, Vec3 inAxis, Body &inBody)
{
	Script &s = c.s;
	Body &frame = c.AddFrame();
	Settings settings;
	settings.mPoint1 = RVec3(Vec3::sReplicate(c.mOffset) + s.Special(2));
	settings.mPoint2 = RVec3(Vec3::sReplicate(c.mOffset) + s.Special(2));
	settings.*inAxis1 = settings.*inAxis2 = inAxis;
	settings.mNormalAxis1 = settings.mNormalAxis2 = inAxis.GetNormalizedPerpendicular();
	float angle = s.F(-3, 3);
	if (!c.mPlain)
		settings.mNormalAxis2 = Quat::sRotation(inAxis, angle) * settings.mNormalAxis1;
	bool swap = s(3) == 0;
	return static_cast<T *>(swap? settings.Create(inBody, frame) : settings.Create(frame, inBody));
}

/// Three steps of a gear or a rack and pinion, which has a slider at body 2
template <class T, class Settings, class R2, class R2Settings>
float sGear(Case &c, Vec3 Settings::*inAxis1, Vec3 Settings::*inAxis2, Vec3 R2Settings::*inReferenceAxis1, Vec3 R2Settings::*inReferenceAxis2)
{
	Script &s = c.s;
	Body &b1 = c.Add(D), &b2 = c.Add(D);
	Settings settings;
	c.Base(settings);
	Vec3 a1 = s.Dir(), a2 = s.Dir();
	settings.*inAxis1 = a1;
	settings.*inAxis2 = a2;
	settings.mRatio = s.Ratio();
	Ref<HingeConstraint> r1 = sReference<HingeConstraint, HingeConstraintSettings>(c, &HingeConstraintSettings::mHingeAxis1, &HingeConstraintSettings::mHingeAxis2, a1, b1);
	Ref<R2> r2 = sReference<R2, R2Settings>(c, inReferenceAxis1, inReferenceAxis2, a2, b2);
	uint32 references = s(8);
	auto create = [&] {
		Ref<T> constraint = static_cast<T *>(settings.Create(b1, b2));
		if (references != 0)
			constraint->SetConstraints(references == 1? nullptr : r1.GetPtr(), references == 2? nullptr : r2.GetPtr());
		return constraint;
	};
	Ref<T> constraint = create();
	for (int step = 0; step < 3; ++step)
	{
		switch (s(6))
		{
		case 0:
			constraint->ResetWarmStart();
			break;

		case 1:
			{
				constraint = create();
				StateRecorderImpl state;
				state.Write(s(2) != 0);
				state.Write(s.Lambda());
				constraint->RestoreState(state);
				break;
			}

		case 2:
			{
				// Only the slider uses it here, the axes and the hinge do not have a position
				const Body *b = c.mBodies[s(4)];
				Vec3 delta = s.V(0.5f);
				if (b != &Body::sFixedToWorld)
				{
					constraint->NotifyShapeChanged(b->GetID(), delta);
					r1->NotifyShapeChanged(b->GetID(), delta);
					r2->NotifyShapeChanged(b->GetID(), delta);
				}
				break;
			}

		case 3:
			constraint->SetConstraints(nullptr, nullptr);
			break;
		}
		c.Step(*constraint);
	}
	c.End(*constraint);
	return constraint->GetTotalLambda();
}

/// Three steps of a pulley. C++ reads members that it never writes when a body is static (mR1xN1 of the part), times 0. They are
/// the memory of the constraint, so clear that.
float sPulley(Case &c, EMotionType inType1, EMotionType inType2, bool inWorld1, bool inWorld2)
{
	Script &s = c.s;
	Body *bodies[2];
	for (int k = 0; k < 2; ++k)
		if (k == 0? inWorld1 : inWorld2)
			c.mBodies.push_back(bodies[k] = &Body::sFixedToWorld);
		else
			bodies[k] = &c.Add(k == 0? inType1 : inType2);

	PulleyConstraintSettings settings;
	c.Base(settings);
	RVec3 points[2], fixed[2];
	for (int k = 0; k < 2; ++k)
	{
		Vec3 point = s.Special(1.5f);
		Vec3 to_fixed = s.V(4);
		uint32 kind = s(4);
		bool local = settings.mSpace == EConstraintSpace::LocalToBodyCOM;
		points[k] = local? RVec3(point) : bodies[k]->GetCenterOfMassPosition() + point;
		RVec3 world = local? bodies[k]->GetCenterOfMassTransform() * points[k] : points[k];
		fixed[k] = kind == 0? world : world + to_fixed; // A length of 0
	}
	settings.mBodyPoint1 = points[0];
	settings.mBodyPoint2 = points[1];
	settings.mFixedPoint1 = fixed[0];
	settings.mFixedPoint2 = fixed[1];
	settings.mRatio = s.Ratio();
	uint32 length = s(6);
	float a = s.F(0, 4), b = s.F(0, 4);
	settings.mMinLength = length < 2? 0.0f : length < 4? -1.0f : min(a, b);
	settings.mMaxLength = length % 2 == 0? -1.0f : max(a, b);

	auto create = [&] {
		void *block = PulleyConstraint::operator new(sizeof(PulleyConstraint), std::align_val_t(alignof(PulleyConstraint)));
		memset(block, 0, sizeof(PulleyConstraint));
		return Ref<PulleyConstraint>(new (block) PulleyConstraint(*bodies[0], *bodies[1], settings));
	};
	Ref<PulleyConstraint> constraint = create();
	auto result = [&] {
		c.mLog(constraint->GetCurrentLength(), constraint->GetMinLength(), constraint->GetMaxLength(), constraint->GetTotalLambdaPosition());
	};
	result();
	for (int step = 0; step < 3; ++step)
	{
		switch (s(7))
		{
		case 0:
			constraint->ResetWarmStart();
			break;

		case 1:
			{
				constraint = create();
				StateRecorderImpl state;
				state.Write(s(2) != 0);
				state.Write(s.Lambda());
				state.Write(s.Dir());
				state.Write(s.Dir());
				constraint->RestoreState(state);
				break;
			}

		case 2:
			{
				uint32 k = s(2);
				Vec3 delta = s.V(0.5f);
				if (bodies[k] != &Body::sFixedToWorld)
					constraint->NotifyShapeChanged(bodies[k]->GetID(), delta);
				break;
			}

		case 3:
		case 4:
			{
				// Often the minimum, the maximum or both are the current length
				float current = max(constraint->GetCurrentLength(), 0.0f);
				uint32 kind = s(5);
				float d = s.F(0, 1);
				float min_length = kind < 2? current : kind == 2? max(current - d, 0.0f) : kind == 3? current + d : 0.0f;
				float max_length = kind == 0 || kind == 2? current : kind == 4? max(current - d, 0.0f) : current + 2.0f * d;
				constraint->SetLength(min_length, max_length);
				break;
			}
		}
		c.Step(*constraint);
		result();
	}
	c.End(*constraint);
	return constraint->GetTotalLambdaPosition();
}

Register sParts("phys.gear_parts", {
	{ "gear", [](In &i, Out &o) { sRun(i, o, 20, sGearPart<GearConstraintPart>); } },
	{ "rack_and_pinion", [](In &i, Out &o) { sRun(i, o, 20, sGearPart<RackAndPinionConstraintPart>); } },
	{ "independent_axis", [](In &i, Out &o) { sRun(i, o, 21, [](Case &c, int n) { return sIndependentAxisPart(c, n % 3 == 2? S : D, n % 3 == 1? S : D); }); } },
	{ "changed_body_gear", [](In &i, Out &o) { sRun(i, o, 4, [](Case &c, int n) { c.mChanged = n % 2; return sGearPart<GearConstraintPart>(c, n); }); } },
	{ "changed_body_rack_and_pinion", [](In &i, Out &o) { sRun(i, o, 4, [](Case &c, int n) { c.mChanged = n % 2; return sGearPart<RackAndPinionConstraintPart>(c, n); }); } },
	{ "changed_body_independent_axis", [](In &i, Out &o) { sRun(i, o, 4, [](Case &c, int n) { c.mChanged = n % 2; return sIndependentAxisPart(c, D, D); }); } },
});

Register sConstraints("phys.constraints_gear", {
	{ "gear", [](In &i, Out &o) { sRun(i, o, 20, [](Case &c, int) {
		return sGear<GearConstraint, GearConstraintSettings, HingeConstraint, HingeConstraintSettings>(c, &GearConstraintSettings::mHingeAxis1, &GearConstraintSettings::mHingeAxis2, &HingeConstraintSettings::mHingeAxis1, &HingeConstraintSettings::mHingeAxis2);
	}); } },
	{ "rack_and_pinion", [](In &i, Out &o) { sRun(i, o, 20, [](Case &c, int) {
		return sGear<RackAndPinionConstraint, RackAndPinionConstraintSettings, SliderConstraint, SliderConstraintSettings>(c, &RackAndPinionConstraintSettings::mHingeAxis, &RackAndPinionConstraintSettings::mSliderAxis, &SliderConstraintSettings::mSliderAxis1, &SliderConstraintSettings::mSliderAxis2);
	}); } },
	{ "pulley", [](In &i, Out &o) { sRun(i, o, 20, [](Case &c, int n) { return sPulley(c, n % 5 == 2? S : D, n % 5 == 1? S : D, n % 5 == 3, n % 5 == 4); }); } },
});

/// Debug builds assert that a body is not kinematic
Register sKinematic("phys.gear_kinematic", {
	{ "independent_axis", [](In &i, Out &o) { sRun(i, o, 4, [](Case &c, int n) { return sIndependentAxisPart(c, n % 2 == 0? K : D, n % 2 == 1? K : D); }); } },
	{ "pulley", [](In &i, Out &o) { sRun(i, o, 4, [](Case &c, int n) { return sPulley(c, n % 2 == 0? K : D, n % 2 == 1? K : D, false, false); }); } },
});

} // namespace
