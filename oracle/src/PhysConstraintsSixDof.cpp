// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "ConstraintCase.h"
#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>

// The input is only the seed: Rust draws the same numbers from std::mt19937. A case makes a constraint between two bodies,
// changes it with its setters and calls what the solver calls. A third of the cases are exact: bodies and limits at -1, 0
// and 1 and angles of quarter turns, so that the values are exactly at the limits.
namespace {

using EAxis = SixDOFConstraint::EAxis;
using Settings = SixDOFConstraintSettings;

enum EAxisState { Free, Limited, Fixed };

void sLimits(In &r, int inAxis, int inState, float &outMin, float &outMax)
{
	bool rotation = inAxis >= EAxis::RotationX;
	int kind = r.Int(0, 5);
	float a = r.Range(0.05f, 1), b = r.Range(0.05f, 1);
	if (r.Int(0, 1) == 0)
		a = b = rotation? 0.5f * JPH_PI : 1.0f;
	float free = rotation && kind >= 3? JPH_PI : FLT_MAX;
	const float limits[3][6][2] = {
		{ { -free, free }, { -free, free }, { -free, free }, { -free, free }, { -free, free }, { -free, free } },
		{ { -a, b }, { -FLT_MAX, b }, { -a, FLT_MAX }, { 0.5f * a, a }, { 0, b }, { -a, 0 } },
		{ { FLT_MAX, -FLT_MAX }, { 0, 0 }, { a, a }, { b, -a }, { -a, -a }, { 1, 0 } } };
	outMin = limits[inState][kind][0];
	outMax = limits[inState][kind][1];
}

SpringSettings sSpring(In &r)
{
	SpringSettings s;
	s.mMode = ESpringMode(r.Int(0, 2));
	float scale = s.mMode == ESpringMode::FrequencyAndDamping? 1.0f : 100.0f;
	s.mFrequency = r.Int(0, 2) == 0? 0.0f : scale * r.Range(0.5f, 10);
	s.mDamping = r.Int(0, 2) == 0? 0.0f : scale * r.Range(0.1f, 2);
	return s;
}

void sMotor(In &r, MotorSettings &o)
{
	o.mSpringSettings = sSpring(r);
	if (r.Int(0, 1) == 0)
	{
		o.mMinForceLimit = r.Range(-1000, 0);
		o.mMaxForceLimit = r.Range(0, 1000);
		o.mMinTorqueLimit = r.Range(-1000, 0);
		o.mMaxTorqueLimit = r.Range(0, 1000);
	}
}

Vec3 sGrid(In &r)
{
	float x = float(r.Int(-1, 1)), y = float(r.Int(-1, 1)), z = float(r.Int(-1, 1));
	return Vec3(x, y, z);
}

void sAxes(In &r, bool inExact, Vec3 &outX, Vec3 &outY)
{
	static const Vec3 cAxes[][2] = {
		{ Vec3(1, 0, 0), Vec3(0, 1, 0) }, { Vec3(1, 0, 0), Vec3(0, -1, 0) }, { Vec3(-1, 0, 0), Vec3(0, 1, 0) },
		{ Vec3(-1, 0, 0), Vec3(0, -1, 0) }, { Vec3(0, 1, 0), Vec3(1, 0, 0) }, { Vec3(1, 0, 0), Vec3(0, 0, 1) } };
	int k = r.Int(0, 5);
	outX = cAxes[k][0];
	outY = cAxes[k][1];
	if (!inExact)
	{
		Quat q = r.Rot();
		outX = q.RotateAxisX();
		outY = q.RotateAxisY();
	}
}

struct Layers final : BroadPhaseLayerInterface
{
	uint			GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer	GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *	GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

Body *sBody(In &r, BodyInterface &inInterface, bool inExact, EMotionType inType)
{
	Vec3 half_extent = r.V3(0.5f, 1.5f), position = sGrid(r);
	Quat rotation = Quat::sIdentity();
	if (inExact)
		half_extent = Vec3::sOne();
	else
	{
		position += r.V3(-0.5f, 0.5f);
		rotation = r.Rot();
	}
	RefConst<Shape> shape = new BoxShape(half_extent);
	if (r.Int(0, 1) == 0)
		shape = new OffsetCenterOfMassShape(shape, inExact? sGrid(r) : r.V3(-0.5f, 0.5f));
	BodyCreationSettings b(shape, RVec3(position), rotation, inType, 0);
	const int cDOFs[] = { 63, 63, 63, 0b111000, 0b000111, r.Int(1, 63) };
	b.mAllowedDOFs = EAllowedDOFs(cDOFs[r.Int(0, 5)]);
	b.mLinearVelocity = inExact? sGrid(r) : r.V3(-3, 3);
	b.mAngularVelocity = inExact? sGrid(r) : r.V3(-3, 3);
	return inInterface.CreateBody(b);
}

/// The memory of the constraint is 0, as in Rust, because C++ can read a member that it did not write: a motor of a
/// translation axis gets its setup while body 1 is kinematic (AxisConstraintPart does not write mInvI1_R1PlusUxAxis then),
/// body 1 becomes dynamic and all translation axes become fixed. The motor has no new setup, but the warm start uses it.
Ref<SixDOFConstraint> sCreate(const Settings &inSettings, Body &inBody1, Body &inBody2)
{
	static AllocateFunction allocate;
	allocate = Allocate;
	Allocate = [](size_t inSize) { return memset(allocate(inSize), 0, inSize); };
	Ref<SixDOFConstraint> c = static_cast<SixDOFConstraint *>(inSettings.Create(inBody1, inBody2));
	Allocate = allocate;
	return c;
}

uint64 sHash(const std::string &inBytes)										{ return HashBytes(inBytes.data(), uint(inBytes.size())); }

void sResult(const SixDOFConstraint &c, Out &o)
{
	o(c.GetTranslationLimitsMin(), c.GetTranslationLimitsMax(), c.GetRotationLimitsMin(), c.GetRotationLimitsMax());
	for (int a = 0; a < 6; ++a)
		o(c.IsFixedAxis(EAxis(a)), c.IsFreeAxis(EAxis(a)));
	o(c.GetRotationInConstraintSpace(), c.GetTargetVelocityCS(), c.GetTargetAngularVelocityCS(), c.GetTargetPositionCS(), c.GetTargetOrientationCS());
	o(c.GetTotalLambdaPosition(), c.GetTotalLambdaRotation(), c.GetTotalLambdaMotorTranslation(), c.GetTotalLambdaMotorRotation());
	StateRecorderImpl state;
	c.SaveState(state);
	o(sHash(sCanonicalState(state.GetData())));
}

/// One of the setters
void sChange(In &r, SixDOFConstraint &c)
{
	switch (r.Int(0, 9))
	{
	case 0:
	case 1:
		{
			bool rotation = r.Int(0, 1) != 0;
			float min[3], max[3];
			for (int k = 0; k < 3; ++k)
			{
				int state = r.Int(0, 2);
				sLimits(r, rotation? k + 3 : k, state, min[k], max[k]);
			}
			Vec3 min3(min[0], min[1], min[2]), max3(max[0], max[1], max[2]);
			if (rotation)
				c.SetRotationLimits(min3, max3);
			else
				c.SetTranslationLimits(min3, max3);
			break;
		}

	case 2:
		{
			EAxis axis = EAxis(r.Int(0, 2));
			c.SetLimitsSpringSettings(axis, sSpring(r));
			break;
		}

	case 3:
	case 4:
		{
			EAxis axis = EAxis(r.Int(0, 5));
			c.SetMaxFriction(axis, r.Int(0, 1) == 0? 0.0f : r.Range(0, 200));
			break;
		}

	case 5:
		{
			EAxis axis = EAxis(r.Int(0, 5));
			sMotor(r, c.GetMotorSettings(axis));
			break;
		}

	case 6:
		c.SetTargetOrientationBS(r.Rot());
		break;

	case 7:
		c.ResetWarmStart();
		break;

	default:
		{
			EAxis axis = EAxis(r.Int(0, 5));
			c.SetMotorState(axis, EMotorState(r.Int(0, 3)));
			break;
		}
	}
}

void sCase(In &r, Out &o, BodyInterface &inInterface, int inCombination)
{
	constexpr EMotionType S = EMotionType::Static, K = EMotionType::Kinematic, D = EMotionType::Dynamic;
	static constexpr EMotionType cPairs[][2] = { { D, D }, { D, D }, { D, K }, { D, S }, { K, D }, { S, D }, { S, D }, { D, S } };

	bool exact = r.Int(0, 2) == 0;
	int pair = r.Int(0, 7);
	Body &b1 = pair == 6? Body::sFixedToWorld : *sBody(r, inInterface, exact, cPairs[pair][0]);
	Body &b2 = pair == 7? Body::sFixedToWorld : *sBody(r, inInterface, exact, cPairs[pair][1]);

	Settings s;
	s.mSpace = EConstraintSpace(r.Int(0, 1));
	s.mPosition1 = RVec3(exact? sGrid(r) : r.V3(-1, 1));
	s.mPosition2 = r.Int(0, 1) == 0? s.mPosition1 : RVec3(exact? sGrid(r) : r.V3(-1, 1));
	sAxes(r, exact, s.mAxisX1, s.mAxisY1);
	sAxes(r, exact, s.mAxisX2, s.mAxisY2);
	switch (r.Int(0, 3))
	{
	case 0:
		s.mAxisX2 = s.mAxisX1;
		s.mAxisY2 = s.mAxisY1;
		break;
	case 1: // Half a turn around an axis of the swing
		s.mAxisX2 = -s.mAxisX1;
		s.mAxisY2 = s.mAxisY1;
		break;
	default:
		break;
	}
	s.mSwingType = ESwingType(r.Int(0, 1));
	// With a swing of exactly half a turn around Y or Z, the pyramid gets atan2(0, 0), which is NaN. SSE changes that to the
	// minimum, NEON keeps it.
	if (s.mAxisX1.Dot(s.mAxisX2) < -0.9999f)
		s.mSwingType = ESwingType::Cone;
	for (int a = 0; a < 6; ++a, inCombination /= 3)
	{
		sLimits(r, a, inCombination % 3, s.mLimitMin[a], s.mLimitMax[a]);
		s.mMaxFriction[a] = r.Int(0, 3) == 0? r.Range(0, 200) : 0.0f;
		sMotor(r, s.mMotorSettings[a]);
	}
	if (r.Int(0, 1) == 0)
		for (SpringSettings &spring : s.mLimitsSpringSettings)
			spring = sSpring(r);

	auto create = [&] { return sCreate(s, b1, b2); };
	Ref<SixDOFConstraint> c = create();
	o(c->GetConstraintToBody1Matrix(), c->GetConstraintToBody2Matrix());
	sResult(*c, o);
	for (int a = 0; a < 6; ++a)
		if (r.Int(0, 2) == 0)
			c->SetMotorState(EAxis(a), EMotorState(r.Int(0, 3)));

	for (int step = 0; step < 4; ++step)
	{
		c->SetTargetVelocityCS(r.V3(-3, 3));
		c->SetTargetAngularVelocityCS(r.V3(-3, 3));
		c->SetTargetPositionCS(exact? sGrid(r) : r.V3(-1, 1));
		if (r.Int(0, 1) == 0)
			c->SetTargetOrientationCS(r.Rot());
		for (int n = r.Int(0, 2); n > 0; --n)
			sChange(r, *c);
		switch (r.Int(0, 5))
		{
		case 0:
			{
				StateRecorderImpl state;
				c->SaveState(state);
				c = create();
				c->RestoreState(state);
				break;
			}

		case 1:
		case 2:
			{
				// The world never changes its shape
				const Body &b = r.Int(0, 1) == 0? b1 : b2;
				Vec3 delta = r.V3(-0.5f, 0.5f);
				if (!b.GetID().IsInvalid())
					c->NotifyShapeChanged(b.GetID(), delta);
				break;
			}

		default:
			break;
		}

		// Body 1 can become kinematic and dynamic again, or get another mass
		if (pair < 2)
			switch (r.Int(0, 5))
			{
			case 0:
				b1.SetMotionType(b1.IsDynamic()? K : D);
				break;

			case 1:
				b1.GetMotionPropertiesUnchecked()->SetInverseMass(0.01f);
				break;

			default:
				break;
			}

		auto velocities = [&](bool inApplied) { o(inApplied, b1.GetLinearVelocity(), b1.GetAngularVelocity(), b2.GetLinearVelocity(), b2.GetAngularVelocity()); };
		float delta_time = 1.0f / float(r.Int(1, 4) * 30);
		c->SetupVelocityConstraint(delta_time);
		c->WarmStartVelocityConstraint(r.Int(0, 1) == 0? 1.0f : r.Range(0, 1));
		velocities(false);
		for (int k = 0; k < 3; ++k)
			velocities(c->SolveVelocityConstraint(delta_time));
		sResult(*c, o);
		for (int k = 0; k < 2; ++k)
		{
			bool applied = c->SolvePositionConstraint(delta_time, 0.2f);
			o(applied, b1.GetCenterOfMassPosition(), b1.GetRotation(), b2.GetCenterOfMassPosition(), b2.GetRotation());
		}
		sResult(*c, o);
		// A matrix that is almost singular can give values that are not finite
		Vec3 sum = b1.GetLinearVelocity() + b1.GetAngularVelocity() + b2.GetLinearVelocity() + b2.GetAngularVelocity() + Vec3(b1.GetPosition() + b2.GetPosition()) + b1.GetRotation().GetXYZ() + b2.GetRotation().GetXYZ();
		if (!isfinite(sum.LengthSq()))
			break;
	}

	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	c->GetConstraintSettings()->SaveBinaryState(wrapper);
	o(sHash(stream.str()));
	c = nullptr;
	for (const Body *b : { &b1, &b2 })
		if (b != &Body::sFixedToWorld)
			inInterface.DestroyBody(b->GetID());
}

Register sRegister("phys.constraints_six_dof", {
	// All combinations of free, limited and fixed axes. One hash for 9 of them.
	{ "solve", [](In &i, Out &o) {
		Layers layers;
		ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
		ObjectLayerPairFilter object_pairs;
		PhysicsSystem system;
		system.Init(2, 0, 1, 1, layers, object_vs_broad_phase, object_pairs);
		In r(i.Bits());
		Out log;
		for (int combination = 0; combination < 729; ++combination)
		{
			sCase(r, log, system.GetBodyInterface(), combination);
			if (combination % 9 == 8)
			{
				o(HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
				log.mWords.clear();
			}
		}
	} },
	// Body 2 becomes static and dynamic again while the motor of a fixed axis runs. In the last step the spring is off, so the
	// motor has no new setup and uses the values from before body 2 was static.
	{ "static_and_back", [](In &i, Out &o) {
		ConstraintCase::World world;
		Body &b1 = world.Add(i.V3(-1, 1), i.V3(-3, 3));
		Body &b2 = world.Add(i.V3(-1, 1), i.V3(-3, 3));
		Settings s;
		for (int a = 0; a < 3; ++a)
			s.MakeFixedAxis(EAxis(a));
		s.mLimitsSpringSettings[0].mFrequency = 2.0f;
		Ref<SixDOFConstraint> c = static_cast<SixDOFConstraint *>(s.Create(b1, b2));
		c->SetMotorState(EAxis::TranslationX, EMotorState::Velocity);
		c->SetTargetVelocityCS(Vec3(1, 0, 0));
		for (int step = 0; step < 3; ++step)
		{
			b2.SetMotionType(step == 1? EMotionType::Static : EMotionType::Dynamic);
			if (step == 2)
				c->SetLimitsSpringSettings(EAxis::TranslationX, SpringSettings());
			c->SetupVelocityConstraint(1.0f / 60.0f);
			c->WarmStartVelocityConstraint(1.0f);
			for (int k = 0; k < 2; ++k)
				c->SolveVelocityConstraint(1.0f / 60.0f);
			o(b1.GetLinearVelocity(), b1.GetAngularVelocity(), b2.GetLinearVelocity(), b2.GetAngularVelocity());
		}
	} },
});

} // namespace
