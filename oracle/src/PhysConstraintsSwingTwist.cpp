// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>

namespace {

enum EAxisState { Limited, Locked, Free };

/// Minimum and maximum of one axis. Cones must be symmetric.
void sLimits(In &i, int inState, bool inSymmetric, float &outMin, float &outMax)
{
	switch (inState)
	{
	case Locked:
		outMax = i.Int(0, 1) == 0? 0.0f : i.Range(0, 0.008f);
		outMin = -outMax;
		break;

	case Free:
		outMax = i.Range(3.135f, 3.1415f);
		outMin = -outMax;
		break;

	default:
		float a = i.Range(0.02f, 3.1f), b = i.Range(-3.1f, 3.1f);
		int kind = inSymmetric? 0 : i.Int(0, 5);
		outMin = kind == 0? -a : kind == 1? 0.0f : kind == 2? a : min(a, b); // Symmetric, from 0, or both equal
		outMax = kind < 3? a : max(a, b);
		break;
	}
}

/// inSwing: one of the 9 pairs of EAxisState
void sSetLimits(In &i, SwingTwistConstraintPart &ioPart, int inSwing)
{
	ESwingType type = ESwingType(i.Int(0, 1));
	int y = inSwing % 3, z = inSwing / 3;
	bool cone = type == ESwingType::Cone && y != Locked && z != Locked;
	float limits[6];
	sLimits(i, i.Int(0, 2), false, limits[0], limits[1]);
	sLimits(i, y, cone, limits[2], limits[3]);
	sLimits(i, z, cone, limits[4], limits[5]);
	for (float l : limits)
		sPush(i.mWords, l);
	ioPart.SetSwingType(type);
	ioPart.SetLimits(limits[0], limits[1], limits[2], limits[3], limits[4], limits[5]);
}

struct Layers final : BroadPhaseLayerInterface
{
	uint		GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override			{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

struct System
{
				System()													{ mSystem.Init(2, 0, 1, 1, mLayers, mObjectVsBroadPhase, mObjectPairs); }

	Body &		Create(In &i, EMotionType inType)
	{
		Vec3 half_extent = i.V3(0.5f, 1.5f), position = i.V3(-2, 2);
		Quat rotation = i.Rot();
		BodyCreationSettings b(new BoxShape(half_extent), RVec3(position), rotation, inType, 0);
		b.mAllowedDOFs = EAllowedDOFs(i.Int(0, 2) == 0? i.Int(1, 63) : i.Int(63, 63));
		b.mLinearVelocity = i.V3(-3, 3);
		b.mAngularVelocity = i.V3(-3, 3);
		return *mSystem.GetBodyInterface().CreateBody(b);
	}

	void		Destroy(const Body &inBody)									{ mSystem.GetBodyInterface().DestroyBody(inBody.GetID()); }

	Layers		mLayers;
	ObjectVsBroadPhaseLayerFilter mObjectVsBroadPhase;
	ObjectLayerPairFilter mObjectPairs;
	PhysicsSystem mSystem;
};

constexpr EMotionType S = EMotionType::Static, K = EMotionType::Kinematic, D = EMotionType::Dynamic;
constexpr EMotionType cPairs[][2] = { { D, D }, { D, K }, { D, S }, { K, D }, { S, D } };

/// Two steps with the part as SwingTwistConstraint does them. Writes the impulses, and a hash of the velocities and poses.
/// Returns false when a value is not finite: a matrix that is almost singular can give that.
bool sPartCase(In &i, Out &o, System &ioSystem, int inSwing)
{
	const EMotionType *types = cPairs[i.Int(0, 4)];
	Body &b1 = ioSystem.Create(i, types[0]);
	Body &b2 = ioSystem.Create(i, types[1]);
	Quat constraint_to_body1 = i.Rot(), constraint_to_body2 = i.Rot();
	if (i.Int(0, 3) == 0) // Half a turn
	{
		Quat turn = Quat(0, i.Range(0.1f, 1), 0.5f, 0).Normalized();
		constraint_to_body2 = b2.GetRotation().Conjugated() * b1.GetRotation() * constraint_to_body1 * turn;
	}
	SwingTwistConstraintPart part;
	sSetLimits(i, part, inSwing);
	StateRecorderImpl recorder;
	recorder.Write(i.V3(-5, 5));
	part.RestoreState(recorder);

	Out log;
	auto rotation = [&] { return (b1.GetRotation() * constraint_to_body1).Conjugated() * (b2.GetRotation() * constraint_to_body2); };
	auto velocities = [&] { log(b1.GetLinearVelocity(), b1.GetAngularVelocity(), b2.GetLinearVelocity(), b2.GetAngularVelocity()); };
	auto lambdas = [&] { o(part.GetTotalSwingYLambda(), part.GetTotalSwingZLambda(), part.GetTotalTwistLambda()); };
	for (int step = 0; step < 2; ++step)
	{
		part.CalculateConstraintProperties(b1, b2, rotation(), b1.GetRotation() * constraint_to_body1);
		o(part.IsActive());
		lambdas();
		part.WarmStart(b1, b2, step == 0? 0.5f : 1.0f);
		velocities();
		for (int k = 0; k < 3; ++k)
		{
			o(part.SolveVelocityConstraint(b1, b2));
			velocities();
		}
		lambdas();
		for (int k = 0; k < 2; ++k)
		{
			o(part.SolvePositionConstraint(b1, b2, rotation(), constraint_to_body1, constraint_to_body2, 0.2f));
			log(b1.GetRotation(), b2.GetRotation());
		}
	}
	part.Deactivate();
	o(part.IsActive());
	o(HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
	bool finite = isfinite(b1.GetAngularVelocity().LengthSq() + b2.GetAngularVelocity().LengthSq() + b1.GetRotation().LengthSq() + b2.GetRotation().LengthSq());
	ioSystem.Destroy(b1);
	ioSystem.Destroy(b2);
	return finite;
}

Register sPart("phys.swing_twist_part", {
	{ "clamp", [](In &i, Out &o) {
		for (int n = 0; n < 18; ++n)
		{
			SwingTwistConstraintPart part;
			sSetLimits(i, part, n % 9);
			// No component is 0 in most cases, because NEON orders -0 before 0 when a limit is 0
			float x = i.Range(0.01f, 1), y = i.Range(0.01f, 1), z = i.Range(-1, -0.01f), w = i.Range(-1, 1);
			switch (i.Int(0, 7))
			{
			case 0:		w = 0.0f; break; // Half a turn
			case 1:		x = 0.0f; break; // No twist
			case 2:		y *= 0.01f; z *= 0.01f; break; // Little swing
			case 3:		y *= 0.01f; x *= 0.01f; break;
			case 4:		if (cIsReference) { y = 0.0f; z = -0.0f; } break; // No swing
			default:	break;
			}
			Quat q = Quat(x, y, z, w).Normalized();
			sPush(i.mWords, q);
			Quat swing, twist;
			q.GetSwingTwist(swing, twist);
			// The swing of GetSwingTwist has no negative W, but that of a user can
			if (i.Int(0, 1) != 0)
				swing = Quat(0, -swing.GetY(), -swing.GetZ(), -swing.GetW());
			uint clamped;
			part.ClampSwingTwist(swing, twist, clamped);
			o(swing, twist, clamped);
		}
	} },
	{ "part", [](In &i, Out &o) {
		System system;
		for (int swing = 0; swing < 9; ++swing)
			for (;;)
			{
				size_t in_size = i.mWords.size(), out_size = o.mWords.size();
				if (sPartCase(i, o, system, swing))
					break;
				i.mWords.resize(in_size);
				o.mWords.resize(out_size);
			}
	} },
});

void sMotor(In &i, MotorSettings &o)
{
	o.mSpringSettings.mMode = ESpringMode(i.Int(0, 2));
	o.mSpringSettings.mFrequency = i.Range(0, 5);
	o.mSpringSettings.mDamping = i.Range(0, 5);
	o.mMaxForceLimit = i.Range(0, 5);
	o.mMaxTorqueLimit = i.Range(0, 5);
	o.mMinTorqueLimit = i.Range(-5, 0);
	o.mMinForceLimit = i.Range(-5, 0);
}

/// All that does not need a step
Register sConstraint("phys.constraints_swing_twist", {
	{ "constraint", [](In &i, Out &o) {
		System system;
		Body &b1 = system.Create(i, D);
		Body &b2 = system.Create(i, D);
		int world = i.Int(0, 3); // 1 and 2: the number of the body that is the world

		SwingTwistConstraintSettings s;
		s.mSpace = EConstraintSpace(i.Int(0, 1));
		s.mPosition1 = RVec3(i.V3(-3, 3));
		s.mPosition2 = RVec3(i.V3(-3, 3));
		Quat q1 = i.Rot(), q2 = i.Rot();
		s.mTwistAxis1 = q1.RotateAxisX();
		s.mPlaneAxis1 = q1.RotateAxisZ();
		s.mTwistAxis2 = q2.RotateAxisX();
		s.mPlaneAxis2 = q2.RotateAxisZ();
		s.mSwingType = ESwingType(i.Int(0, 1));
		s.mNormalHalfConeAngle = i.Range(0.1f, 3);
		s.mPlaneHalfConeAngle = i.Range(0.1f, 3);
		s.mTwistMinAngle = i.Range(-3, 0);
		s.mTwistMaxAngle = i.Range(0, 3);
		s.mMaxFrictionTorque = i.Range(0, 9);
		s.mConstraintPriority = i.Bits();
		s.mUserData = i.Bits();
		sMotor(i, s.mSwingMotorSettings);
		sMotor(i, s.mTwistMotorSettings);
		Ref<TwoBodyConstraint> constraint = s.Create(world == 1? Body::sFixedToWorld : b1, world == 2? Body::sFixedToWorld : b2);
		SwingTwistConstraint &c = *static_cast<SwingTwistConstraint *>(constraint.GetPtr());

		auto log = [&] {
			o(c.GetLocalSpacePosition1(), c.GetLocalSpacePosition2(), c.GetConstraintToBody1(), c.GetConstraintToBody2());
			o(c.GetConstraintToBody1Matrix(), c.GetConstraintToBody2Matrix(), c.GetRotationInConstraintSpace());
			o(c.GetNormalHalfConeAngle(), c.GetPlaneHalfConeAngle(), c.GetTwistMinAngle(), c.GetTwistMaxAngle(), c.GetMaxFrictionTorque());
			std::ostringstream stream;
			StreamOutWrapper wrapper(stream);
			c.GetConstraintSettings()->SaveBinaryState(wrapper);
			std::string bytes = stream.str();
			o(uint32(bytes.size()), HashBytes(bytes.data(), uint(bytes.size())));
			StateRecorderImpl recorder;
			c.SaveState(recorder);
			bytes = recorder.GetData();
			o(uint32(bytes.size()), HashBytes(bytes.data(), uint(bytes.size())));
		};
		log();
		c.SetTargetOrientationCS(i.Rot());
		o(c.GetTargetOrientationCS());
		c.SetNormalHalfConeAngle(i.Range(0.1f, 1));
		c.SetPlaneHalfConeAngle(i.Range(0.1f, 1));
		c.SetTwistMinAngle(i.Range(-1, 0));
		c.SetTwistMaxAngle(i.Range(0, 1));
		c.SetMaxFrictionTorque(i.Range(0, 9));
		c.SetTargetOrientationBS(i.Rot());
		o(c.GetTargetOrientationCS());
		c.SetTargetAngularVelocityBS(i.V3(-3, 3));
		o(c.GetTargetAngularVelocityCS());
		c.SetSwingMotorState(EMotorState(i.Int(0, 3)));
		c.SetTwistMotorState(EMotorState(i.Int(0, 3)));
		c.GetSwingMotorSettings().SetTorqueLimit(i.Range(0, 9));
		c.GetTwistMotorSettings().SetForceLimit(i.Range(0, 9));
		c.NotifyShapeChanged(b1.GetID(), i.V3(-1, 1));
		c.NotifyShapeChanged(b2.GetID(), i.V3(-1, 1));
		log();
		constraint = nullptr;
		system.Destroy(b1);
		system.Destroy(b2);
	} },
});

} // namespace
