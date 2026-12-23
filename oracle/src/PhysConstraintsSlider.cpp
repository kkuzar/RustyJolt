// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "ConstraintCase.h"
#include <Jolt/Physics/Constraints/SliderConstraint.h>

namespace {

struct SliderCase
{
	using Settings = SliderConstraintSettings;
	using Constraint = SliderConstraint;

	static void		sFill(In &i, float inOffset, Settings &o)
	{
		ConstraintCase::sFrames(i, inOffset, o, o.mSliderAxis1, o.mNormalAxis1, o.mSliderAxis2, o.mNormalAxis2);
		o.mAutoDetectPoint = i.Int(0, 1) != 0;
		ConstraintCase::sLimits(i, 1, FLT_MAX, o.mLimitsMin, o.mLimitsMax);
		o.mLimitsSpringSettings = ConstraintCase::sSpring(i);
		if (o.mLimitsMin == o.mLimitsMax)
			o.mLimitsSpringSettings.mFrequency = 5;
		o.mMaxFrictionForce = i.Int(0, 1) == 0? 0.0f : i.Range(0, 1000);
		o.mMotorSettings = ConstraintCase::sMotorSettings(i);
	}

	static void		sChange(In &i, Constraint &c)
	{
		float min, max;
		switch (i.Int(0, 3))
		{
		case 0:		ConstraintCase::sLimits(i, 1, FLT_MAX, min, max); c.SetLimits(min, max); break;
		case 1:		c.SetLimitsSpringSettings(ConstraintCase::sSpring(i)); break;
		case 2:		c.SetMaxFrictionForce(i.Range(0, 1000)); break;
		default:	c.GetMotorSettings() = ConstraintCase::sMotorSettings(i); break;
		}
	}

	static void		sMotor(In &i, Constraint &c)
	{
		c.SetMotorState(EMotorState(i.Int(0, 3)));
		c.SetTargetVelocity(i.Range(-3, 3));
		c.SetTargetPosition(i.Range(-2, 2));
	}

	static void		sResult(const Constraint &c, Out &o)
	{
		o(c.GetCurrentPosition(), c.GetTargetPosition(), c.GetLimitsMin(), c.GetLimitsMax(), c.HasLimits());
		o(c.GetTotalLambdaPosition()[0], c.GetTotalLambdaPosition()[1], c.GetTotalLambdaPositionLimits(), c.GetTotalLambdaRotation(), c.GetTotalLambdaMotor());
	}
};

/// A start at the maximum
void sAtMaximum(In &i, Out &o)
{
	ConstraintCase::World world;
	Body &body = world.Add(Vec3::sZero(), Vec3(i.Range(-3, 3), 0, 0));
	SliderConstraintSettings settings;
	settings.mLimitsMin = -1;
	settings.mLimitsMax = 0;
	Ref<SliderConstraint> c = static_cast<SliderConstraint *>(settings.Create(Body::sFixedToWorld, body));
	c->SetupVelocityConstraint(1.0f / 60.0f);
	o(c->SolveVelocityConstraint(1.0f / 60.0f), body.GetLinearVelocity());
	SliderCase::sResult(*c, o);
}

/// The detected point between two bodies that only rotate
void sNoMass(In &i, Out &o)
{
	ConstraintCase::World world;
	constexpr EAllowedDOFs cRotation = EAllowedDOFs::RotationX | EAllowedDOFs::RotationY | EAllowedDOFs::RotationZ;
	Body &body1 = world.Add(i.V3(-1, 1), Vec3::sZero(), cRotation);
	Body &body2 = world.Add(i.V3(-1, 1), Vec3::sZero(), cRotation);
	SliderConstraintSettings settings;
	settings.mAutoDetectPoint = true;
	Ref<SliderConstraint> c = static_cast<SliderConstraint *>(settings.Create(body1, body2));
	o(c->GetConstraintToBody1Matrix(), c->GetConstraintToBody2Matrix());
}

Register sRegister("phys.constraints_slider", { { "solve", ConstraintCase::sCases<SliderCase> }, { "at_maximum", sAtMaximum }, { "no_mass", sNoMass }, { "changed_body", ConstraintCase::sChangedBody<SliderCase> } });

} // namespace
