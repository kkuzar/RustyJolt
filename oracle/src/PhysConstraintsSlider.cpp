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

Register sRegister("phys.constraints_slider", { { "solve", ConstraintCase::sCases<SliderCase> } });

} // namespace
