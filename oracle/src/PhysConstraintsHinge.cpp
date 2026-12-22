// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "ConstraintCase.h"
#include <Jolt/Physics/Constraints/HingeConstraint.h>

namespace {

struct HingeCase
{
	using Settings = HingeConstraintSettings;
	using Constraint = HingeConstraint;

	static void		sFill(In &i, float inOffset, Settings &o)
	{
		ConstraintCase::sFrames(i, inOffset, o, o.mHingeAxis1, o.mNormalAxis1, o.mHingeAxis2, o.mNormalAxis2);
		ConstraintCase::sLimits(i, 2, JPH_PI, o.mLimitsMin, o.mLimitsMax);
		o.mLimitsSpringSettings = ConstraintCase::sSpring(i);
		if (o.mLimitsMin == o.mLimitsMax)
			o.mLimitsSpringSettings.mFrequency = 5;
		o.mMaxFrictionTorque = i.Int(0, 1) == 0? 0.0f : i.Range(0, 1000);
		o.mMotorSettings = ConstraintCase::sMotorSettings(i);
	}

	static void		sChange(In &i, Constraint &c)
	{
		float min, max;
		switch (i.Int(0, 3))
		{
		case 0:		ConstraintCase::sLimits(i, 2, JPH_PI, min, max); c.SetLimits(min, max); break;
		case 1:		c.SetLimitsSpringSettings(ConstraintCase::sSpring(i)); break;
		case 2:		c.SetMaxFrictionTorque(i.Range(0, 1000)); break;
		default:	c.GetMotorSettings() = ConstraintCase::sMotorSettings(i); break;
		}
	}

	static void		sMotor(In &i, Constraint &c)
	{
		c.SetMotorState(EMotorState(i.Int(0, 3)));
		c.SetTargetAngularVelocity(i.Range(-3, 3));
		if (i.Int(0, 2) == 0)
			c.SetTargetOrientationBS(i.Rot());
		else
			c.SetTargetAngle(i.Range(-JPH_PI, JPH_PI));
	}

	static void		sResult(const Constraint &c, Out &o)
	{
		o(c.GetCurrentAngle(), c.GetTargetAngle(), c.GetLimitsMin(), c.GetLimitsMax(), c.HasLimits());
		o(c.GetTotalLambdaPosition(), c.GetTotalLambdaRotation()[0], c.GetTotalLambdaRotation()[1], c.GetTotalLambdaRotationLimits(), c.GetTotalLambdaMotor());
	}
};

Register sRegister("phys.constraints_hinge", { { "solve", ConstraintCase::sCases<HingeCase> } });

} // namespace
