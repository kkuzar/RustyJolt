// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/RackAndPinionConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <sstream>

// Rust reads the binary state, which is the input. It must save the same bytes, and the names and values of the
// ObjectStream show that each byte went to the right member.

static void sFill(In &i, float &o)				{ o = i.F(); }
static void sFill(In &i, bool &o)				{ o = i.Int(0, 1) != 0; }
static void sFill(In &i, uint32 &o)				{ o = i.Bits(); }
static void sFill(In &i, uint64 &o)				{ o = i.Bits(); }
static void sFill(In &i, Vec3 &o)				{ o = i.V3(); }
#ifdef JPH_DOUBLE_PRECISION
static void sFill(In &i, DVec3 &o)				{ o = i.D3(); }
#endif
static void sFill(In &i, EConstraintSpace &o)	{ o = EConstraintSpace(i.Int(0, 1)); }
static void sFill(In &i, ESwingType &o)			{ o = ESwingType(i.Int(0, 1)); }

template <class... T>
static void sFillAll(In &i, T &... o)			{ (sFill(i, o), ...); }

static void sFill(In &i, SpringSettings &o)		{ o.mMode = ESpringMode(i.Int(0, 2)); sFillAll(i, o.mFrequency, o.mDamping); }
static void sFill(In &i, MotorSettings &o)		{ sFillAll(i, o.mSpringSettings, o.mMinForceLimit, o.mMaxForceLimit, o.mMinTorqueLimit, o.mMaxTorqueLimit); }

template <class T, size_t N>
static void sFill(In &i, T (&o)[N])				{ for (T &element : o) sFill(i, element); }

static void sFill(In &i, PointConstraintSettings &o)	{ sFillAll(i, o.mSpace, o.mPoint1, o.mPoint2); }
static void sFill(In &i, FixedConstraintSettings &o)	{ sFillAll(i, o.mSpace, o.mAutoDetectPoint, o.mPoint1, o.mAxisX1, o.mAxisY1, o.mPoint2, o.mAxisX2, o.mAxisY2); }
static void sFill(In &i, DistanceConstraintSettings &o)	{ sFillAll(i, o.mSpace, o.mPoint1, o.mPoint2, o.mMinDistance, o.mMaxDistance, o.mLimitsSpringSettings); }
static void sFill(In &i, ConeConstraintSettings &o)		{ sFillAll(i, o.mSpace, o.mPoint1, o.mTwistAxis1, o.mPoint2, o.mTwistAxis2, o.mHalfConeAngle); }
static void sFill(In &i, HingeConstraintSettings &o)	{ sFillAll(i, o.mSpace, o.mPoint1, o.mHingeAxis1, o.mNormalAxis1, o.mPoint2, o.mHingeAxis2, o.mNormalAxis2, o.mLimitsMin, o.mLimitsMax, o.mLimitsSpringSettings, o.mMaxFrictionTorque, o.mMotorSettings); }
static void sFill(In &i, SliderConstraintSettings &o)	{ sFillAll(i, o.mSpace, o.mAutoDetectPoint, o.mPoint1, o.mSliderAxis1, o.mNormalAxis1, o.mPoint2, o.mSliderAxis2, o.mNormalAxis2, o.mLimitsMin, o.mLimitsMax, o.mLimitsSpringSettings, o.mMaxFrictionForce, o.mMotorSettings); }
static void sFill(In &i, SwingTwistConstraintSettings &o) { sFillAll(i, o.mSpace, o.mPosition1, o.mTwistAxis1, o.mPlaneAxis1, o.mPosition2, o.mTwistAxis2, o.mPlaneAxis2, o.mSwingType, o.mNormalHalfConeAngle, o.mPlaneHalfConeAngle, o.mTwistMinAngle, o.mTwistMaxAngle, o.mMaxFrictionTorque, o.mSwingMotorSettings, o.mTwistMotorSettings); }
static void sFill(In &i, SixDOFConstraintSettings &o)	{ sFillAll(i, o.mSpace, o.mPosition1, o.mAxisX1, o.mAxisY1, o.mPosition2, o.mAxisX2, o.mAxisY2, o.mMaxFriction, o.mSwingType, o.mLimitMin, o.mLimitMax, o.mLimitsSpringSettings, o.mMotorSettings); }
static void sFill(In &i, PulleyConstraintSettings &o)	{ sFillAll(i, o.mSpace, o.mBodyPoint1, o.mFixedPoint1, o.mBodyPoint2, o.mFixedPoint2, o.mRatio, o.mMinLength, o.mMaxLength); }
static void sFill(In &i, GearConstraintSettings &o)		{ sFillAll(i, o.mSpace, o.mHingeAxis1, o.mHingeAxis2, o.mRatio); }
static void sFill(In &i, RackAndPinionConstraintSettings &o) { sFillAll(i, o.mSpace, o.mHingeAxis, o.mSliderAxis, o.mRatio); }

static std::string sBinary(const ConstraintSettings &inSettings)
{
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	inSettings.SaveBinaryState(wrapper);
	return stream.str();
}

static void sHash(Out &o, const std::string &inBytes)	{ o(uint32(inBytes.size()), HashBytes(inBytes.data(), uint(inBytes.size()))); }

/// The size and hash of the ObjectStream files
template <class T>
static void sObjectStream(Out &o, const T &inSettings)
{
	for (ObjectStream::EStreamType type : { ObjectStream::EStreamType::Text, ObjectStream::EStreamType::Binary })
	{
		std::ostringstream stream;
		ObjectStreamOut::sWriteObject(stream, type, inSettings);
		sHash(o, stream.str());
	}
}

template <class T>
static void sRandom(In &i, Out &o)
{
	In values(i.Bits());
	T settings;
	sFillAll(values, settings.mEnabled, settings.mDrawConstraintSize, settings.mConstraintPriority, settings.mNumVelocityStepsOverride, settings.mNumPositionStepsOverride);
	sFill(values, settings);
	std::string bytes = sBinary(settings);
	i.mWords.push_back(uint32(bytes.size()));
	bytes.resize(AlignUp(bytes.size(), 4));
	for (size_t b = 0; b < bytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, bytes.data() + b, 4);
		i.mWords.push_back(word);
	}
	sObjectStream(o, settings);
}

template <class... T>
static void sDefaults(Out &o)
{
	(sHash(o, sBinary(T())), ...);
	(sObjectStream(o, T()), ...);
}

static Register sConstraintSettings("phys.constraint_settings", {
	{ "defaults", [](In &, Out &o) { sDefaults<PointConstraintSettings, FixedConstraintSettings, DistanceConstraintSettings, ConeConstraintSettings, HingeConstraintSettings, SliderConstraintSettings, SwingTwistConstraintSettings, SixDOFConstraintSettings, PulleyConstraintSettings, GearConstraintSettings, RackAndPinionConstraintSettings>(o); } },
	{ "Point", sRandom<PointConstraintSettings> },
	{ "Fixed", sRandom<FixedConstraintSettings> },
	{ "Distance", sRandom<DistanceConstraintSettings> },
	{ "Cone", sRandom<ConeConstraintSettings> },
	{ "Hinge", sRandom<HingeConstraintSettings> },
	{ "Slider", sRandom<SliderConstraintSettings> },
	{ "SwingTwist", sRandom<SwingTwistConstraintSettings> },
	{ "SixDOF", sRandom<SixDOFConstraintSettings> },
	{ "Pulley", sRandom<PulleyConstraintSettings> },
	{ "Gear", sRandom<GearConstraintSettings> },
	{ "RackAndPinion", sRandom<RackAndPinionConstraintSettings> },
	// The functions that calculate something
	{ "set_ratio", [](In &i, Out &o) {
		int a = i.Int(1, 1000), b = i.Int(1, 1000); float length = i.Range(0.01f, 100.0f);
		GearConstraintSettings gear; gear.SetRatio(a, b);
		RackAndPinionConstraintSettings rack; rack.SetRatio(a, length, b);
		o(gear.mRatio, rack.mRatio); } },
	{ "set_slider_axis", [](In &i, Out &o) { SliderConstraintSettings s; s.SetSliderAxis(i.Dir()); o(s.mSliderAxis1, s.mNormalAxis1, s.mSliderAxis2, s.mNormalAxis2); } },
});
