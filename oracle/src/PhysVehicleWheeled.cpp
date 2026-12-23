// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <sstream>

/// The number of bytes, then the bytes, padded to 4
static void sBytes(Out &o, std::string inBytes)
{
	o(uint32(inBytes.size()));
	inBytes.resize((inBytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < inBytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, inBytes.data() + b, 4);
		o(word);
	}
}

template <class T>
static void sText(Out &o, const T &inSettings)
{
	std::ostringstream text;
	ObjectStreamOut::sWriteObject(text, ObjectStream::EStreamType::Text, inSettings);
	sBytes(o, text.str());
}

static void sWheel(Out &o, const WheelSettingsWV &inSettings)
{
	sText(o, inSettings);
	std::ostringstream binary;
	StreamOutWrapper wrapper(binary);
	inSettings.SaveBinaryState(wrapper);
	sBytes(o, binary.str());
}

/// With the hash of the class, as VehicleConstraintSettings writes it
static void sController(Out &o, const WheeledVehicleControllerSettings &inSettings)
{
	sText(o, inSettings);
	std::ostringstream binary;
	StreamOutWrapper wrapper(binary);
	wrapper.Write(inSettings.GetRTTI()->GetHash());
	inSettings.SaveBinaryState(wrapper);
	sBytes(o, binary.str());
}

static void sCurve(In &i, LinearCurve &ioCurve)
{
	int points = i.Int(-1, 4);
	if (points >= 0) // -1 keeps the default curve
	{
		ioCurve.Clear();
		for (int p = 0; p < points; ++p)
		{
			float x = i.Range(-1, 30), y = i.Range(-1, 2);
			ioCurve.AddPoint(x, y);
		}
	}
}

static Vec3 sVec3(In &i)
{
	return i.V3(-10, 10);
}

static WheelSettingsWV sWheelSettings(In &i)
{
	WheelSettingsWV s;
	s.mPosition = sVec3(i);
	s.mSuspensionForcePoint = sVec3(i);
	s.mSuspensionDirection = sVec3(i);
	s.mSteeringAxis = sVec3(i);
	s.mWheelUp = sVec3(i);
	s.mWheelForward = sVec3(i);
	s.mSuspensionMinLength = i.Range(0, 1);
	s.mSuspensionMaxLength = i.Range(0, 2);
	s.mSuspensionPreloadLength = i.Range(0, 1);
	s.mSuspensionSpring.mMode = ESpringMode(i.Int(0, 2));
	s.mSuspensionSpring.mFrequency = i.Range(0, 100);
	s.mSuspensionSpring.mDamping = i.Range(0, 10);
	s.mRadius = i.Range(0.1f, 2);
	s.mWidth = i.Range(0, 1);
	s.mEnableSuspensionForcePoint = i.Int(0, 1) != 0;
	s.mInertia = i.Range(0, 10);
	s.mAngularDamping = i.Range(0, 1);
	s.mMaxSteerAngle = i.Range(-1.5f, 1.5f);
	sCurve(i, s.mLongitudinalFriction);
	sCurve(i, s.mLateralFriction);
	s.mMaxBrakeTorque = i.Range(0, 1.0e4f);
	s.mMaxHandBrakeTorque = i.Range(0, 1.0e4f);
	return s;
}

static WheeledVehicleControllerSettings sControllerSettings(In &i)
{
	WheeledVehicleControllerSettings s;
	s.mEngine.mMaxTorque = i.Range(0, 2000);
	s.mEngine.mMinRPM = i.Range(0, 2000);
	s.mEngine.mMaxRPM = i.Range(2000, 9000);
	sCurve(i, s.mEngine.mNormalizedTorque);
	s.mEngine.mInertia = i.Range(0.05f, 3);
	s.mEngine.mAngularDamping = i.Range(0, 1);
	s.mTransmission.mMode = i.Int(0, 1) == 0? ETransmissionMode::Manual : ETransmissionMode::Auto;
	s.mTransmission.mGearRatios.clear();
	for (int g = i.Int(0, 4); g > 0; --g)
		s.mTransmission.mGearRatios.push_back(i.Range(0.1f, 5));
	s.mTransmission.mReverseGearRatios.clear();
	for (int g = i.Int(0, 3); g > 0; --g)
		s.mTransmission.mReverseGearRatios.push_back(i.Range(-5, -0.1f));
	s.mTransmission.mSwitchTime = i.Range(0, 1);
	s.mTransmission.mClutchReleaseTime = i.Range(0, 1);
	s.mTransmission.mSwitchLatency = i.Range(0, 1);
	s.mTransmission.mShiftUpRPM = i.Range(3000, 5000);
	s.mTransmission.mShiftDownRPM = i.Range(1200, 3000);
	s.mTransmission.mClutchStrength = i.Range(0, 100);
	for (int d = i.Int(0, 3); d > 0; --d)
	{
		VehicleDifferentialSettings differential;
		differential.mLeftWheel = i.Int(-1, 7);
		differential.mRightWheel = i.Int(-1, 7);
		differential.mDifferentialRatio = i.Range(0.1f, 10);
		differential.mLeftRightSplit = i.Range(0, 1);
		differential.mLimitedSlipRatio = i.Range(1, 10);
		differential.mEngineTorqueRatio = i.Range(0, 1);
		s.mDifferentials.push_back(differential);
	}
	float ratio = i.Range(1, 10);
	s.mDifferentialLimitedSlipRatio = i.Int(0, 3) == 0? FLT_MAX : ratio;
	return s;
}

static Register sVehicleWheeled("phys.vehicle_wheeled_settings", {
	{ "wheel", [](In &i, Out &o) {
		sWheel(o, WheelSettingsWV());
		sWheel(o, sWheelSettings(i)); } },
	{ "controller", [](In &i, Out &o) {
		sController(o, WheeledVehicleControllerSettings());
		sController(o, sControllerSettings(i)); } },
});
