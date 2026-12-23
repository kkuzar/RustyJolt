// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <Jolt/Physics/Vehicle/VehicleAntiRollBar.h>
#include <Jolt/Physics/Vehicle/VehicleDifferential.h>
#include <Jolt/Physics/Vehicle/VehicleEngine.h>
#include <Jolt/Physics/Vehicle/VehicleTrack.h>
#include <Jolt/Physics/Vehicle/VehicleTransmission.h>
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

/// The ObjectStream text and the binary state of settings
template <class T>
static void sSettings(Out &o, const T &inSettings)
{
	std::ostringstream text;
	ObjectStreamOut::sWriteObject(text, ObjectStream::EStreamType::Text, inSettings);
	sBytes(o, text.str());
	std::ostringstream binary;
	StreamOutWrapper wrapper(binary);
	inSettings.SaveBinaryState(wrapper);
	sBytes(o, binary.str());
}

template <class T>
static void sState(Out &o, const T &inObject)
{
	StateRecorderImpl recorder;
	inObject.SaveState(recorder);
	sBytes(o, recorder.GetData());
}

/// Settings from random numbers. The minimum RPM is not larger than the maximum
static VehicleEngineSettings sEngineSettings(In &i)
{
	VehicleEngineSettings s;
	s.mMaxTorque = i.Range(0, 2000);
	s.mMinRPM = i.Range(0, 2000);
	s.mMaxRPM = s.mMinRPM + i.Range(0, 8000);
	int points = i.Int(-1, 5);
	if (points >= 0) // -1 keeps the default curve
	{
		s.mNormalizedTorque.Clear();
		float x = 0;
		for (int p = 0; p < points; ++p)
		{
			x += i.Range(0, 0.5f);
			float y = i.Range(-0.5f, 1.5f);
			s.mNormalizedTorque.AddPoint(x, y);
		}
	}
	s.mInertia = i.Range(0.05f, 3);
	s.mAngularDamping = i.Int(0, 7) == 0? i.Range(0, 200) : i.Range(0, 1);
	return s;
}

static VehicleEngine sEngine(const VehicleEngineSettings &inSettings)
{
	VehicleEngine engine;
	static_cast<VehicleEngineSettings &>(engine) = inSettings;
	engine.SetCurrentRPM(engine.mMinRPM);
	return engine;
}

static VehicleTransmissionSettings sTransmissionSettings(In &i)
{
	VehicleTransmissionSettings s;
	s.mMode = i.Int(0, 3) == 0? ETransmissionMode::Manual : ETransmissionMode::Auto;
	int forward = i.Int(1, 6), reverse = i.Int(1, 3);
	s.mGearRatios.clear();
	for (int g = 0; g < forward; ++g)
		s.mGearRatios.push_back(i.Range(0.1f, 5));
	s.mReverseGearRatios.clear();
	for (int g = 0; g < reverse; ++g)
		s.mReverseGearRatios.push_back(i.Range(-5, -0.1f));
	// Also no time at all
	s.mSwitchTime = i.Int(0, 3) == 0? 0.0f : i.Range(0, 0.6f);
	s.mClutchReleaseTime = i.Int(0, 3) == 0? 0.0f : i.Range(0, 0.4f);
	s.mSwitchLatency = i.Int(0, 3) == 0? 0.0f : i.Range(0, 0.6f);
	s.mShiftUpRPM = i.Range(3000, 5000);
	s.mShiftDownRPM = i.Range(1200, 3000);
	s.mClutchStrength = i.Range(0, 100);
	return s;
}

static float sDeltaTime(In &i)
{
	static const float cDeltaTime[] = { 1.0f / 60.0f, 1.0f / 30.0f, 1.0f / 120.0f, 0.1f, 0.5f };
	return cDeltaTime[i.Int(0, 4)];
}

/// 600 steps of an engine and a gear box, as in the wheeled controller, against a load that changes
static void sDrive(In &i, Out &o)
{
	VehicleEngineSettings engine_settings;
	engine_settings.mAngularDamping = i.Range(0, 1);
	VehicleEngine engine = sEngine(engine_settings);
	VehicleTransmission transmission;
	static_cast<VehicleTransmissionSettings &>(transmission) = sTransmissionSettings(i);
	transmission.mMode = ETransmissionMode::Auto;
	float delta_time = sDeltaTime(i);
	int old_gear = 0;
	for (int segment = 0; segment < 10; ++segment)
	{
		int kind = i.Int(0, 9);
		float forward = kind < 5? 1.0f : kind < 7? -1.0f : kind == 7? 0.0f : kind == 8? -0.0f : i.Range(-1, 1);
		float gas = i.Int(0, 3) == 0? 0.0f : i.Range(0.5f, 1);
		float load = i.Int(0, 2) == 0? i.Range(300, 900) : i.Range(-100, 200);
		bool can_shift_up = i.Int(0, 4) != 0;
		int jump = i.Int(0, 7);
		float clutch = i.Range(0, 1);
		if (segment == 5)
		{
			// Continue with a copy that only has the state
			StateRecorderImpl recorder;
			transmission.SaveState(recorder);
			engine.SaveState(recorder);
			sBytes(o, recorder.GetData());
			VehicleTransmission copy;
			static_cast<VehicleTransmissionSettings &>(copy) = transmission;
			copy.RestoreState(recorder);
			transmission = copy;
			VehicleEngine engine_copy = sEngine(engine);
			engine_copy.RestoreState(recorder);
			engine = engine_copy;
		}
		for (int step = 0; step < 60; ++step)
		{
			engine.ApplyDamping(delta_time);
			engine.ApplyTorque(engine.GetTorque(gas * transmission.GetClutchFriction()) - load, delta_time);
			// Exactly at a limit
			if (step == 30 && jump < 2)
				engine.SetCurrentRPM(jump == 0? transmission.mShiftUpRPM : transmission.mShiftDownRPM);
			// A clutch from outside, also while the gear box shifts
			if (step == 5 && jump == 2)
				transmission.Set(transmission.GetCurrentGear(), clutch);
			transmission.Update(delta_time, engine.GetCurrentRPM(), forward, can_shift_up);
			int gear = transmission.GetCurrentGear();
			o(engine.GetCurrentRPM());
			// A full clutch has no word, to keep the file small
			if (transmission.GetClutchFriction() != 1.0f)
				o(transmission.GetClutchFriction());
			o(uint32(gear + 16) | uint32(transmission.IsSwitchingGear()) << 8 | uint32(transmission.AllowSleep()) << 9 | uint32(engine.AllowSleep()) << 10);
			if (gear != old_gear)
				o(transmission.GetCurrentRatio());
			old_gear = gear;
		}
	}
}

static void sManual(In &i, Out &o)
{
	VehicleTransmission transmission;
	static_cast<VehicleTransmissionSettings &>(transmission) = sTransmissionSettings(i);
	transmission.mMode = ETransmissionMode::Manual;
	float delta_time = sDeltaTime(i);
	o(transmission.GetCurrentGear(), transmission.GetClutchFriction(), transmission.GetCurrentRatio(), transmission.IsSwitchingGear(), transmission.AllowSleep());
	for (int step = 0; step < 32; ++step)
	{
		int gear = i.Int(-int(transmission.mReverseGearRatios.size()), int(transmission.mGearRatios.size()));
		float clutch = i.F();
		transmission.Set(gear, clutch);
		float rpm = i.Range(0, 7000), forward = i.Range(-1, 1);
		transmission.Update(delta_time, rpm, forward, true); // Does nothing
		o(transmission.GetCurrentGear(), transmission.GetClutchFriction(), transmission.GetCurrentRatio(), transmission.IsSwitchingGear(), transmission.AllowSleep());
	}
	sState(o, transmission);
}

static void sEngineRun(In &i, Out &o)
{
	VehicleEngine engine = sEngine(sEngineSettings(i));
	float delta_time = sDeltaTime(i);
	o(engine.GetCurrentRPM(), engine.AllowSleep(), VehicleEngine::cAngularVelocityToRPM);
	for (int step = 0; step < 100; ++step)
	{
		float acceleration = i.Range(0, 1);
		float torque = 0;
		switch (i.Int(0, 7))
		{
		case 0:
			engine.SetCurrentRPM(i.F());
			break;
		case 1:
			torque = i.F();
			break;
		case 2:
			engine.SetCurrentRPM(1.01f * engine.mMinRPM);
			break;
		case 3:
			engine.SetCurrentRPM(i.Range(0, 10000));
			break;
		default:
			torque = engine.GetTorque(acceleration) - i.Range(0, 100);
			break;
		}
		o(engine.GetTorque(acceleration), engine.GetAngularVelocity(), engine.AllowSleep());
		engine.ApplyTorque(torque, delta_time);
		o(engine.GetCurrentRPM());
		engine.ApplyDamping(delta_time);
		o(engine.GetCurrentRPM(), engine.AllowSleep());
	}
	sState(o, engine);
}

static Register sVehicleEngine("phys.vehicle_engine", {
	{ "run", sEngineRun },
	{ "settings", [](In &i, Out &o) {
		sSettings(o, VehicleEngineSettings());
		sSettings(o, sEngineSettings(i)); } },
});

static Register sVehicleTransmission("phys.vehicle_transmission", {
	{ "drive", sDrive },
	{ "manual", sManual },
	{ "settings", [](In &i, Out &o) {
		sSettings(o, VehicleTransmissionSettings());
		sSettings(o, sTransmissionSettings(i)); } },
});

static Register sVehicleDifferential("phys.vehicle_differential", {
	{ "torque_ratio", [](In &i, Out &o) {
		VehicleDifferentialSettings s;
		for (int n = 0; n < 32; ++n)
		{
			int split = i.Int(0, 4);
			s.mLeftRightSplit = split == 0? 0.0f : split == 1? 1.0f : split == 2? 0.5f : i.Range(0, 1);
			int ratio = i.Int(0, 5);
			s.mLimitedSlipRatio = ratio == 0? FLT_MAX : ratio == 1? 1.0f + FLT_EPSILON : ratio == 2? INFINITY : ratio == 3? i.Range(1.01f, 1000) : i.Range(1.01f, 3);
			// Two infinite velocities give NaN, which the assert of C++ does not allow
			float left = i.F(), right = i.Int(0, 3) == 0? -left : i.Int(0, 1) == 0? left * i.Range(0.3f, 3) : i.F();
			if (std::isinf(left) && std::isinf(right))
				right = 1.0f;
			// Also NaN, which F() draws only on x86
			int nan = i.Int(0, 15);
			if (nan == 0)
				left = NAN;
			else if (nan == 1)
				right = NAN;
			float l, r;
			s.CalculateTorqueRatio(left, right, l, r);
			o(l, r);
		} } },
	{ "settings", [](In &i, Out &o) {
		VehicleDifferentialSettings d;
		sSettings(o, d);
		d.mLeftWheel = int(i.Bits());
		d.mRightWheel = int(i.Bits());
		d.mDifferentialRatio = i.Range(-10, 10);
		d.mLeftRightSplit = i.Range(0, 1);
		d.mLimitedSlipRatio = i.Range(1, 10);
		d.mEngineTorqueRatio = i.Range(0, 1);
		sSettings(o, d);
		VehicleAntiRollBar bar;
		sSettings(o, bar);
		bar.mLeftWheel = int(i.Bits());
		bar.mRightWheel = int(i.Bits());
		bar.mStiffness = i.Range(0, 1.0e5f);
		sSettings(o, bar);
		VehicleTrack track;
		track.mDrivenWheel = 0; // Has no default in C++
		sSettings(o, static_cast<const VehicleTrackSettings &>(track));
		sState(o, track);
		track.mDrivenWheel = i.Bits();
		int wheels = i.Int(0, 6);
		for (int w = 0; w < wheels; ++w)
			track.mWheels.push_back(i.Bits());
		track.mInertia = i.Range(0, 100);
		track.mAngularDamping = i.Range(0, 1);
		track.mMaxBrakeTorque = i.Range(0, 1.0e5f);
		track.mDifferentialRatio = i.Range(-10, 10);
		track.mAngularVelocity = i.F();
		sSettings(o, static_cast<const VehicleTrackSettings &>(track));
		sState(o, track); } },
});
