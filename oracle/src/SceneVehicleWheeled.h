// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

// The wheeled controller of the command `vehicle`, as `tests/common/scene_vehicle_wheeled.rs`
// SceneVehicle.h, which declares these functions, is included before this file

#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>

static inline LinearCurve sWheeledCurve(std::istringstream &ioLine)
{
	LinearCurve curve;
	for (int n = SceneFile::Get<int>(ioLine); n > 0; --n)
	{
		float x = SceneFile::Get<float>(ioLine), y = SceneFile::Get<float>(ioLine);
		curve.AddPoint(x, y);
	}
	return curve;
}

static inline Ref<WheelSettingsWV> sWheeledWheel(const SceneWheel &inWheel)
{
	Ref<WheelSettingsWV> settings = new WheelSettingsWV;
	inWheel.Apply(*settings);
	std::istringstream line(inWheel.mWords);
	for (std::string word; line >> word;)
		if (word == "inertia")
			settings->mInertia = SceneFile::Get<float>(line);
		else if (word == "damping")
			settings->mAngularDamping = SceneFile::Get<float>(line);
		else if (word == "steer")
			settings->mMaxSteerAngle = SceneFile::Get<float>(line);
		else if (word == "longitudinal")
			settings->mLongitudinalFriction = sWheeledCurve(line);
		else if (word == "lateral")
			settings->mLateralFriction = sWheeledCurve(line);
		else if (word == "brake")
			settings->mMaxBrakeTorque = SceneFile::Get<float>(line);
		else if (word == "handbrake")
			settings->mMaxHandBrakeTorque = SceneFile::Get<float>(line);
		else
			SceneFile::Fail(line);
	return settings;
}

static inline void sWheeledControllerSettings(const std::vector<std::string> &inLines, WheeledVehicleControllerSettings &outSettings)
{
	for (const std::string &words : inLines)
	{
		std::istringstream line(words);
		std::string word = SceneFile::Get<std::string>(line);
		if (word == "engine")
		{
			VehicleEngineSettings &engine = outSettings.mEngine;
			engine.mMaxTorque = SceneFile::Get<float>(line);
			engine.mMinRPM = SceneFile::Get<float>(line);
			engine.mMaxRPM = SceneFile::Get<float>(line);
			engine.mInertia = SceneFile::Get<float>(line);
			engine.mAngularDamping = SceneFile::Get<float>(line);
		}
		else if (word == "transmission")
		{
			VehicleTransmissionSettings &t = outSettings.mTransmission;
			std::string mode = SceneFile::Get<std::string>(line);
			if (mode != "auto" && mode != "manual")
				SceneFile::Fail(line);
			t.mMode = mode == "auto"? ETransmissionMode::Auto : ETransmissionMode::Manual;
			t.mSwitchTime = SceneFile::Get<float>(line);
			t.mClutchReleaseTime = SceneFile::Get<float>(line);
			t.mSwitchLatency = SceneFile::Get<float>(line);
			t.mShiftUpRPM = SceneFile::Get<float>(line);
			t.mShiftDownRPM = SceneFile::Get<float>(line);
			t.mClutchStrength = SceneFile::Get<float>(line);
		}
		else if (word == "gears" || word == "reverse")
		{
			Array<float> &ratios = word == "gears"? outSettings.mTransmission.mGearRatios : outSettings.mTransmission.mReverseGearRatios;
			ratios.clear();
			for (int n = SceneFile::Get<int>(line); n > 0; --n)
				ratios.push_back(SceneFile::Get<float>(line));
		}
		else if (word == "differential")
		{
			VehicleDifferentialSettings d;
			d.mLeftWheel = SceneFile::Get<int>(line);
			d.mRightWheel = SceneFile::Get<int>(line);
			d.mDifferentialRatio = SceneFile::Get<float>(line);
			d.mLeftRightSplit = SceneFile::Get<float>(line);
			d.mLimitedSlipRatio = SceneFile::Get<float>(line);
			d.mEngineTorqueRatio = SceneFile::Get<float>(line);
			outSettings.mDifferentials.push_back(d);
		}
		else if (word == "limited_slip")
			outSettings.mDifferentialLimitedSlipRatio = SceneFile::Get<float>(line);
		else
			SceneFile::Fail(line);
	}
}

static inline void sWheeledControllerInput(WheeledVehicleController &inController, std::istringstream &ioLine)
{
	std::istringstream rest(ioLine.str().substr(size_t(ioLine.tellg())));
	std::string word;
	rest >> word;
	if (word == "tire")
	{
		ioLine >> word;
		float factor = SceneFile::Get<float>(ioLine);
		inController.SetTireMaxImpulseCallback([factor](uint, float &outLongitudinalImpulse, float &outLateralImpulse, float inSuspensionImpulse, float inLongitudinalFriction, float inLateralFriction, float, float, float) {
			outLongitudinalImpulse = factor * inLongitudinalFriction * inSuspensionImpulse;
			outLateralImpulse = inLateralFriction * inSuspensionImpulse;
		});
		return;
	}
	float forward = SceneFile::Get<float>(ioLine), right = SceneFile::Get<float>(ioLine), brake = SceneFile::Get<float>(ioLine), hand_brake = SceneFile::Get<float>(ioLine);
	inController.SetDriverInput(forward, right, brake, hand_brake);
	int gear;
	if (ioLine >> gear)
		inController.GetTransmission().Set(gear, SceneFile::Get<float>(ioLine));
	else
		ioLine.clear();
}

inline Ref<VehicleControllerSettings> SceneVehicle::WheeledSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &inLines, Array<Ref<WheelSettings>> &outWheels)
{
	for (const SceneWheel &wheel : inWheels)
		outWheels.push_back(sWheeledWheel(wheel).GetPtr());
	Ref<WheeledVehicleControllerSettings> settings = new WheeledVehicleControllerSettings;
	sWheeledControllerSettings(inLines, *settings);
	return settings.GetPtr();
}

inline void SceneVehicle::WheeledInput(VehicleConstraint &inVehicle, std::istringstream &ioLine)
{
	sWheeledControllerInput(*static_cast<WheeledVehicleController *>(inVehicle.GetController()), ioLine);
}
