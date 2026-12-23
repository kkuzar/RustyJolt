// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Vehicle/TrackedVehicleController.h>

// The tracked controller of the command `vehicle`, as `tests/common/scene_vehicle_tracked.rs`, which describes its words.
// SceneVehicle.h, which declares these functions, is included before this file

inline Ref<VehicleControllerSettings> SceneVehicle::TrackedSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &inLines, Array<Ref<WheelSettings>> &outWheels)
{
	for (const SceneWheel &wheel : inWheels)
	{
		Ref<WheelSettingsTV> settings = new WheelSettingsTV;
		wheel.Apply(*settings);
		std::istringstream line(wheel.mWords);
		for (std::string word; line >> word;)
		{
			settings->mLongitudinalFriction = SceneFile::Get<float>(line);
			settings->mLateralFriction = SceneFile::Get<float>(line);
		}
		outWheels.push_back(settings.GetPtr());
	}

	TrackedVehicleControllerSettings *controller = new TrackedVehicleControllerSettings;
	for (VehicleTrackSettings &track : controller->mTracks)
		track.mDrivenWheel = 0; // Has no default in C++
	for (const std::string &words : inLines)
	{
		std::istringstream line(words);
		std::string word = SceneFile::Get<std::string>(line);
		if (word == "engine")
		{
			controller->mEngine.mMaxTorque = SceneFile::Get<float>(line);
			controller->mEngine.mMinRPM = SceneFile::Get<float>(line);
			controller->mEngine.mMaxRPM = SceneFile::Get<float>(line);
		}
		else if (word == "transmission")
		{
			std::string mode = SceneFile::Get<std::string>(line);
			if (mode != "auto" && mode != "manual")
				SceneFile::Fail(line);
			controller->mTransmission.mMode = mode == "auto"? ETransmissionMode::Auto : ETransmissionMode::Manual;
		}
		else if (word == "track")
		{
			uint side = SceneFile::Get<uint>(line);
			if (side > 1)
				SceneFile::Fail(line);
			VehicleTrackSettings &track = controller->mTracks[side];
			track.mDrivenWheel = SceneFile::Get<uint>(line);
			track.mInertia = SceneFile::Get<float>(line);
			track.mAngularDamping = SceneFile::Get<float>(line);
			track.mMaxBrakeTorque = SceneFile::Get<float>(line);
			track.mDifferentialRatio = SceneFile::Get<float>(line);
			track.mWheels.clear();
			for (uint wheel; line >> wheel;)
				track.mWheels.push_back(wheel);
		}
		else
			SceneFile::Fail(line);
	}
	return controller;
}

inline void SceneVehicle::TrackedInput(VehicleConstraint &inVehicle, std::istringstream &ioLine)
{
	TrackedVehicleController *controller = static_cast<TrackedVehicleController *>(inVehicle.GetController());
	std::string word = SceneFile::Get<std::string>(ioLine);
	if (word == "drive")
	{
		float forward = SceneFile::Get<float>(ioLine), left = SceneFile::Get<float>(ioLine), right = SceneFile::Get<float>(ioLine), brake = SceneFile::Get<float>(ioLine);
		controller->SetDriverInput(forward, left, right, brake);
	}
	else if (word == "gear")
	{
		int gear = SceneFile::Get<int>(ioLine);
		float clutch = SceneFile::Get<float>(ioLine);
		controller->GetTransmission().Set(gear, clutch);
	}
	else if (word == "spin")
		for (VehicleTrack &track : controller->GetTracks())
			track.mAngularVelocity = SceneFile::Get<float>(ioLine);
	else
		SceneFile::Fail(ioLine);
}
