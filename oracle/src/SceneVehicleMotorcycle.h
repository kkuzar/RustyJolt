// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

// The motorcycle controller of the command `vehicle`, as `tests/common/scene_vehicle_motorcycle.rs`
// SceneVehicle.h, which declares these functions, is included before this file

#include "SceneVehicleWheeled.h"
#include <Jolt/Physics/Vehicle/MotorcycleController.h>

inline Ref<VehicleControllerSettings> SceneVehicle::MotorcycleSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &inLines, Array<Ref<WheelSettings>> &outWheels)
{
	for (const SceneWheel &wheel : inWheels)
		outWheels.push_back(sWheeledWheel(wheel).GetPtr());
	Ref<MotorcycleControllerSettings> settings = new MotorcycleControllerSettings;
	std::vector<std::string> other;
	for (const std::string &words : inLines)
	{
		std::istringstream line(words);
		if (SceneFile::Get<std::string>(line) != "lean")
		{
			other.push_back(words);
			continue;
		}
		settings->mMaxLeanAngle = SceneFile::Get<float>(line);
		settings->mLeanSpringConstant = SceneFile::Get<float>(line);
		settings->mLeanSpringDamping = SceneFile::Get<float>(line);
		settings->mLeanSpringIntegrationCoefficient = SceneFile::Get<float>(line);
		settings->mLeanSpringIntegrationCoefficientDecay = SceneFile::Get<float>(line);
		settings->mLeanSmoothingFactor = SceneFile::Get<float>(line);
	}
	sWheeledControllerSettings(other, *settings);
	return settings.GetPtr();
}

inline void SceneVehicle::MotorcycleInput(VehicleConstraint &inVehicle, std::istringstream &ioLine)
{
	MotorcycleController &controller = *static_cast<MotorcycleController *>(inVehicle.GetController());
	std::istringstream rest(ioLine.str().substr(size_t(ioLine.tellg())));
	std::string word;
	rest >> word;
	if (word == "lean")
	{
		ioLine >> word;
		controller.EnableLeanController(SceneFile::Get<uint>(ioLine) != 0);
		controller.EnableLeanSteeringLimit(SceneFile::Get<uint>(ioLine) != 0);
	}
	else if (word == "spring")
	{
		ioLine >> word;
		controller.SetLeanSpringConstant(SceneFile::Get<float>(ioLine));
		controller.SetLeanSpringDamping(SceneFile::Get<float>(ioLine));
		controller.SetLeanSpringIntegrationCoefficient(SceneFile::Get<float>(ioLine));
		controller.SetLeanSpringIntegrationCoefficientDecay(SceneFile::Get<float>(ioLine));
		controller.SetLeanSmoothingFactor(SceneFile::Get<float>(ioLine));
	}
	else
		sWheeledControllerInput(controller, ioLine);
}
