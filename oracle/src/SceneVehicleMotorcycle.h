// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

// The motorcycle controller of the command `vehicle`, as `tests/common/scene_vehicle_motorcycle.rs`
// SceneVehicle.h, which declares these functions, is included before this file

inline Ref<VehicleControllerSettings> SceneVehicle::MotorcycleSettings(const std::vector<SceneWheel> &, const std::vector<std::string> &, Array<Ref<WheelSettings>> &)
{
	std::cerr << "No motorcycle controller yet" << std::endl;
	exit(1);
}

inline void SceneVehicle::MotorcycleInput(VehicleConstraint &, std::istringstream &)
{
}
