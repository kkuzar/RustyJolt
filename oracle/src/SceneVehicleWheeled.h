// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

// The wheeled controller of the command `vehicle`, as `tests/common/scene_vehicle_wheeled.rs`
// SceneVehicle.h, which declares these functions, is included before this file

inline Ref<VehicleControllerSettings> SceneVehicle::WheeledSettings(const std::vector<SceneWheel> &, const std::vector<std::string> &, Array<Ref<WheelSettings>> &)
{
	std::cerr << "No wheeled controller yet" << std::endl;
	exit(1);
}

inline void SceneVehicle::WheeledInput(VehicleConstraint &, std::istringstream &)
{
}
