// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

// The tracked controller of the command `vehicle`, as `tests/common/scene_vehicle_tracked.rs`
// SceneVehicle.h, which declares these functions, is included before this file

inline Ref<VehicleControllerSettings> SceneVehicle::TrackedSettings(const std::vector<SceneWheel> &, const std::vector<std::string> &, Array<Ref<WheelSettings>> &)
{
	std::cerr << "No tracked controller yet" << std::endl;
	exit(1);
}

inline void SceneVehicle::TrackedInput(VehicleConstraint &, std::istringstream &)
{
}
