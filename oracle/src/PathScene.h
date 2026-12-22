// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Constraints/PathConstraintPath.h>
#include <iostream>
#include <sstream>

/// Reads the path of a `constraint Path i j` of a scene, before the attributes. The Rust side is
/// tests/common/scene_constraints/path_scene.rs.
inline RefConst<PathConstraintPath> sReadPath(std::istringstream &)
{
	std::cerr << "Scenes have no paths yet" << std::endl;
	exit(1);
}
