// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Constraints/PathConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraintPathHermite.h>
#include <cstring>
#include <iostream>
#include <sstream>

/// Reads the path of a `constraint Path i j` of a scene, before the attributes: `looping n`, then `n` times the position,
/// tangent and normal of a point. The Rust side is tests/common/scene_constraints/path_scene.rs.
inline RefConst<PathConstraintPath> sReadPath(std::istringstream &ioLine)
{
	int looping = 0, count = 0;
	ioLine >> looping >> count;
	Ref<PathConstraintPathHermite> path = new PathConstraintPathHermite;
	path->SetIsLooping(looping != 0);
	for (int i = 0; i < count; ++i)
	{
		float v[9];
		for (float &f : v)
			ioLine >> f;
		path->AddPoint(Vec3(v[0], v[1], v[2]), Vec3(v[3], v[4], v[5]), Vec3(v[6], v[7], v[8]));
	}
	if (!ioLine)
	{
		std::cerr << "Error in path: " << ioLine.str() << std::endl;
		exit(1);
	}
	return path.GetPtr();
}

/// The state of a path constraint has the memory of its MotorSettings. This clears the 3 bytes of padding after the mode,
/// which Rust writes as 0. Call it for each new constraint and after each copy of MotorSettings into one.
inline void sClearPathPadding(Constraint &ioConstraint)
{
	if (ioConstraint.GetSubType() == EConstraintSubType::Path)
		memset(reinterpret_cast<char *>(&static_cast<PathConstraint &>(ioConstraint).GetPositionMotorSettings().mSpringSettings) + sizeof(ESpringMode), 0, 3);
}
