// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>

// IsValid and IsSphere of the capsule settings. Small whole numbers, so that the limits are hit often
static Register sShapePredicates("phys.shape_predicates", {
	{ "capsules", [](In &i, Out &o) {
		float a = float(i.Int(-1, 3)), b = float(i.Int(-1, 3)), c = float(i.Int(-1, 3)), x = i.F(), y = i.F(), z = i.F();
		for (Vec3 v : { Vec3(a, b, c), Vec3(x, y, z) })
		{
			CapsuleShapeSettings capsule(v.GetX(), v.GetY());
			o(capsule.IsValid());
			o(capsule.IsSphere());
			TaperedCapsuleShapeSettings tapered(v.GetX(), v.GetY(), v.GetZ());
			o(tapered.IsValid());
			o(tapered.IsSphere());
		}
	} },
});
