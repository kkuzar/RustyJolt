// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include "Oracle.h"
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>

/// The shape of a body of a constraint. inKind 0: a box, 1: a box with another center of mass, 2: a hull with a corner at the
/// position of the body, so that its center of mass is not there and its inertia is rotated.
inline Ref<Shape> sOffsetShape(uint32 inKind, Vec3 inHalfExtent)
{
	if (inKind == 2)
	{
		Vec3 e = 2.0f * inHalfExtent;
		return ConvexHullShapeSettings(Array<Vec3> { Vec3::sZero(), Vec3(e.GetX(), 0, 0), Vec3(0, e.GetY(), 0), Vec3(0, 0, e.GetZ()) }).Create().Get();
	}
	Ref<Shape> box = new BoxShape(inHalfExtent);
	return inKind == 1? Ref<Shape>(new OffsetCenterOfMassShape(box, Vec3(0.5f, -0.25f, 0.75f) * inHalfExtent)) : box;
}
