// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "DrawLogger.h"
#include <Jolt/Skeleton/Skeleton.h>
#include <Jolt/Skeleton/SkeletonPose.h>

static void sPose(In &i, Out &o)
{
	Ref<Skeleton> skeleton = new Skeleton;
	int n = i.Int(0, 6);
	for (int j = 0; j < n; ++j)
		skeleton->AddJoint(std::string("joint ") + char('a' + j), i.Int(-1, j - 1));
	SkeletonPose pose;
	pose.SetSkeleton(skeleton);
	pose.SetRootOffset(RVec3(i.V3(-10, 10)));
	for (SkeletonPose::JointState &joint : pose.GetJoints())
	{
		joint.mRotation = i.Rot();
		joint.mTranslation = i.V3(-1, 1);
	}
	pose.CalculateJointMatrices();
	SkeletonPose::DrawSettings settings;
	if (i.Int(0, 3) != 0)
	{
		settings.mDrawJoints = i.Int(0, 1) != 0;
		settings.mDrawJointOrientations = i.Int(0, 1) != 0;
		settings.mDrawJointNames = i.Int(0, 1) != 0;
	}
	Quat rotation = i.Rot();
	Vec3 translation = i.V3(-10, 10);
	DrawLogger logger;
	pose.Draw(settings, &logger, RMat44::sRotationTranslation(rotation, RVec3(translation)));
	logger.Result(o);
}

static Register sRegister("phys.draw_skeleton", { { "pose", sPose } });
