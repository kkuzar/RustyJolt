// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Skeleton/SkeletalAnimation.h>
#include <Jolt/Skeleton/SkeletonPose.h>
#include <map>

/// The scene commands of ragdolls, as `tests/common/scene_ragdoll.rs`. SceneFile.h includes it
class SceneRagdoll : public SceneGroup
{
public:
	// C++ destroys the bodies with the last reference, they must be out of the world
	~SceneRagdoll() override
	{
		for (Entry &entry : mRagdolls)
			if (entry.mAdded)
				entry.mRagdoll->RemoveFromPhysicsSystem();
	}

	bool				Execute(const std::string &inCommand, SceneFile &, PhysicsSystem &inSystem, std::istringstream &ioLine) override
	{
		if (inCommand == "ragdoll")
		{
			RVec3 position = SceneFile::GetRVec3(ioLine);
			Quat rotation = SceneFile::GetQuat(ioLine);
			Create(inSystem, position, rotation);
			return true;
		}
		if (inCommand != "ragdoll_pose" && inCommand != "ragdoll_motors" && inCommand != "ragdoll_remove" && inCommand != "ragdoll_add")
			return false;

		size_t index = SceneFile::Get<size_t>(ioLine);
		if (index >= mRagdolls.size())
			SceneFile::Fail(ioLine);
		Entry &entry = mRagdolls[index];
		if (inCommand == "ragdoll_remove")
		{
			entry.mRagdoll->RemoveFromPhysicsSystem();
			entry.mAdded = false;
		}
		else if (inCommand == "ragdoll_add")
		{
			entry.mRagdoll->AddToPhysicsSystem(EActivation::Activate);
			entry.mAdded = true;
		}
		else if (inCommand == "ragdoll_pose")
		{
			std::string mode = SceneFile::Get<std::string>(ioLine), animation = SceneFile::Get<std::string>(ioLine);
			float time = SceneFile::Get<float>(ioLine);
			SkeletonPose pose = Sample(animation, time, SceneFile::GetRVec3(ioLine), Quat::sIdentity());
			if (mode == "set")
			{
				entry.mRagdoll->SetPose(pose);
				entry.mRagdoll->ResetWarmStart();
			}
			else if (mode == "kinematic")
				entry.mRagdoll->DriveToPoseUsingKinematics(pose, 1.0f / 60.0f);
			else
				SceneFile::Fail(ioLine);
		}
		else
		{
			std::string mode = SceneFile::Get<std::string>(ioLine), animation = SceneFile::Get<std::string>(ioLine);
			float time = SceneFile::Get<float>(ioLine);
			SkeletonPose pose = Sample(animation, time, RVec3::sZero(), Quat::sIdentity());
			if (mode == "position")
				entry.mRagdoll->DriveToPoseUsingMotors(pose);
			else if (mode == "velocity")
			{
				float previous = SceneFile::Get<float>(ioLine);
				entry.mRagdoll->DriveToPoseUsingMotors(Sample(animation, previous, RVec3::sZero(), Quat::sIdentity()), pose, 1.0f / 60.0f);
			}
			else
				SceneFile::Fail(ioLine);
		}
		return true;
	}

	/// The pose, activity, bounds and root of each ragdoll
	void				AfterUpdate(PhysicsSystem &) override
	{
		mState.clear();
		for (Entry &entry : mRagdolls)
		{
			SkeletonPose pose;
			pose.SetSkeleton(mSettings->GetSkeleton());
			entry.mRagdoll->GetPose(pose);
			RVec3 root_offset = pose.GetRootOffset();
			Append(&root_offset, 3 * sizeof(Real));
			for (const Mat44 &matrix : pose.GetJointMatrices())
				Append(&matrix, sizeof(Mat44));
			uint32 active = entry.mRagdoll->IsActive();
			Append(&active, sizeof(active));
			AABox bounds = entry.mRagdoll->GetWorldSpaceBounds();
			Append(&bounds.mMin, 3 * sizeof(float));
			Append(&bounds.mMax, 3 * sizeof(float));
			RVec3 position;
			Quat rotation;
			entry.mRagdoll->GetRootTransform(position, rotation);
			Append(&position, 3 * sizeof(Real));
			Append(&rotation, sizeof(Quat));
		}
	}

	void				UpdateHash(uint64 &ioHash) const override
	{
		ioHash = HashBytes(mState.data(), uint(mState.size()), ioHash);
	}

private:
	struct Entry
	{
		Ref<Ragdoll>	mRagdoll;
		bool			mAdded;
	};

	void				Append(const void *inData, size_t inSize)
	{
		const uint8 *data = static_cast<const uint8 *>(inData);
		mState.insert(mState.end(), data, data + inSize);
	}

	/// The pose of an animation of third_party/JoltPhysics/Assets/Human with its root at a position and turned
	SkeletonPose		Sample(const std::string &inAnimation, float inTime, RVec3Arg inRootOffset, QuatArg inRotation)
	{
		Ref<SkeletalAnimation> &animation = mAnimations[inAnimation];
		if (animation == nullptr && !ObjectStreamIn::sReadObject(("third_party/JoltPhysics/Assets/Human/" + inAnimation + ".tof").c_str(), animation))
		{
			std::cerr << "Cannot read " << inAnimation << std::endl;
			exit(1);
		}
		SkeletonPose pose;
		pose.SetSkeleton(mSettings->GetSkeleton());
		for (SkeletonPose::JointState &state : pose.GetJoints())
			state = SkeletonPose::JointState();
		animation->Sample(inTime, pose);
		pose.SetRootOffset(inRootOffset);
		SkeletonPose::JointState &root = pose.GetJoint(0);
		root.mTranslation = Vec3::sZero();
		root.mRotation = inRotation * root.mRotation;
		pose.CalculateJointMatrices();
		return pose;
	}

	/// The ragdoll of the samples, in the pose of dead_pose1 with motors to it
	void				Create(PhysicsSystem &inSystem, RVec3Arg inPosition, QuatArg inRotation)
	{
		if (mSettings == nullptr)
		{
			if (!ObjectStreamIn::sReadObject("third_party/JoltPhysics/Assets/Human.tof", mSettings))
			{
				std::cerr << "Cannot read Human.tof" << std::endl;
				exit(1);
			}
			for (RagdollSettings::Part &part : mSettings->mParts)
				part.mObjectLayer = Layers::MOVING;
			mSettings->GetSkeleton()->CalculateParentJointIndices();
			mSettings->Stabilize();
			mSettings->DisableParentChildCollisions();
			mSettings->CalculateBodyIndexToConstraintIndex();
			mSettings->CalculateConstraintIndexToBodyIdxPair();
			mSettings->CalculateConstraintPriorities();
		}
		uint32 number = uint32(mRagdolls.size());
		Ref<Ragdoll> ragdoll = mSettings->CreateRagdoll(number, number, &inSystem);
		if (ragdoll == nullptr)
		{
			std::cerr << "The system is full" << std::endl;
			exit(1);
		}
		SkeletonPose pose = Sample("dead_pose1", 0.0f, inPosition, inRotation);
		ragdoll->SetPose(pose);
		ragdoll->DriveToPoseUsingMotors(pose);
		ragdoll->AddToPhysicsSystem(EActivation::Activate);
		mRagdolls.push_back({ ragdoll, true });
	}

	Ref<RagdollSettings>	mSettings;
	std::map<std::string, Ref<SkeletalAnimation>> mAnimations;
	std::vector<Entry>		mRagdolls;
	std::vector<uint8>		mState;
};
