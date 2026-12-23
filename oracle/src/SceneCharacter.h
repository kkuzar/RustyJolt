// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Character/Character.h>
#include <Jolt/Physics/StateRecorderImpl.h>

/// The scene commands of `Character`, as `tests/common/scene_character.rs`. SceneFile.h includes it
class SceneCharacter : public SceneGroup
{
	struct Walker
	{
		Ref<Character>	mCharacter;
		float			mSeparation = 0.05f;
		bool			mWalks = false;
		float			mX = 0, mZ = 0;												///< The velocity that it wants
	};

public:
	~SceneCharacter() override
	{
		for (Walker &walker : mWalkers)
			walker.mCharacter->RemoveFromPhysicsSystem();
	}

	bool				Execute(const std::string &inCommand, SceneFile &ioScene, PhysicsSystem &ioSystem, std::istringstream &ioLine) override
	{
		if (inCommand == "character")
			Add(ioScene, ioSystem, ioLine);
		else if (inCommand == "character_velocity" || inCommand == "character_walk" || inCommand == "character_shape")
		{
			size_t index = SceneFile::Get<size_t>(ioLine);
			if (index >= mWalkers.size())
				SceneFile::Fail(ioLine);
			Walker &walker = mWalkers[index];
			if (inCommand == "character_velocity")
				walker.mCharacter->SetLinearVelocity(SceneFile::GetVec3(ioLine));
			else if (inCommand == "character_walk")
			{
				walker.mWalks = true;
				walker.mX = SceneFile::Get<float>(ioLine);
				walker.mZ = SceneFile::Get<float>(ioLine);
			}
			else
			{
				float max_penetration = SceneFile::Get<float>(ioLine);
				walker.mCharacter->SetShape(SceneFile::GetShape(ioLine), max_penetration);
			}
		}
		else
			return false;
		return true;
	}

	void				BeforeUpdate(PhysicsSystem &, TempAllocator &, float) override
	{
		for (const Walker &walker : mWalkers)
			if (walker.mWalks && walker.mCharacter->IsSupported())
			{
				Vec3 velocity = walker.mCharacter->GetLinearVelocity(), ground = walker.mCharacter->GetGroundVelocity();
				walker.mCharacter->SetLinearVelocity(Vec3(walker.mX + ground.GetX(), velocity.GetY(), walker.mZ + ground.GetZ()));
			}
	}

	void				AfterUpdate(PhysicsSystem &) override
	{
		for (Walker &walker : mWalkers)
			walker.mCharacter->PostSimulation(walker.mSeparation);
	}

	void				UpdateHash(uint64 &ioHash) const override
	{
		for (const Walker &walker : mWalkers)
		{
			StateRecorderImpl recorder;
			walker.mCharacter->CharacterBase::SaveState(recorder);
			string data = recorder.GetData();
			ioHash = HashBytes(data.data(), uint(data.size()), ioHash);
			uint64 user_data = walker.mCharacter->GetGroundUserData();
			ioHash = HashBytes(&user_data, sizeof(user_data), ioHash);
		}
	}

private:
	void				Add(SceneFile &ioScene, PhysicsSystem &ioSystem, std::istringstream &ioLine)
	{
		CharacterSettings settings;
		settings.mLayer = Layers::MOVING;
		settings.mShape = SceneFile::GetShape(ioLine);
		RVec3 position = SceneFile::GetRVec3(ioLine);
		Quat rotation = Quat::sIdentity();
		Walker walker;
		std::string word;
		while (ioLine >> word)
			if (word == "rotation")
				rotation = SceneFile::GetQuat(ioLine);
			else if (word == "slope")
				settings.mMaxSlopeAngle = SceneFile::Get<float>(ioLine);
			else if (word == "supporting")
			{
				Vec3 normal = SceneFile::GetVec3(ioLine);
				float constant = SceneFile::Get<float>(ioLine);
				settings.mSupportingVolume = Plane(normal, constant);
			}
			else if (word == "enhanced")
				settings.mEnhancedInternalEdgeRemoval = true;
			else if (word == "mass")
				settings.mMass = SceneFile::Get<float>(ioLine);
			else if (word == "friction")
				settings.mFriction = SceneFile::Get<float>(ioLine);
			else if (word == "gravity_factor")
				settings.mGravityFactor = SceneFile::Get<float>(ioLine);
			else if (word == "separation")
				walker.mSeparation = SceneFile::Get<float>(ioLine);
			else
				SceneFile::Fail(ioLine);
		walker.mCharacter = new Character(&settings, position, rotation, ioScene.mBodies.size(), &ioSystem);
		walker.mCharacter->AddToPhysicsSystem();
		ioScene.mBodies.push_back(walker.mCharacter->GetBodyID());
		mWalkers.push_back(walker);
	}

	std::vector<Walker>	mWalkers;
};
