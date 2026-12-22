// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include "SceneConstraints.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsStepListener.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <PerformanceTest/Layers.h>
#include <PerformanceTest/PerformanceTestScene.h>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

/// A scene from a file of oracle/scenes, see README.md there. The Rust tests read the same files.
class SceneFile : public PerformanceTestScene
{
	using Line = std::istringstream;

public:
	const char *		GetName() const override									{ return "SceneFile"; }
	uint				GetMaxBodies() const override								{ return mMaxBodies; }
	uint				GetMaxBodyPairs() const override							{ return mMaxBodyPairs; }
	uint				GetMaxContactConstraints() const override					{ return mMaxContactConstraints; }

	bool				Load(const String &inPath) override
	{
		std::ifstream file(inPath.c_str());
		int step = -1;
		for (std::string text; std::getline(file, text);)
		{
			Line line(text.substr(0, text.find('#')));
			std::string word;
			if (!(line >> word))
				continue;
			if (word == "steps")
				mSteps = Get<int>(line);
			else if (word == "threads")
				mMaxThreads = Get<int>(line);
			else if (word == "hashes")
				continue; // For golden.sh
			else if (word == "expect")
			{
				std::string single_precision = Get<std::string>(line), double_precision = Get<std::string>(line);
				mExpect = std::stoull(sizeof(Real) == 4? single_precision : double_precision, nullptr, 16);
			}
			else if (word == "limits")
			{
				mMaxBodies = Get<uint>(line);
				mMaxBodyPairs = Get<uint>(line);
				mMaxContactConstraints = Get<uint>(line);
			}
			else if (word == "position_steps")
				mPositionSteps = Get<uint>(line);
			else if (word == "in_flight_body_pairs")
				mMaxInFlightBodyPairs = Get<int>(line);
			else if (word == "change_contacts")
				mChangeContacts = true;
			else if (word == "step")
				step = Get<int>(line);
			else
			{
				mCommands.push_back({ step, text.substr(0, text.find('#')) });
				continue;
			}
			End(line);
		}
		return file.eof() && mSteps > 0;
	}

	void				StartTest(PhysicsSystem &inSystem, EMotionQuality) override
	{
		PhysicsSettings settings = inSystem.GetPhysicsSettings();
		settings.mNumPositionSteps = mPositionSteps;
		settings.mMaxInFlightBodyPairs = mMaxInFlightBodyPairs;
		inSystem.SetPhysicsSettings(settings);
		Execute(inSystem, -1);
	}

	void				UpdateTest(PhysicsSystem &inSystem, TempAllocator &, float) override
	{
		Execute(inSystem, mStep++);
	}

	int					mSteps = 0;
	int					mMaxThreads = INT_MAX;
	bool				mChangeContacts = false;									///< If the listener changes the settings of contacts
	float				mDeltaTime = 1.0f / 60.0f;
	int					mCollisionSteps = 1;
	uint64				mExpect = 0;												///< Hash of the positions and rotations after the last step, 0 when not known

private:
	/// Counts the collision steps from 0 and changes a body in some of them
	class Listener : public PhysicsStepListener
	{
	public:
		explicit		Listener(const BodyID &inID) : mID(inID)					{ }

		void			OnStep(const PhysicsStepListenerContext &inContext) override
		{
			BodyInterface &bodies = inContext.mPhysicsSystem->GetBodyInterfaceNoLock();
			int step = mStep++;
			if (step % 40 == 10)
				bodies.ActivateBody(mID);
			if (step % 40 == 20)
				bodies.AddTorque(mID, Vec3(100, 200, 300));
			if (step % 40 == 21)
				bodies.AddForce(mID, Vec3(1000, 2000, 0));
		}

	private:
		BodyID			mID;
		int				mStep = 0;
	};

	template <class T>
	static T			Get(Line &ioLine)
	{
		T value;
		if (!(ioLine >> value))
			Fail(ioLine);
		return value;
	}

	static Vec3			GetVec3(Line &ioLine)										{ float x = Get<float>(ioLine), y = Get<float>(ioLine), z = Get<float>(ioLine); return Vec3(x, y, z); }
	static RVec3		GetRVec3(Line &ioLine)										{ Real x = Get<Real>(ioLine), y = Get<Real>(ioLine), z = Get<Real>(ioLine); return RVec3(x, y, z); }
	static Quat			GetQuat(Line &ioLine)										{ float x = Get<float>(ioLine), y = Get<float>(ioLine), z = Get<float>(ioLine), w = Get<float>(ioLine); return Quat(x, y, z, w); }

	static void			End(Line &ioLine)
	{
		std::string rest;
		if (ioLine >> rest)
			Fail(ioLine);
	}

	[[noreturn]] static void Fail(const Line &inLine)
	{
		std::cerr << "Error in line: " << inLine.str() << std::endl;
		exit(1);
	}

	void				Execute(PhysicsSystem &inSystem, int inStep)
	{
		for (const auto &[step, text] : mCommands)
			if (step == inStep)
			{
				Line line(text);
				Execute(inSystem, line);
				End(line);
			}
	}

	void				Execute(PhysicsSystem &ioSystem, Line &ioLine)
	{
		BodyInterface &ioBodies = ioSystem.GetBodyInterface();
		std::string command = Get<std::string>(ioLine);
		if (command == "add")
			return Add(ioBodies, ioLine);
		if (command == "time_step")
		{
			mDeltaTime = Get<float>(ioLine);
			mCollisionSteps = Get<int>(ioLine);
			return;
		}
		if (mConstraints.Execute(ioSystem, mBodies, command, ioLine))
			return;
		size_t index = Get<size_t>(ioLine);
		if (index >= mBodies.size())
			Fail(ioLine);
		BodyID id = mBodies[index];
		if (command == "listener")
		{
			mListeners.push_back(std::make_unique<Listener>(id));
			ioSystem.AddStepListener(mListeners.back().get());
		}
		else if (command == "remove")
			ioBodies.RemoveBody(id);
		else if (command == "destroy")
			ioBodies.DestroyBody(id);
		else if (command == "insert")
			ioBodies.AddBody(id, EActivation::Activate);
		else if (command == "activate")
			ioBodies.ActivateBody(id);
		else if (command == "deactivate")
			ioBodies.DeactivateBody(id);
		else if (command == "velocity")
			ioBodies.SetLinearVelocity(id, GetVec3(ioLine));
		else if (command == "force")
			ioBodies.AddForce(id, GetVec3(ioLine));
		else if (command == "position")
			ioBodies.SetPosition(id, GetRVec3(ioLine), EActivation::Activate);
		else if (command == "move_kinematic")
		{
			RVec3 position = GetRVec3(ioLine);
			Quat rotation = GetQuat(ioLine);
			ioBodies.MoveKinematic(id, position, rotation, 1.0f / 60.0f);
		}
		else
			Fail(ioLine);
	}

	void				Add(BodyInterface &ioBodies, Line &ioLine)
	{
		BodyCreationSettings settings;
		std::string word = Get<std::string>(ioLine);
		if (word == "static")
			settings.mMotionType = EMotionType::Static;
		else if (word == "kinematic")
			settings.mMotionType = EMotionType::Kinematic;
		else if (word != "dynamic")
			Fail(ioLine);
		settings.mObjectLayer = word == "static"? Layers::NON_MOVING : Layers::MOVING;

		word = Get<std::string>(ioLine);
		if (word == "sphere")
			settings.SetShape(new SphereShape(Get<float>(ioLine)));
		else if (word == "box")
		{
			Vec3 half_extent = GetVec3(ioLine);
			settings.SetShape(new BoxShape(half_extent, Get<float>(ioLine)));
		}
		else
			Fail(ioLine);

		RVec3 position = GetRVec3(ioLine), spacing = RVec3::sZero();
		int nx = 1, ny = 1, nz = 1;
		EActivation activation = settings.mMotionType == EMotionType::Static? EActivation::DontActivate : EActivation::Activate;
		while (ioLine >> word)
			if (word == "rotation")
				settings.mRotation = GetQuat(ioLine);
			else if (word == "velocity")
				settings.mLinearVelocity = GetVec3(ioLine);
			else if (word == "angular_velocity")
				settings.mAngularVelocity = GetVec3(ioLine);
			else if (word == "friction")
				settings.mFriction = Get<float>(ioLine);
			else if (word == "restitution")
				settings.mRestitution = Get<float>(ioLine);
			else if (word == "damping")
			{
				settings.mLinearDamping = Get<float>(ioLine);
				settings.mAngularDamping = Get<float>(ioLine);
			}
			else if (word == "gravity_factor")
				settings.mGravityFactor = Get<float>(ioLine);
			else if (word == "dofs")
				settings.mAllowedDOFs = EAllowedDOFs(Get<int>(ioLine));
			else if (word == "sensor")
				settings.mIsSensor = true;
			else if (word == "linear_cast")
				settings.mMotionQuality = EMotionQuality::LinearCast;
			else if (word == "no_sleep")
				settings.mAllowSleeping = false;
			else if (word == "asleep")
				activation = EActivation::DontActivate;
			else if (word == "grid")
			{
				nx = Get<int>(ioLine);
				ny = Get<int>(ioLine);
				nz = Get<int>(ioLine);
				spacing = GetRVec3(ioLine);
			}
			else
				Fail(ioLine);

		for (int x = 0; x < nx; ++x)
			for (int y = 0; y < ny; ++y)
				for (int z = 0; z < nz; ++z)
				{
					settings.mPosition = position + spacing * RVec3(Real(x), Real(y), Real(z));
					settings.mUserData = mBodies.size();
					mBodies.push_back(ioBodies.CreateAndAddBody(settings, activation));
				}
	}

	uint				mMaxBodies = 1024;
	uint				mMaxBodyPairs = 1024;
	uint				mMaxContactConstraints = 1024;
	uint				mPositionSteps = PhysicsSettings().mNumPositionSteps;
	int					mMaxInFlightBodyPairs = PhysicsSettings().mMaxInFlightBodyPairs;
	int					mStep = 0;
	std::vector<std::unique_ptr<Listener>> mListeners;
	std::vector<std::pair<int, std::string>> mCommands;								///< Step before which the command runs (-1 = at the start), text
	std::vector<BodyID>	mBodies;													///< In order of creation; invalid when the system was full
	SceneConstraints	mConstraints;
};
