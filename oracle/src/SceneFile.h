// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include "SceneConstraints.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/PhysicsStepListener.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <PerformanceTest/Layers.h>
#include <PerformanceTest/PerformanceTestScene.h>
#include "SceneSoftBody.h"
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

class SceneFile;

/// The commands and objects of one kind, in a header of their own, as `SceneGroup` in `tests/common/scene.rs`
class SceneGroup
{
public:
	virtual				~SceneGroup() = default;
	/// Executes a command of this group. False for a command of another one, then the line must not be read
	virtual bool		Execute(const std::string &, SceneFile &, PhysicsSystem &, std::istringstream &)	{ return false; }
	virtual void		BeforeUpdate(PhysicsSystem &, TempAllocator &, float)		{ }
	virtual void		AfterUpdate(PhysicsSystem &)								{ }
	/// Adds the state that is not in SaveState to the hash
	virtual void		UpdateHash(uint64 &) const									{ }
};

/// A scene from a file of oracle/scenes, see README.md there. The Rust tests read the same files.
class SceneFile : public PerformanceTestScene
{
	using Line = std::istringstream;

public:
						SceneFile();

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

	void				UpdateTest(PhysicsSystem &inSystem, TempAllocator &inAllocator, float) override
	{
		Execute(inSystem, mStep++);
		mSoft.Update(inSystem, mDeltaTime);
		for (const auto &group : mGroups)
			group->BeforeUpdate(inSystem, inAllocator, mDeltaTime);
	}

	SoftScene			mSoft;														///< The soft body lines

	void				AfterUpdate(PhysicsSystem &inSystem)
	{
		for (const auto &group : mGroups)
			group->AfterUpdate(inSystem);
	}

	void				UpdateHash(uint64 &ioHash) const override
	{
		for (const auto &group : mGroups)
			group->UpdateHash(ioHash);
	}

	// Before the system goes, which the objects of the groups use
	void				StopTest(PhysicsSystem &) override							{ mGroups.clear(); }

	int					mSteps = 0;
	int					mMaxThreads = INT_MAX;
	bool				mChangeContacts = false;									///< If the listener changes the settings of contacts
	float				mDeltaTime = 1.0f / 60.0f;
	int					mCollisionSteps = 1;
	uint64				mExpect = 0;												///< Hash of the positions and rotations after the last step, 0 when not known

	// The helpers and bodies are public for the groups
	std::vector<BodyID>	mBodies;													///< In order of creation; invalid when the system was full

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

	/// The heights of `mesh_grid` and `height_field`: 5 different ones
	static float		GetHeight(int inX, int inZ, float inHeight)					{ return inHeight * (float((3 * inX + inZ * inZ) % 5) / 4.0f); }

	static Ref<ShapeSettings> GetShapeSettings(Line &ioLine)
	{
		std::string word = Get<std::string>(ioLine);
		// The order in which arguments are evaluated is not defined, so read them first
		float f[4];
		auto floats = [&f, &ioLine](int inCount) { for (int i = 0; i < inCount; ++i) f[i] = Get<float>(ioLine); };
		if (word == "sphere")
			return new SphereShapeSettings(Get<float>(ioLine));
		if (word == "box")
		{
			Vec3 half_extent = GetVec3(ioLine);
			return new BoxShapeSettings(half_extent, Get<float>(ioLine));
		}
		if (word == "capsule")
		{
			floats(2);
			return new CapsuleShapeSettings(f[0], f[1]);
		}
		if (word == "tapered_capsule")
		{
			floats(3);
			return new TaperedCapsuleShapeSettings(f[0], f[1], f[2]);
		}
		if (word == "cylinder")
		{
			floats(3);
			return new CylinderShapeSettings(f[0], f[1], f[2]);
		}
		if (word == "tapered_cylinder")
		{
			floats(4);
			return new TaperedCylinderShapeSettings(f[0], f[1], f[2], f[3]);
		}
		if (word == "hull")
		{
			float convex_radius = Get<float>(ioLine);
			Array<Vec3> points;
			for (int n = Get<int>(ioLine); n > 0; --n)
				points.push_back(GetVec3(ioLine));
			return new ConvexHullShapeSettings(points, convex_radius);
		}
		if (word == "mesh_grid")
		{
			int n = Get<int>(ioLine);
			floats(2);
			VertexList vertices;
			for (int z = 0; z <= n; ++z)
				for (int x = 0; x <= n; ++x)
					vertices.push_back(Float3((float(x) - 0.5f * float(n)) * f[0], GetHeight(x, z, f[1]), (float(z) - 0.5f * float(n)) * f[0]));
			IndexedTriangleList triangles;
			for (int z = 0; z < n; ++z)
				for (int x = 0; x < n; ++x)
				{
					uint32 v = uint32(z * (n + 1) + x), next_row = v + uint32(n) + 1;
					triangles.push_back(IndexedTriangle(v, next_row, next_row + 1));
					triangles.push_back(IndexedTriangle(v, next_row + 1, v + 1));
				}
			return new MeshShapeSettings(vertices, triangles);
		}
		if (word == "height_field")
		{
			int n = Get<int>(ioLine);
			floats(2);
			Array<float> samples;
			for (int z = 0; z < n; ++z)
				for (int x = 0; x < n; ++x)
					samples.push_back(GetHeight(x, z, f[1]));
			float offset = -0.5f * float(n - 1) * f[0];
			Ref<HeightFieldShapeSettings> settings = new HeightFieldShapeSettings(samples.data(), Vec3(offset, 0, offset), Vec3(f[0], 1, f[0]), uint32(n));
			settings->mBlockSize = Get<uint32>(ioLine);
			settings->mBitsPerSample = Get<uint32>(ioLine);
			return settings.GetPtr();
		}
		if (word == "plane")
		{
			Vec3 normal = GetVec3(ioLine);
			floats(2);
			return new PlaneShapeSettings(Plane(normal, f[0]), nullptr, f[1]);
		}
		if (word == "compound")
		{
			word = Get<std::string>(ioLine);
			if (word != "static" && word != "mutable")
				Fail(ioLine);
			Ref<CompoundShapeSettings> settings;
			if (word == "static")
				settings = new StaticCompoundShapeSettings;
			else
				settings = new MutableCompoundShapeSettings;
			int n = Get<int>(ioLine);
			for (int i = 0; i < n; ++i)
			{
				Vec3 position = GetVec3(ioLine);
				Quat rotation = GetQuat(ioLine);
				settings->AddShape(position, rotation, GetShapeSettings(ioLine), uint32(i));
			}
			return settings.GetPtr();
		}
		if (word == "scaled")
		{
			Vec3 scale = GetVec3(ioLine);
			return new ScaledShapeSettings(GetShapeSettings(ioLine), scale);
		}
		if (word == "rotated_translated")
		{
			Vec3 position = GetVec3(ioLine);
			Quat rotation = GetQuat(ioLine);
			return new RotatedTranslatedShapeSettings(position, rotation, GetShapeSettings(ioLine));
		}
		if (word == "offset_center_of_mass")
		{
			Vec3 offset = GetVec3(ioLine);
			return new OffsetCenterOfMassShapeSettings(offset, GetShapeSettings(ioLine));
		}
		Fail(ioLine);
	}

	static ShapeRefC	GetShape(Line &ioLine)
	{
		ShapeSettings::ShapeResult result = GetShapeSettings(ioLine)->Create();
		if (result.HasError())
		{
			std::cerr << result.GetError() << std::endl;
			Fail(ioLine);
		}
		return result.Get();
	}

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
		if (mSoft.Execute(ioSystem, mBodies, command, ioLine) || mConstraints.Execute(ioSystem, mBodies, command, ioLine))
			return;
		for (const auto &group : mGroups)
			if (group->Execute(command, *this, ioSystem, ioLine))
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
		else if (command == "motion")
		{
			std::string motion = Get<std::string>(ioLine);
			if (motion != "static" && motion != "kinematic" && motion != "dynamic")
				Fail(ioLine);
			ioBodies.SetMotionType(id, motion == "static"? EMotionType::Static : motion == "kinematic"? EMotionType::Kinematic : EMotionType::Dynamic, EActivation::Activate);
		}
		else if (command == "move_kinematic")
		{
			RVec3 position = GetRVec3(ioLine);
			Quat rotation = GetQuat(ioLine);
			ioBodies.MoveKinematic(id, position, rotation, 1.0f / 60.0f);
		}
		else if (command.rfind("compound_", 0) == 0)
			EditCompound(ioBodies, id, command, ioLine);
		else
			Fail(ioLine);
	}

	/// Changes a mutable compound and tells the system
	void				EditCompound(BodyInterface &ioBodies, BodyID inID, const std::string &inCommand, Line &ioLine)
	{
		ShapeRefC shape = ioBodies.GetShape(inID);
		if (shape->GetSubType() != EShapeSubType::MutableCompound)
			Fail(ioLine);
		MutableCompoundShape *compound = static_cast<MutableCompoundShape *>(const_cast<Shape *>(shape.GetPtr()));
		Vec3 center_of_mass = compound->GetCenterOfMass();
		if (inCommand == "compound_adjust")
			compound->AdjustCenterOfMass();
		else
		{
			uint index = Get<uint>(ioLine);
			if (inCommand == "compound_remove")
				compound->RemoveShape(index);
			else
			{
				Vec3 position = GetVec3(ioLine);
				Quat rotation = GetQuat(ioLine);
				if (inCommand == "compound_add")
					compound->AddShape(position, rotation, GetShape(ioLine), 0, index);
				else if (inCommand == "compound_modify")
					compound->ModifyShape(index, position, rotation);
				else if (inCommand == "compound_replace")
					compound->ModifyShape(index, position, rotation, GetShape(ioLine));
				else
					Fail(ioLine);
			}
		}
		ioBodies.NotifyShapeChanged(inID, center_of_mass, true, EActivation::Activate);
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

		settings.SetShape(GetShape(ioLine));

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
	SceneConstraints	mConstraints;
	std::vector<std::unique_ptr<SceneGroup>> mGroups;
};

#include "SceneCharacter.h"
#include "SceneCharacterVirtual.h"
#include "SceneRagdoll.h"
#include "SceneVehicle.h"
#include "SceneVehicleMotorcycle.h"
#include "SceneVehicleTracked.h"
#include "SceneVehicleWheeled.h"

inline SceneFile::SceneFile()
{
	mGroups.push_back(std::make_unique<SceneCharacter>());
	mGroups.push_back(std::make_unique<SceneCharacterVirtual>());
	mGroups.push_back(std::make_unique<SceneRagdoll>());
	mGroups.push_back(std::make_unique<SceneVehicle>());
}
