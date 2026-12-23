// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleController.h>

/// What the command `wheel` has: the common settings as words and the words for the controller after `--`
struct SceneWheel
{
	std::string			mCommon;
	std::string			mWords;

	/// Sets the common values of the settings of a wheel of any class
	void				Apply(WheelSettings &ioSettings) const
	{
		std::istringstream line(mCommon);
		ioSettings.mPosition = SceneFile::GetVec3(line);
		for (std::string word; line >> word;)
			if (word == "direction")
				ioSettings.mSuspensionDirection = SceneFile::GetVec3(line);
			else if (word == "steering_axis")
				ioSettings.mSteeringAxis = SceneFile::GetVec3(line);
			else if (word == "up")
				ioSettings.mWheelUp = SceneFile::GetVec3(line);
			else if (word == "forward")
				ioSettings.mWheelForward = SceneFile::GetVec3(line);
			else if (word == "force_point")
			{
				ioSettings.mSuspensionForcePoint = SceneFile::GetVec3(line);
				ioSettings.mEnableSuspensionForcePoint = true;
			}
			else if (word == "suspension")
			{
				ioSettings.mSuspensionMinLength = SceneFile::Get<float>(line);
				ioSettings.mSuspensionMaxLength = SceneFile::Get<float>(line);
				ioSettings.mSuspensionPreloadLength = SceneFile::Get<float>(line);
			}
			else if (word == "radius")
				ioSettings.mRadius = SceneFile::Get<float>(line);
			else if (word == "width")
				ioSettings.mWidth = SceneFile::Get<float>(line);
			else if (word == "frequency" || word == "stiffness" || word == "mass_stiffness")
			{
				ioSettings.mSuspensionSpring.mMode = word == "frequency"? ESpringMode::FrequencyAndDamping
					: word == "stiffness"? ESpringMode::StiffnessAndDamping : ESpringMode::MassNormalizedStiffnessAndDamping;
				ioSettings.mSuspensionSpring.mFrequency = SceneFile::Get<float>(line);
				ioSettings.mSuspensionSpring.mDamping = SceneFile::Get<float>(line);
			}
			else
				SceneFile::Fail(line);
	}
};

/// The scene commands of vehicles, as `tests/common/scene_vehicle.rs`, which describes them. SceneFile.h includes it
class SceneVehicle : public SceneGroup
{
public:
	virtual bool		Execute(const std::string &inCommand, SceneFile &ioScene, PhysicsSystem &ioSystem, std::istringstream &ioLine) override
	{
		if (inCommand == "wheel")
		{
			std::string rest;
			std::getline(ioLine, rest);
			size_t split = rest.find("--");
			mWheels.push_back({ rest.substr(0, split), split == std::string::npos? std::string() : rest.substr(split + 2) });
			ioLine.clear();
		}
		else if (inCommand == "anti_roll")
		{
			VehicleAntiRollBar bar;
			bar.mLeftWheel = SceneFile::Get<int>(ioLine);
			bar.mRightWheel = SceneFile::Get<int>(ioLine);
			bar.mStiffness = SceneFile::Get<float>(ioLine);
			mAntiRollBars.push_back(bar);
		}
		else if (inCommand == "controller")
		{
			std::string rest;
			std::getline(ioLine, rest);
			mLines.push_back(rest);
			ioLine.clear();
		}
		else if (inCommand == "vehicle")
			Add(ioScene, ioSystem, ioLine);
		else if (inCommand == "vehicle_input")
		{
			auto &[vehicle, kind] = Get(ioLine);
			if (kind == "wheeled")
				WheeledInput(*vehicle, ioLine);
			else if (kind == "motorcycle")
				MotorcycleInput(*vehicle, ioLine);
			else if (kind == "tracked")
				TrackedInput(*vehicle, ioLine);
			else
				FreeInput(*vehicle, ioLine);
		}
		else if (inCommand == "vehicle_gravity")
		{
			VehicleConstraint &vehicle = *Get(ioLine).first;
			std::istringstream rest(ioLine.str().substr(size_t(ioLine.tellg())));
			std::string word;
			rest >> word;
			if (word == "reset")
			{
				ioLine >> word;
				vehicle.ResetGravityOverride();
			}
			else
				vehicle.OverrideGravity(SceneFile::GetVec3(ioLine));
		}
		else if (inCommand == "remove_vehicle")
		{
			VehicleConstraint *vehicle = Get(ioLine).first;
			ioSystem.RemoveStepListener(vehicle);
			ioSystem.RemoveConstraint(vehicle);
		}
		else
			return false;
		return true;
	}

private:
	std::pair<Ref<VehicleConstraint>, std::string> &Get(std::istringstream &ioLine)
	{
		size_t index = SceneFile::Get<size_t>(ioLine);
		if (index >= mVehicles.size())
			SceneFile::Fail(ioLine);
		return mVehicles[index];
	}

	void				Add(SceneFile &ioScene, PhysicsSystem &ioSystem, std::istringstream &ioLine)
	{
		size_t body = SceneFile::Get<size_t>(ioLine);
		std::string kind = SceneFile::Get<std::string>(ioLine);
		VehicleConstraintSettings settings;
		if (kind == "wheeled")
			settings.mController = WheeledSettings(mWheels, mLines, settings.mWheels);
		else if (kind == "motorcycle")
			settings.mController = MotorcycleSettings(mWheels, mLines, settings.mWheels);
		else if (kind == "tracked")
			settings.mController = TrackedSettings(mWheels, mLines, settings.mWheels);
		else if (kind == "free")
			settings.mController = FreeSettings(mWheels, mLines, settings.mWheels);
		else
			SceneFile::Fail(ioLine);
		settings.mAntiRollBars = mAntiRollBars;
		mWheels.clear();
		mLines.clear();
		mAntiRollBars.clear();

		Ref<VehicleCollisionTester> tester;
		uint every_active = 1, every_inactive = 1;
		for (std::string word; ioLine >> word;)
			if (word == "ray")
				tester = new VehicleCollisionTesterRay(ObjectLayer(SceneFile::Get<uint>(ioLine)));
			else if (word == "sphere" || word == "cylinder")
			{
				ObjectLayer layer = ObjectLayer(SceneFile::Get<uint>(ioLine));
				float size = SceneFile::Get<float>(ioLine);
				if (word == "sphere")
					tester = new VehicleCollisionTesterCastSphere(layer, size);
				else
					tester = new VehicleCollisionTesterCastCylinder(layer, size);
			}
			else if (word == "vehicle_up")
				settings.mUp = SceneFile::GetVec3(ioLine);
			else if (word == "vehicle_forward")
				settings.mForward = SceneFile::GetVec3(ioLine);
			else if (word == "max_pitch_roll")
				settings.mMaxPitchRollAngle = SceneFile::Get<float>(ioLine);
			else if (word == "every")
			{
				every_active = SceneFile::Get<uint>(ioLine);
				every_inactive = SceneFile::Get<uint>(ioLine);
			}
			else
				SceneFile::Fail(ioLine);
		ioLine.clear();
		if (tester == nullptr)
			SceneFile::Fail(ioLine);

		Ref<VehicleConstraint> vehicle;
		{
			BodyLockWrite lock(ioSystem.GetBodyLockInterface(), ioScene.mBodies.at(body));
			vehicle = new VehicleConstraint(lock.GetBody(), settings);
		}
		vehicle->SetVehicleCollisionTester(tester);
		vehicle->SetNumStepsBetweenCollisionTestActive(every_active);
		vehicle->SetNumStepsBetweenCollisionTestInactive(every_inactive);
		ioSystem.AddConstraint(vehicle);
		ioSystem.AddStepListener(vehicle);
		mVehicles.push_back({ vehicle, kind });
	}

	// The hooks of the controllers. `inWheels` are the commands `wheel`, `inLines` the words of the commands `controller`.
	// The settings of the wheels go to `outWheels`. The input functions read the rest of the command `vehicle_input`
	static Ref<VehicleControllerSettings> FreeSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &inLines, Array<Ref<WheelSettings>> &outWheels);
	static void			FreeInput(VehicleConstraint &inVehicle, std::istringstream &ioLine);
	static Ref<VehicleControllerSettings> WheeledSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &inLines, Array<Ref<WheelSettings>> &outWheels);
	static void			WheeledInput(VehicleConstraint &inVehicle, std::istringstream &ioLine);
	static Ref<VehicleControllerSettings> MotorcycleSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &inLines, Array<Ref<WheelSettings>> &outWheels);
	static void			MotorcycleInput(VehicleConstraint &inVehicle, std::istringstream &ioLine);
	static Ref<VehicleControllerSettings> TrackedSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &inLines, Array<Ref<WheelSettings>> &outWheels);
	static void			TrackedInput(VehicleConstraint &inVehicle, std::istringstream &ioLine);

	std::vector<SceneWheel> mWheels;
	VehicleAntiRollBars	mAntiRollBars;
	std::vector<std::string> mLines;
	std::vector<std::pair<Ref<VehicleConstraint>, std::string>> mVehicles;
};

inline Ref<VehicleControllerSettings> SceneVehicle::FreeSettings(const std::vector<SceneWheel> &, const std::vector<std::string> &, Array<Ref<WheelSettings>> &)
{
	std::cerr << "No free controller yet" << std::endl;
	exit(1);
}

inline void SceneVehicle::FreeInput(VehicleConstraint &, std::istringstream &)
{
}
