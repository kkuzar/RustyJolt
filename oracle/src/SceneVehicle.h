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

/// A controller without engine, as in `tests/common/scene_vehicle.rs`: the wheels hold the vehicle sideways and brake
class FreeVehicleControllerSettings : public VehicleControllerSettings
{
public:
	virtual void		SaveBinaryState(StreamOut &) const override					{ }
	virtual VehicleController *ConstructController(VehicleConstraint &inConstraint) const override;

protected:
	virtual void		RestoreBinaryState(StreamIn &) override						{ }
};

class FreeVehicleController : public VehicleController
{
public:
	explicit			FreeVehicleController(VehicleConstraint &inConstraint) : VehicleController(inConstraint) { }

	virtual Ref<VehicleControllerSettings> GetSettings() const override				{ return new FreeVehicleControllerSettings; }

#ifdef JPH_DEBUG_RENDERER
	virtual void		Draw(DebugRenderer *) const override						{ }
#endif // JPH_DEBUG_RENDERER

	float				mBrake = 0.0f;

private:
	virtual Wheel *		ConstructWheel(const WheelSettings &inWheel) const override	{ return new Wheel(inWheel); }
	virtual bool		AllowSleep() const override									{ return true; }

	virtual void		PreCollide(float inDeltaTime, PhysicsSystem &) override
	{
		for (Wheel *w : mConstraint.GetWheels())
			w->SetRotationAngle(fmod(w->GetRotationAngle() + w->GetAngularVelocity() * inDeltaTime, 2.0f * JPH_PI));
	}

	virtual void		PostCollide(float, PhysicsSystem &inSystem) override
	{
		mFriction.resize(mConstraint.GetWheels().size(), { 0.0f, 0.0f });
		for (uint i = 0; i < mFriction.size(); ++i)
		{
			const Wheel *w = mConstraint.GetWheel(i);
			if (const Body *body = inSystem.GetBodyLockInterfaceNoLock().TryGetBody(w->GetContactBodyID()))
			{
				float longitudinal = 1.0f, lateral = 1.0f;
				mConstraint.GetCombineFriction()(i, longitudinal, lateral, *body, w->GetContactSubShapeID());
				mFriction[i] = { longitudinal, lateral };
			}
		}
	}

	virtual bool		SolveLongitudinalAndLateralConstraints(float) override
	{
		bool impulse = false;
		for (uint i = 0; i < mFriction.size(); ++i)
		{
			Wheel *w = mConstraint.GetWheel(i);
			if (w->HasContact())
			{
				float max_lateral = mFriction[i].second * w->GetSuspensionLambda();
				impulse |= w->SolveLateralConstraintPart(mConstraint, -max_lateral, max_lateral);
				float max_longitudinal = mBrake * mFriction[i].first * w->GetSuspensionLambda();
				impulse |= w->SolveLongitudinalConstraintPart(mConstraint, -max_longitudinal, max_longitudinal);
			}
		}
		return impulse;
	}

	virtual void		SaveState(StateRecorder &inStream) const override			{ inStream.Write(mBrake); }
	virtual void		RestoreState(StateRecorder &inStream) override				{ inStream.Read(mBrake); }

	std::vector<std::pair<float, float>> mFriction;									///< Longitudinal and lateral friction of each wheel
};

inline VehicleController *FreeVehicleControllerSettings::ConstructController(VehicleConstraint &inConstraint) const
{
	return new FreeVehicleController(inConstraint);
}

/// C++ saves the contact position, normal and lateral axis of a wheel that never had a contact and does not set them, so
/// that the hashes of the state would be of any memory. Rust has zero there
struct WheelAccess : Wheel
{
	static void			sZero(Wheel &ioWheel)
	{
		ioWheel.*&WheelAccess::mContactPosition = RVec3::sZero();
		ioWheel.*&WheelAccess::mContactNormal = Vec3::sZero();
		ioWheel.*&WheelAccess::mContactLateral = Vec3::sZero();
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
			else if (word == "own_ray")
			{
				static const BodyFilter all;
				tester = new VehicleCollisionTesterRay(ObjectLayer(SceneFile::Get<uint>(ioLine)));
				tester->SetBodyFilter(&all);
			}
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
		for (Wheel *wheel : vehicle->GetWheels())
			WheelAccess::sZero(*wheel);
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

inline Ref<VehicleControllerSettings> SceneVehicle::FreeSettings(const std::vector<SceneWheel> &inWheels, const std::vector<std::string> &, Array<Ref<WheelSettings>> &outWheels)
{
	for (const SceneWheel &wheel : inWheels)
	{
		Ref<WheelSettings> settings = new WheelSettings;
		wheel.Apply(*settings);
		outWheels.push_back(settings);
	}
	return new FreeVehicleControllerSettings;
}

inline void SceneVehicle::FreeInput(VehicleConstraint &inVehicle, std::istringstream &ioLine)
{
	float angular_velocity = SceneFile::Get<float>(ioLine), steer = SceneFile::Get<float>(ioLine), brake = SceneFile::Get<float>(ioLine);
	for (uint i = 0; i < inVehicle.GetWheels().size(); ++i)
	{
		inVehicle.GetWheel(i)->SetAngularVelocity(angular_velocity);
		if (i < 2)
			inVehicle.GetWheel(i)->SetSteerAngle(steer);
	}
	static_cast<FreeVehicleController *>(inVehicle.GetController())->mBrake = brake;
}
