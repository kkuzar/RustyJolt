// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// What vehicles draw after some steps on a floor, and the RPM meter alone, as `tests/golden/draw_vehicles.rs`

#include "DrawLogger.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Vehicle/MotorcycleController.h>
#include <Jolt/Physics/Vehicle/TrackedVehicleController.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>

namespace { // Other files have types and functions with these names

struct Layers final : BroadPhaseLayerInterface
{
	uint			GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer	GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *	GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

enum EKind { Wheeled, Motorcycle, Tracked };

void sWheel(In &i, int inIndex, EKind inKind, WheelSettings &outWheel)
{
	float x = inKind == Motorcycle? 0.0f : inIndex % 2 == 0? 0.9f : -0.9f;
	outWheel.mPosition = Vec3(x, -0.2f, inIndex < (inKind == Motorcycle? 1 : 2)? 1.4f : -1.4f) + i.V3(-0.1f, 0.1f);
	outWheel.mSuspensionDirection = (Vec3(0, -1, 0) + i.V3(-0.2f, 0.2f)).Normalized();
	outWheel.mSteeringAxis = (Vec3(0, 1, 0) + i.V3(-0.2f, 0.2f)).Normalized();
	outWheel.mSuspensionMinLength = i.Range(0.1f, 0.3f);
	outWheel.mSuspensionMaxLength = outWheel.mSuspensionMinLength + (i.Int(0, 3) == 0? 0.0f : i.Range(0.0f, 0.4f)); // Without a contact it can be equal to the minimum
	outWheel.mRadius = i.Range(0.2f, 0.5f);
	outWheel.mWidth = i.Range(0.05f, 0.4f);
}

void sEngine(In &i, VehicleEngineSettings &outEngine, VehicleTransmissionSettings &outTransmission)
{
	outEngine.mMinRPM = i.Range(200, 1000);
	outEngine.mMaxRPM = i.Range(5000, 9000);
	outTransmission.mMode = i.Int(0, 1) == 0? ETransmissionMode::Manual : ETransmissionMode::Auto;
	outTransmission.mShiftDownRPM = i.Range(1000, 2500);
	outTransmission.mShiftUpRPM = i.Range(3000, 4900);
}

/// The gear, the meter and sometimes another RPM after the steps
template <class Controller>
void sState(In &i, Controller &ioController)
{
	if (i.Int(0, 1) == 0)
	{
		Vec3 position = i.V3(-2, 2);
		ioController.SetRPMMeter(position, i.Range(0.2f, 2));
	}
	if (i.Int(0, 1) == 0)
		ioController.GetEngine().SetCurrentRPM(i.Range(0, 9000));
}

template <EKind Kind>
void sDraw(In &i, Out &o)
{
	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter object_pairs;
	PhysicsSystem system;
	system.Init(4, 0, 16, 16, layers, object_vs_broad_phase, object_pairs);
	BodyInterface &bodies = system.GetBodyInterface();

	Vec3 base = i.V3(-20, 20);
	float tilt_x = i.Range(-0.1f, 0.1f), tilt_y = i.Range(-0.5f, 0.5f), tilt_z = i.Range(-0.1f, 0.1f);
	Quat tilt = Quat(tilt_x, tilt_y, tilt_z, 1.0f).Normalized();
	Vec3 center = i.V3(-0.2f, 0.2f);
	Vec3 velocity = i.V3(-5, 5);
	bodies.CreateAndAddBody(BodyCreationSettings(new BoxShape(Vec3(50, 1, 50)), RVec3(base - Vec3(0, 2, 0)), Quat::sIdentity(), EMotionType::Static, 0), EActivation::DontActivate);
	BodyCreationSettings body_settings(new OffsetCenterOfMassShape(new BoxShape(Vec3(Kind == Motorcycle? 0.2f : 0.9f, 0.2f, 1.5f)), center), RVec3(base), tilt, EMotionType::Dynamic, 0);
	body_settings.mLinearVelocity = velocity;
	Body *body = bodies.CreateBody(body_settings);
	bodies.AddBody(body->GetID(), EActivation::Activate);

	VehicleConstraintSettings settings;
	settings.mDrawConstraintSize = i.Range(0.1f, 2);
	for (int w = 0; w < (Kind == Motorcycle? 2 : 4); ++w)
	{
		WheelSettings *wheel;
		if constexpr (Kind == Tracked)
			wheel = new WheelSettingsTV;
		else
			wheel = new WheelSettingsWV;
		sWheel(i, w, Kind, *wheel);
		settings.mWheels.push_back(wheel);
	}
	if constexpr (Kind == Tracked)
	{
		TrackedVehicleControllerSettings *controller = new TrackedVehicleControllerSettings;
		sEngine(i, controller->mEngine, controller->mTransmission);
		for (uint t = 0; t < 2; ++t)
		{
			controller->mTracks[t].mWheels = { t, t + 2 };
			controller->mTracks[t].mDrivenWheel = t + 2 * uint(i.Int(0, 1));
		}
		settings.mController = controller;
	}
	else
	{
		WheeledVehicleControllerSettings *controller = Kind == Motorcycle? new MotorcycleControllerSettings : new WheeledVehicleControllerSettings;
		sEngine(i, controller->mEngine, controller->mTransmission);
		controller->mDifferentials.resize(1);
		controller->mDifferentials[0].mLeftWheel = Kind == Motorcycle? -1 : 0;
		controller->mDifferentials[0].mRightWheel = 1;
		settings.mController = controller;
	}
	Ref<VehicleConstraint> vehicle = new VehicleConstraint(*body, settings);
	vehicle->SetVehicleCollisionTester(new VehicleCollisionTesterRay(0));
	system.AddConstraint(vehicle);
	system.AddStepListener(vehicle);

	float forward = i.Range(-1, 1), a = i.Range(-1, 1), b = i.Range(Kind == Tracked? -1.0f : 0.0f, 1), brake = i.Int(0, 2) == 0? i.Range(0, 1) : 0.0f;
	int gear = i.Int(-1, 3);
	float clutch = i.Range(0, 1);
	auto drive = [&](auto &ioController) {
		ioController.SetDriverInput(forward, a, b, brake);
		ioController.GetTransmission().Set(gear, clutch);
	};
	VehicleController *controller = vehicle->GetController();
	if constexpr (Kind == Tracked)
		drive(static_cast<TrackedVehicleController &>(*controller));
	else
		drive(static_cast<WheeledVehicleController &>(*controller));

	TempAllocatorMalloc allocator;
	JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
	for (int n = i.Int(0, 40); n > 0; --n)
		system.Update(1.0f / 60.0f, 1, &allocator, &jobs);

	if constexpr (Kind == Tracked)
		sState(i, static_cast<TrackedVehicleController &>(*controller));
	else
		sState(i, static_cast<WheeledVehicleController &>(*controller));
	DrawLogger logger;
	vehicle->DrawConstraint(&logger);
	vehicle->DrawConstraintLimits(&logger);
	logger.Result(o);
	for (const Wheel *wheel : vehicle->GetWheels())
		o(wheel->GetAngularVelocity(), wheel->GetRotationAngle(), wheel->GetSuspensionLength());
	system.RemoveStepListener(vehicle);
}

void sMeter(In &i, Out &o)
{
	VehicleEngineSettings settings;
	settings.mMinRPM = i.Range(0, 1500);
	settings.mMaxRPM = i.Range(1500, 9000);
	VehicleEngine engine;
	static_cast<VehicleEngineSettings &>(engine) = settings;
	float down = i.Range(0, 9000), up = i.Range(0, 9000);
	switch (i.Int(0, 3)) // Also equal to a border
	{
	case 0:		engine.SetCurrentRPM(down); break;
	case 1:		engine.SetCurrentRPM(up); break;
	default:	engine.SetCurrentRPM(i.Range(0, 9000)); break;
	}
	Vec3 position = i.V3(-10, 10);
	Vec3 forward = i.Dir();
	DrawLogger logger;
	engine.DrawRPM(&logger, RVec3(position), forward, forward.GetNormalizedPerpendicular(), i.Range(0.1f, 3), down, up);
	logger.Result(o);
	o(engine.ConvertRPMToAngle(down));
}

Register sRegister("phys.draw_vehicles", { { "meter", sMeter }, { "wheeled", sDraw<Wheeled> }, { "motorcycle", sDraw<Motorcycle> }, { "tracked", sDraw<Tracked> } });

} // namespace
