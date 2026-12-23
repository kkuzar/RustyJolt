// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Vehicle/MotorcycleController.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <sstream>

/// The number of bytes, then the bytes, padded to 4
static void sMotorcycleBytes(Out &o, std::string inBytes)
{
	o(uint32(inBytes.size()));
	inBytes.resize((inBytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < inBytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, inBytes.data() + b, 4);
		o(word);
	}
}

/// The binary state with the hash of the class, which C++ writes in the settings of the constraint
static void sMotorcycleBinary(Out &o, const VehicleControllerSettings &inSettings)
{
	std::ostringstream binary;
	StreamOutWrapper wrapper(binary);
	wrapper.Write(inSettings.GetRTTI()->GetHash());
	inSettings.SaveBinaryState(wrapper);
	sMotorcycleBytes(o, binary.str());
}

static void sMotorcycleSettings(Out &o, const MotorcycleControllerSettings &inSettings)
{
	std::ostringstream text;
	ObjectStreamOut::sWriteObject(text, ObjectStream::EStreamType::Text, inSettings);
	sMotorcycleBytes(o, text.str());
	sMotorcycleBinary(o, inSettings);
}

static MotorcycleControllerSettings sRandomSettings(In &i)
{
	MotorcycleControllerSettings s;
	s.mEngine.mMaxTorque = i.Range(0, 2000);
	s.mTransmission.mClutchStrength = i.Range(1, 100);
	int differentials = i.Int(0, 2);
	for (int d = 0; d < differentials; ++d)
	{
		VehicleDifferentialSettings differential;
		differential.mLeftWheel = i.Int(-1, 1);
		differential.mRightWheel = i.Int(-1, 1);
		differential.mDifferentialRatio = i.Range(0.1f, 10);
		s.mDifferentials.push_back(differential);
	}
	s.mDifferentialLimitedSlipRatio = i.Range(1.1f, 10);
	s.mMaxLeanAngle = i.Range(-2, 2);
	s.mLeanSpringConstant = i.Range(-10, 10000);
	s.mLeanSpringDamping = i.Range(-10, 10000);
	s.mLeanSpringIntegrationCoefficient = i.Range(-10, 10000);
	s.mLeanSpringIntegrationCoefficientDecay = i.Range(-10, 10);
	s.mLeanSmoothingFactor = i.Range(-1, 2);
	return s;
}

/// The wheel base and `GetSettings` of a controller in a vehicle
static void sController(In &i, Out &o)
{
	VehicleConstraintSettings settings;
	settings.mForward = i.Dir();
	int wheels = i.Int(1, 4);
	for (int w = 0; w < wheels; ++w)
	{
		Ref<WheelSettingsWV> wheel = new WheelSettingsWV;
		wheel->mPosition = i.V3(-3, 3);
		wheel->mSuspensionDirection = i.Dir();
		wheel->mSuspensionMaxLength = i.Range(0.3f, 1);
		wheel->mEnableSuspensionForcePoint = i.Int(0, 2) == 0;
		wheel->mSuspensionForcePoint = i.V3(-3, 3);
		settings.mWheels.push_back(wheel.GetPtr());
	}
	Ref<MotorcycleControllerSettings> controller_settings = new MotorcycleControllerSettings(sRandomSettings(i));
	controller_settings->mDifferentials.clear();
	settings.mController = controller_settings;
	Ref<VehicleConstraint> constraint = new VehicleConstraint(Body::sFixedToWorld, settings);
	MotorcycleController *controller = static_cast<MotorcycleController *>(constraint->GetController());
	o(controller->GetWheelBase());

	controller->SetLeanSpringConstant(i.Range(0, 10000));
	controller->SetLeanSpringDamping(i.Range(0, 10000));
	controller->SetLeanSpringIntegrationCoefficient(i.Range(0, 100));
	controller->SetLeanSpringIntegrationCoefficientDecay(i.Range(0, 10));
	controller->SetLeanSmoothingFactor(i.Range(0, 1));
	o(controller->GetLeanSpringConstant(), controller->GetLeanSpringDamping(), controller->GetLeanSpringIntegrationCoefficient(),
		controller->GetLeanSpringIntegrationCoefficientDecay(), controller->GetLeanSmoothingFactor());
	controller->EnableLeanController(i.Int(0, 1) == 0);
	controller->EnableLeanSteeringLimit(i.Int(0, 1) == 0);
	o(controller->IsLeanControllerEnabled(), controller->IsLeanSteeringLimitEnabled());
	sMotorcycleBinary(o, *controller->GetSettings());
}

static Register sVehicleMotorcycle("phys.vehicle_motorcycle_settings", {
	{ "settings", [](In &i, Out &o) {
		sMotorcycleSettings(o, MotorcycleControllerSettings());
		sMotorcycleSettings(o, sRandomSettings(i)); } },
	{ "controller", sController },
});
