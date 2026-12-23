// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <Jolt/Physics/Vehicle/TrackedVehicleController.h>
#include <sstream>

/// The number of bytes, then the bytes, padded to 4
static void sBytes(Out &o, std::string inBytes)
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

/// The ObjectStream text and the binary state of settings. The binary state of controller settings has their hash, which
/// C++ writes in VehicleConstraintSettings
template <class T>
static void sSettings(Out &o, const T &inSettings, uint32 inHash = 0)
{
	std::ostringstream text;
	ObjectStreamOut::sWriteObject(text, ObjectStream::EStreamType::Text, inSettings);
	sBytes(o, text.str());
	std::ostringstream binary;
	StreamOutWrapper wrapper(binary);
	if (inHash != 0)
		wrapper.Write(inHash);
	inSettings.SaveBinaryState(wrapper);
	sBytes(o, binary.str());
}

static void sControllerSettings(Out &o, const TrackedVehicleControllerSettings &inSettings)
{
	sSettings(o, inSettings, inSettings.GetRTTI()->GetHash());
}

static TrackedVehicleControllerSettings sDefault()
{
	TrackedVehicleControllerSettings s;
	for (VehicleTrackSettings &t : s.mTracks)
		t.mDrivenWheel = 0; // Has no default in C++
	return s;
}

/// Settings from random numbers that the constructor of the controller allows
static TrackedVehicleControllerSettings sRandom(In &i)
{
	TrackedVehicleControllerSettings s;
	s.mEngine.mMaxTorque = i.Range(0, 2000);
	s.mEngine.mMinRPM = i.Range(0, 2000);
	s.mEngine.mMaxRPM = i.Range(6000, 8000);
	s.mEngine.mInertia = i.Range(0.05f, 3);
	s.mEngine.mAngularDamping = i.Range(0, 1);
	s.mTransmission.mMode = i.Int(0, 1) == 0? ETransmissionMode::Manual : ETransmissionMode::Auto;
	s.mTransmission.mGearRatios = { i.Range(0.1f, 5) };
	s.mTransmission.mReverseGearRatios = { i.Range(-5, -0.1f), i.Range(-5, -0.1f) };
	s.mTransmission.mSwitchTime = i.Range(0, 1);
	s.mTransmission.mClutchReleaseTime = i.Range(0, 1);
	s.mTransmission.mSwitchLatency = i.Range(0, 1);
	s.mTransmission.mShiftUpRPM = i.Range(3000, 5000);
	s.mTransmission.mShiftDownRPM = i.Range(1200, 2900);
	s.mTransmission.mClutchStrength = i.Range(0, 100);
	for (VehicleTrackSettings &t : s.mTracks)
	{
		t.mDrivenWheel = uint(i.Int(0, 3));
		t.mWheels.clear();
		int wheels = i.Int(0, 4);
		for (int w = 0; w < wheels; ++w)
			t.mWheels.push_back(uint(i.Int(0, 3)));
		t.mInertia = i.Range(0.1f, 100);
		t.mAngularDamping = i.Range(0, 1);
		t.mMaxBrakeTorque = i.Range(0, 1.0e5f);
		t.mDifferentialRatio = i.Range(0.1f, 10);
	}
	return s;
}

static void sController(In &i, Out &o)
{
	TrackedVehicleControllerSettings *settings = new TrackedVehicleControllerSettings(sRandom(i));
	// Each of the 4 wheels is in a track
	for (uint w = 0; w < 4; ++w)
		settings->mTracks[i.Int(0, 1)].mWheels.push_back(w);
	sControllerSettings(o, *settings);

	VehicleConstraintSettings vehicle;
	vehicle.mController = settings;
	for (int w = 0; w < 4; ++w)
		vehicle.mWheels.push_back(new WheelSettingsTV);
	VehicleConstraint constraint(Body::sFixedToWorld, vehicle);
	const VehicleController *controller = constraint.GetController();
	sControllerSettings(o, *static_cast<const TrackedVehicleControllerSettings *>(controller->GetSettings().GetPtr()));

	// SaveState is protected
	struct Access : TrackedVehicleController { using TrackedVehicleController::SaveState; };
	StateRecorderImpl recorder;
	(static_cast<const TrackedVehicleController *>(controller)->*(&Access::SaveState))(recorder);
	sBytes(o, recorder.GetData());
}

static Register sVehicleTracked("phys.vehicle_tracked_settings", {
	{ "wheel", [](In &i, Out &o) {
		WheelSettingsTV s;
		sSettings(o, s);
		s.mPosition = i.V3(-10, 10);
		s.mRadius = i.Range(0.01f, 2);
		s.mLongitudinalFriction = i.Range(-10, 10);
		s.mLateralFriction = i.Range(-10, 10);
		sSettings(o, s); } },
	{ "settings", [](In &i, Out &o) {
		sControllerSettings(o, sDefault());
		sControllerSettings(o, sRandom(i)); } },
	{ "controller", sController },
});
