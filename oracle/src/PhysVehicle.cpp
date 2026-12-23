// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/ObjectStream/TypeDeclarations.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleController.h>
#include <PerformanceTest/Layers.h>
#include <sstream>

/// A controller with one value in its settings and no function, as in `golden/vehicle.rs`
class GoldenVehicleControllerSettings : public VehicleControllerSettings
{
	JPH_DECLARE_SERIALIZABLE_VIRTUAL(JPH_NO_EXPORT, GoldenVehicleControllerSettings)

public:
	virtual void		SaveBinaryState(StreamOut &inStream) const override		{ inStream.Write(mValue); }
	virtual VehicleController *ConstructController(VehicleConstraint &inConstraint) const override;

	float				mValue = 0.0f;

protected:
	virtual void		RestoreBinaryState(StreamIn &inStream) override			{ inStream.Read(mValue); }
};

JPH_IMPLEMENT_SERIALIZABLE_VIRTUAL(GoldenVehicleControllerSettings)
{
	JPH_ADD_BASE_CLASS(GoldenVehicleControllerSettings, VehicleControllerSettings)

	JPH_ADD_ATTRIBUTE(GoldenVehicleControllerSettings, mValue)
}

class GoldenVehicleController : public VehicleController
{
public:
						GoldenVehicleController(VehicleConstraint &inConstraint, float inValue) : VehicleController(inConstraint), mValue(inValue) { }

	virtual Ref<VehicleControllerSettings> GetSettings() const override
	{
		GoldenVehicleControllerSettings *settings = new GoldenVehicleControllerSettings;
		settings->mValue = mValue;
		return settings;
	}

#ifdef JPH_DEBUG_RENDERER
	virtual void		Draw(DebugRenderer *) const override					{ }
#endif // JPH_DEBUG_RENDERER

private:
	virtual Wheel *		ConstructWheel(const WheelSettings &inWheel) const override	{ return new Wheel(inWheel); }
	virtual bool		AllowSleep() const override								{ return true; }
	virtual void		PreCollide(float, PhysicsSystem &) override				{ }
	virtual void		PostCollide(float, PhysicsSystem &) override			{ }
	virtual bool		SolveLongitudinalAndLateralConstraints(float) override	{ return false; }
	virtual void		SaveState(StateRecorder &inStream) const override		{ inStream.Write(mValue); }
	virtual void		RestoreState(StateRecorder &inStream) override			{ inStream.Read(mValue); }

	float				mValue;
};

VehicleController *GoldenVehicleControllerSettings::ConstructController(VehicleConstraint &inConstraint) const
{
	return new GoldenVehicleController(inConstraint, mValue);
}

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

static void sBinary(Out &o, const ConstraintSettings &inSettings)
{
	std::ostringstream binary;
	StreamOutWrapper wrapper(binary);
	inSettings.SaveBinaryState(wrapper);
	sBytes(o, binary.str());
}

static Ref<WheelSettings> sWheel(In &i)
{
	Ref<WheelSettings> s = new WheelSettings;
	s->mPosition = i.V3(-3, 3);
	s->mSuspensionForcePoint = i.V3(-3, 3);
	s->mSuspensionDirection = i.Dir();
	s->mSteeringAxis = i.Dir();
	s->mWheelUp = i.Dir();
	s->mWheelForward = i.Dir();
	s->mSuspensionMinLength = i.Range(0, 0.5f);
	s->mSuspensionMaxLength = s->mSuspensionMinLength + i.Range(0, 0.5f);
	s->mSuspensionPreloadLength = i.Range(0, 0.3f);
	s->mSuspensionSpring.mMode = ESpringMode(i.Int(0, 2));
	s->mSuspensionSpring.mFrequency = i.Range(0.1f, 5);
	s->mSuspensionSpring.mDamping = i.Range(0, 1);
	s->mRadius = i.Range(0.1f, 1);
	s->mWidth = i.Range(0, 0.5f);
	s->mEnableSuspensionForcePoint = i.Int(0, 1) != 0;
	return s;
}

static void sSettings(In &i, Out &o)
{
	VehicleConstraintSettings s;
	s.mEnabled = i.Int(0, 1) != 0;
	s.mConstraintPriority = i.Bits();
	s.mNumVelocityStepsOverride = i.Int(0, 255);
	s.mNumPositionStepsOverride = i.Int(0, 255);
	s.mDrawConstraintSize = i.Range(0, 10);
	s.mUserData = i.Bits();
	s.mUp = i.Dir();
	s.mForward = i.Dir();
	s.mMaxPitchRollAngle = i.Range(0, 4);
	for (int n = i.Int(0, 3); n > 0; --n)
		s.mWheels.push_back(sWheel(i));
	for (int n = i.Int(0, 3); n > 0; --n)
	{
		VehicleAntiRollBar bar;
		bar.mLeftWheel = int(i.Bits());
		bar.mRightWheel = int(i.Bits());
		bar.mStiffness = i.Range(0, 1.0e5f);
		s.mAntiRollBars.push_back(bar);
	}
	Ref<GoldenVehicleControllerSettings> controller = new GoldenVehicleControllerSettings;
	controller->mValue = i.Range(-10, 10);
	s.mController = controller;

	std::ostringstream text;
	ObjectStreamOut::sWriteObject(text, ObjectStream::EStreamType::Text, s);
	sBytes(o, text.str());
	sBinary(o, s);
}

static void sWheelBasis(In &i, Out &o)
{
	BPLayerInterfaceImpl layers;
	BodyManager bodies;
	bodies.Init(1024, 0, layers);
	uint32 index = uint32(i.Int(0, 1023));
	Vec3 position = i.V3(-100, 100);
	Quat rotation = i.Rot();
	Body *body = bodies.AllocateBody(BodyCreationSettings(new SphereShape(1.0f), RVec3(position), rotation, EMotionType::Dynamic, Layers::MOVING));
	if (!bodies.AddBodyWithCustomID(body, BodyID(index)))
		return;

	{
		VehicleConstraintSettings s;
		s.mWheels.push_back(sWheel(i));
		s.mWheels.push_back(sWheel(i));
		s.mUp = i.Dir();
		s.mForward = i.Dir();
		s.mMaxPitchRollAngle = i.Range(-1, 4);
		GoldenVehicleControllerSettings *controller = new GoldenVehicleControllerSettings;
		controller->mValue = i.Range(-10, 10);
		s.mController = controller;
		Ref<VehicleConstraint> vehicle = new VehicleConstraint(*body, s);
		o(vehicle->GetMaxPitchRollAngle());
		for (uint w = 0; w < 2; ++w)
		{
			Wheel *wheel = vehicle->GetWheel(w);
			wheel->SetSteerAngle(i.Range(-4, 4));
			wheel->SetRotationAngle(i.Range(-7, 7));
			Vec3 right = i.Dir(), up = i.Dir();
			Vec3 basis_forward, basis_up, basis_right;
			vehicle->GetWheelLocalBasis(wheel, basis_forward, basis_up, basis_right);
			o(basis_forward, basis_up, basis_right, wheel->GetSuspensionLength());
			o(vehicle->GetWheelLocalTransform(w, right, up));
			o(vehicle->GetWheelWorldTransform(w, right, up));
		}
		StateRecorderImpl recorder;
		vehicle->SaveState(recorder);
		// C++ does not set the contact position, normal and lateral axis of a wheel that never had a contact, but saves them.
		// They are zero in Rust. After the enabled flag and the value of the controller, each wheel is its angular velocity,
		// angle, contact body, these three, its length and four impulses
		std::string state = recorder.GetData();
		size_t position = 3 * sizeof(Real), wheel = 12 + position + 24 + 20;
		for (uint w = 0; w < 2; ++w)
			state.replace(5 + w * wheel + 12, position + 24, position + 24, '\0');
		sBytes(o, state);
		sBinary(o, *vehicle->GetConstraintSettings());
		body->SetFriction(i.Range(0, 4));
		float longitudinal = i.Range(0, 4), lateral = i.Range(0, 4);
		vehicle->GetCombineFriction()(0, longitudinal, lateral, *body, SubShapeID());
		o(longitudinal, lateral);
	}

	BodyID id = body->GetID();
	bodies.DestroyBodies(&id, 1);
}

static Register sRegister("phys.vehicle_settings", { { "bytes", sSettings } });
static Register sRegisterBasis("phys.vehicle_wheel_basis", { { "wheel", sWheelBasis } });
