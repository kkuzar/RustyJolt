// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The collision testers of wheels in a small world, as `tests/golden/vehicle_tester.rs`

#include "Oracle.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/PhysicsStepListener.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>

namespace {

class Layers : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer & 1)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

class LayerVsBroadPhase : public ObjectVsBroadPhaseLayerFilter
{
public:
	bool		ShouldCollide(ObjectLayer inLayer, BroadPhaseLayer inBroadPhaseLayer) const override { return inLayer != 3 || BroadPhaseLayer::Type(inBroadPhaseLayer) == 0; }
};

class LayerPair : public ObjectLayerPairFilter
{
public:
	bool		ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const override { return (inLayer1 + inLayer2) % 5 != 4; }
};

/// The filters of the user: a number selects what does not collide
class Filter : public BroadPhaseLayerFilter, public ObjectLayerFilter, public BodyFilter
{
public:
	bool		ShouldCollide(BroadPhaseLayer inLayer) const override			{ return uint32(BroadPhaseLayer::Type(inLayer)) != mExcluded % 4; }
	bool		ShouldCollide(ObjectLayer inLayer) const override				{ return uint32(inLayer) != (mExcluded >> 2) % 8; }
	bool		ShouldCollide(const BodyID &inID) const override				{ return inID.GetIndex() != (mExcluded >> 5) % 8; }
	bool		ShouldCollideLocked(const Body &inBody) const override			{ return inBody.GetID().GetIndex() != (mExcluded >> 8) % 8; }

	uint32		mExcluded = 0;
};

/// mt19937 with ranges that do not depend on the standard library
struct Random
{
	explicit	Random(uint32 inSeed)											: mBits(inSeed) { }

	uint32		operator () ()													{ return uint32(mBits()); }
	uint32		operator () (uint32 inCount)									{ return uint32(mBits()) % inCount; }
	float		Range(float inMin, float inMax)									{ return inMin + (inMax - inMin) * (float(mBits() >> 8) * 0x1p-24f); }
	Vec3		Range3(float inMin, float inMax)								{ float x = Range(inMin, inMax), y = Range(inMin, inMax), z = Range(inMin, inMax); return Vec3(x, y, z); }
	Quat		Rotation()														{ Vec3 v = Range3(-1, 1); return Quat(v.GetX(), v.GetY(), v.GetZ(), 1.0f).Normalized(); }

	/// A convex shape for a compound
	RefConst<Shape> Child()
	{
		if ((*this)(2) == 0)
			return new SphereShape(Range(0.3f, 0.8f));
		return new BoxShape(Range3(0.2f, 0.8f));
	}

	/// The list of shapes. Add new ones at the end, also in vehicle_tester.rs
	RefConst<Shape> NewShape(uint32 inKind)
	{
		switch (inKind)
		{
		case 0:		return new SphereShape(Range(0.3f, 1.2f));
		case 1:		return new BoxShape(Range3(0.3f, 1.5f));
		case 2:		{ float h = Range(0.2f, 1.0f), r = Range(0.2f, 0.8f); return new CapsuleShape(h, r); }
		case 3:		{ float h = Range(0.2f, 1.0f), r = Range(0.2f, 1.0f); return new CylinderShape(h, r); }
		case 4:
			{
				Array<Vec3> points;
				for (int p = 0; p < 10; ++p)
					points.push_back(Range3(-1.2f, 1.2f));
				return ConvexHullShapeSettings(points).Create().Get();
			}
		case 5:
			{
				float x = Range(-0.3f, 0.3f), z = Range(-0.3f, 0.3f), c = Range(-0.2f, 0.2f);
				return new PlaneShape(Plane(Vec3(x, 1.0f, z).Normalized(), c), nullptr, 3.0f);
			}
		case 6:
			{
				Vec3 v1 = Range3(-0.3f, 0.3f) + Vec3(-2, 0, -2);
				Vec3 v2 = Range3(-0.3f, 0.3f) + Vec3(0, 0, 2);
				Vec3 v3 = Range3(-0.3f, 0.3f) + Vec3(2, 0, -2);
				return new TriangleShape(v1, v2, v3);
			}
		case 7:
			{
				VertexList vertices;
				IndexedTriangleList triangles;
				for (uint z = 0; z <= 4; ++z)
					for (uint x = 0; x <= 4; ++x)
						vertices.push_back(Float3(float(x) - 2.0f, Range(-0.4f, 0.4f), float(z) - 2.0f));
				for (uint z = 0; z < 4; ++z)
					for (uint x = 0; x < 4; ++x)
					{
						uint a = z * 5 + x, b = a + 5;
						triangles.push_back(IndexedTriangle(a, b, a + 1));
						triangles.push_back(IndexedTriangle(a + 1, b, b + 1));
					}
				return MeshShapeSettings(vertices, triangles).Create().Get();
			}
		default:
			{
				StaticCompoundShapeSettings compound;
				for (int c = 0; c < 3; ++c)
				{
					RefConst<Shape> child = Child();
					Vec3 position = Range3(-1.5f, 1.5f);
					Quat rotation = Rotation();
					compound.AddShape(position, rotation, child);
				}
				return compound.Create().Get();
			}
		}
	}

	std::mt19937 mBits;
};

/// The world, the vehicle and the tester
class World final : public PhysicsStepListener
{
public:
	static constexpr int cNumBodies = 6;
	static constexpr int cNumWheels = 4;
	static constexpr int cNumQueries = 24;

				World(uint32 inSeed, int inTester, Out &o)						: mRandom(inSeed), mOut(o)
	{
		mSystem.Init(32, 0, 64, 64, mLayers, mObjectVsBroadPhase, mObjectVsObject);
		BodyInterface &bodies = mSystem.GetBodyInterface();
		if (mRandom(4) == 0)
			mBase = RVec3(1000, 0, -1000);
		static constexpr float cMaxAngles[] = { 1.3962634f, 0.7853982f, 1.2f, 0.0f };
		float max_angle = cMaxAngles[mRandom(4)];
		mUp = mRandom(4) == 0? Vec3(0.1f, 1.0f, -0.05f).Normalized() : Vec3::sAxisY();

		// The vehicle body
		float height = mRandom.Range(0.3f, 2.0f);
		Vec3 tilt = mRandom.Range3(-0.2f, 0.2f);
		Quat vehicle_rotation = Quat(tilt.GetX(), tilt.GetY(), tilt.GetZ(), 1.0f).Normalized();
		if (mRandom(2) == 0)
			vehicle_rotation = Quat::sIdentity();
		Body *vehicle = bodies.CreateBody(BodyCreationSettings(new BoxShape(Vec3(0.6f, 0.25f, 1.2f)), mBase + Vec3(0, height, 0), vehicle_rotation, EMotionType::Dynamic, ObjectLayer(mRandom(5))));
		bodies.AddBody(vehicle->GetID(), EActivation::Activate);

		// The ground
		RefConst<Shape> last_shape;
		uint32 last_kind = 0;
		Vec3 last_position;
		Quat last_rotation;
		for (int b = 0; b < cNumBodies; ++b)
		{
			uint32 kind = mRandom(9);
			RefConst<Shape> shape = mRandom.NewShape(kind);
			Vec3 offset = mRandom.Range3(-2.0f, 2.0f);
			Vec3 position = Vec3(offset.GetX(), 0.4f * offset.GetY() - 0.8f, offset.GetZ());
			Quat rotation = Quat::sIdentity();
			uint32 r = mRandom();
			if (r % 4 == 1)
				rotation = mRandom.Rotation();
			else if (r % 4 == 2)
			{
				static constexpr float cDeltas[] = { -0.01f, -1.0e-6f, 0.0f, 1.0e-6f, 0.01f };
				rotation = Quat::sRotation((r >> 2) % 2 == 0? Vec3::sAxisX() : Vec3::sAxisZ(), max_angle + cDeltas[(r >> 3) % 5]);
			}
			if (mRandom(8) == 0 && b > 0) // Twice the same body, so that two hits are equal
			{
				kind = last_kind;
				shape = last_shape;
				position = last_position;
				rotation = last_rotation;
			}
			last_kind = kind;
			last_shape = shape;
			last_position = position;
			last_rotation = rotation;
			bool must_be_static = kind >= 5 && kind <= 7;
			EMotionType motion = must_be_static? EMotionType::Static : EMotionType(mRandom(3));
			BodyCreationSettings settings(shape, mBase + position, rotation, motion, ObjectLayer(mRandom(5)));
			settings.mIsSensor = mRandom(8) == 0;
			Vec3 velocity = mRandom.Range3(-5, 5);
			if (motion != EMotionType::Static)
				settings.mLinearVelocity = velocity;
			BodyID id = bodies.CreateBody(settings)->GetID();
			bodies.AddBody(id, motion == EMotionType::Static? EActivation::DontActivate : EActivation::Activate);
			mPositions[b] = position;
		}
		if (mRandom(2) == 0)
			mSystem.OptimizeBroadPhase();

		// The vehicle
		VehicleConstraintSettings vehicle_settings;
		for (int w = 0; w < cNumWheels; ++w)
		{
			WheelSettingsWV *wheel = new WheelSettingsWV;
			uint32 r = mRandom();
			float radius = mRandom.Range(0.05f, 0.9f), width = mRandom.Range(0.0f, 0.6f), length = mRandom.Range(0.0f, 2.0f);
			wheel->mRadius = r % 8 == 0? 1.0e-4f : (r % 8 == 1? 1.0e-7f : radius);
			wheel->mWidth = (r >> 3) % 8 == 0? 0.0f : ((r >> 3) % 8 == 1? 1.0e-4f : ((r >> 3) % 8 == 2? 1.5f : width));
			wheel->mSuspensionMinLength = 0.0f;
			wheel->mSuspensionMaxLength = (r >> 6) % 8 == 0? 0.0f : length;
			wheel->mPosition = mRandom.Range3(-1, 1);
			if ((r >> 9) % 4 == 0)
			{
				Quat q = mRandom.Rotation();
				wheel->mSteeringAxis = q * Vec3::sAxisY();
				wheel->mWheelUp = q * Vec3::sAxisY();
				wheel->mWheelForward = q * Vec3::sAxisZ();
			}
			vehicle_settings.mWheels.push_back(wheel);
		}
		vehicle_settings.mController = new WheeledVehicleControllerSettings;
		mVehicle = new VehicleConstraint(*vehicle, vehicle_settings);
		for (int w = 0; w < cNumWheels; ++w)
		{
			float steer = mRandom.Range(-4, 4), angle = mRandom.Range(0, 6);
			bool straight = mRandom(2) == 0;
			mVehicle->GetWheel(w)->SetSteerAngle(straight? 0.0f : steer);
			mVehicle->GetWheel(w)->SetRotationAngle(straight? 0.0f : angle);
		}

		// The tester
		ObjectLayer layer = ObjectLayer(mRandom(5));
		uint32 r = mRandom();
		float random_radius = mRandom.Range(0.05f, 1.0f), random_fraction = mRandom.Range(0.0f, 1.0f);
		if (inTester == 0)
			mTester = new VehicleCollisionTesterRay(layer, mUp, max_angle);
		else if (inTester == 1)
			mTester = new VehicleCollisionTesterCastSphere(layer, r % 4 == 0? (r % 8 == 0? 0.0f : 1.0e-3f) : random_radius, mUp, max_angle);
		else
			mTester = new VehicleCollisionTesterCastCylinder(layer, r % 4 == 0? 0.0f : (r % 4 == 1? 1.0f : random_fraction));
		mFilter.mExcluded = mRandom();
		uint32 use = mRandom();
		if (use % 4 == 0)
			mTester->SetBroadPhaseLayerFilter(&mFilter);
		if ((use >> 2) % 4 == 0)
			mTester->SetObjectLayerFilter(&mFilter);
		if ((use >> 4) % 4 == 0)
			mTester->SetBodyFilter(&mFilter);
	}

	void		OnStep(const PhysicsStepListenerContext &inContext) override
	{
		PhysicsSystem &system = *inContext.mPhysicsSystem;
		BodyID vehicle_id = mVehicle->GetVehicleBody()->GetID();
		for (int q = 0; q < cNumQueries; ++q)
		{
			uint32 wheel = mRandom(cNumWheels);
			uint32 r = mRandom();
			Vec3 offset = mRandom.Range3(-1.2f, 1.2f);
			float above = mRandom.Range(-0.5f, 2.5f);
			RVec3 origin = mBase + mPositions[r % cNumBodies] + offset + Vec3(0, above, 0);
			Vec3 lean = mRandom.Range3(-0.4f, 0.4f);
			Vec3 direction = Vec3(lean.GetX(), -1.0f, lean.GetZ()).Normalized();
			if ((r >> 3) % 4 == 0)
				direction = Vec3(0, -1, 0);
			else if ((r >> 3) % 4 == 1)
				direction = mRandom.Rotation() * Vec3::sAxisY();

			Body *body = nullptr;
			SubShapeID sub_shape;
			RVec3 position;
			Vec3 normal;
			float length;
			bool hit = mTester->Collide(system, *mVehicle, wheel, origin, direction, vehicle_id, body, sub_shape, position, normal, length);
			mOut(hit);
			if (hit)
				mOut(body->GetID().GetIndex(), sub_shape.GetValue(), position, normal, length);

			Vec3 shift = mRandom.Range3(-0.1f, 0.1f);
			Vec3 turn = mRandom.Range3(-0.1f, 0.1f);
			RVec3 new_origin = origin + shift;
			Vec3 new_direction = (direction + turn).Normalized();

			// Predict from this hit, or from a contact that was made up
			if (!hit || (r >> 5) % 4 == 0)
			{
				body = mVehicle->GetVehicleBody();
				sub_shape = SubShapeID();
				position = origin + mRandom.Range3(-1, 1);
				normal = mRandom.Rotation() * Vec3::sAxisY();
				uint32 kind = mRandom(4);
				if (kind == 0) // Almost along the suspension
					normal = new_direction.GetNormalizedPerpendicular() - 5.0e-7f * new_direction;
				else if (kind == 1) // Along the axle of a straight wheel
					normal = new_direction.GetX() > 0.0f? -Vec3::sAxisX() : Vec3::sAxisX();
				length = 0.0f;
			}
			mTester->PredictContactProperties(system, *mVehicle, wheel, new_origin, new_direction, vehicle_id, body, sub_shape, position, normal, length);
			mOut(position, length);
		}
	}

	Random		mRandom;
	Out &		mOut;
	Layers		mLayers;
	LayerVsBroadPhase mObjectVsBroadPhase;
	LayerPair	mObjectVsObject;
	Filter		mFilter;
	PhysicsSystem mSystem;
	RVec3		mBase = RVec3::sZero();
	Vec3		mUp;
	Vec3		mPositions[cNumBodies];
	Ref<VehicleConstraint> mVehicle;
	Ref<VehicleCollisionTester> mTester;
};

template <int Tester>
void sTester(In &i, Out &o)
{
	World world(i.Bits(), Tester, o);
	world.mSystem.AddStepListener(&world);
	TempAllocatorImpl allocator(1024 * 1024);
	JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
	world.mSystem.Update(1.0f / 60.0f, 1, &allocator, &jobs);
}

/// Worlds with two equal hits, of which the first must stay: the sphere and then the cylinder
void sEqual(In &i, Out &o)
{
	int cylinder = i.Int(0, 1);
	World world(cylinder != 0? 4149203141u : 36940067u, 1 + cylinder, o);
	world.mSystem.AddStepListener(&world);
	TempAllocatorImpl allocator(1024 * 1024);
	JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
	world.mSystem.Update(1.0f / 60.0f, 1, &allocator, &jobs);
}

Register sRegister("phys.vehicle_tester", { { "ray", sTester<0> }, { "sphere", sTester<1> }, { "cylinder", sTester<2> }, { "equal", sEqual } });

}
