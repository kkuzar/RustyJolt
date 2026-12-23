// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Character/Character.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace { // Other files have types and functions with these names

/// Object layer 0 is for what does not move and 1 for what moves. The broad phase filter of layer 2 allows less than its
/// pair filter, so that the two can be told apart
class Layers : public BroadPhaseLayerInterface, public ObjectVsBroadPhaseLayerFilter, public ObjectLayerPairFilter
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(inLayer == 0? 0 : 1); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
	bool		ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2) const override { return inLayer1 == 1 || inLayer2 == BroadPhaseLayer(inLayer1 == 0? 1 : 0); }
	bool		ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const override { return inLayer1 != 0 || inLayer2 != 0; }
};

Quat sAround(In &i, Vec3Arg inAxis, float inAngle)
{
	Quat q = Quat::sRotation(inAxis, inAngle);
	sPush(i.mWords, q);
	return q;
}

Ref<Shape> sCharacterShape(In &i)
{
	int kind = i.Int(0, 4);
	float radius = i.Range(0.2f, 0.5f);
	float height = i.Range(0.2f, 0.8f);
	switch (kind)
	{
	case 0:		return new CapsuleShape(height, radius);
	case 1:		return new SphereShape(radius);
	case 2:		return new BoxShape(Vec3(radius, height, radius));
	case 3:		return new RotatedTranslatedShape(Vec3(0, height + radius, 0), Quat::sIdentity(), new CapsuleShape(height, radius));
	default:	return new OffsetCenterOfMassShape(new SphereShape(radius), Vec3(0.1f, -0.2f, 0.05f));
	}
}

/// A ground whose top is at the origin of the body
Ref<Shape> sGroundShape(int inKind, const PhysicsMaterial *inMaterial1, const PhysicsMaterial *inMaterial2)
{
	switch (inKind)
	{
	case 0:		return new RotatedTranslatedShape(Vec3(0, -0.5f, 0), Quat::sIdentity(), new BoxShape(Vec3(2, 0.5f, 2), cDefaultConvexRadius, inMaterial1));
	case 1:		return new RotatedTranslatedShape(Vec3(0, -2, 0), Quat::sIdentity(), new SphereShape(2, inMaterial1));
	case 2:
		{
			Array<Vec3> points = { Vec3(-2, 0, -2), Vec3(2, 0, -2), Vec3(-2, 0, 2), Vec3(2, 0, 2), Vec3(-1, -1, -1), Vec3(1, -1, -1), Vec3(-1, -1, 1), Vec3(1, -1, 1) };
			return ConvexHullShapeSettings(points, cDefaultConvexRadius, inMaterial1).Create().Get();
		}
	case 3:		return new PlaneShape(Plane(Vec3::sAxisY(), 0), inMaterial1, 10);
	case 4:		return new RotatedTranslatedShape(Vec3(0, -0.5f, 0), Quat::sRotation(Vec3::sAxisZ(), 0.5f * JPH_PI), new CapsuleShape(1, 0.5f, inMaterial1));
	default:
		{
			VertexList vertices;
			for (int z = 0; z < 5; ++z)
				for (int x = 0; x < 5; ++x)
					vertices.push_back(Float3(float(x - 2), 0.3f * (float((3 * x + z * z) % 5) / 4.0f) - 0.15f, float(z - 2)));
			IndexedTriangleList triangles;
			for (int z = 0; z < 4; ++z)
				for (int x = 0; x < 4; ++x)
				{
					uint32 v = uint32(5 * z + x);
					triangles.push_back(IndexedTriangle(v, v + 5, v + 6, 0));
					triangles.push_back(IndexedTriangle(v, v + 6, v + 1, 1));
				}
			return MeshShapeSettings(vertices, triangles, { inMaterial1, inMaterial2 }).Create().Get();
		}
	}
}

/// Some ground bodies and a character above them
struct World
{
	explicit World(In &i)
	{
		mSystem.Init(8, 0, 64, 64, mLayers, mLayers, mLayers);
		BodyInterface &bodies = mSystem.GetBodyInterface();

		Vec3 up = Vec3::sAxisY();
		if (i.Int(0, 5) == 0)
			up = i.Dir();
		float max_slope = i.Range(0.2f, 1.4f);
		Vec3 plane_normal = Vec3::sAxisY();
		float plane_constant = -1.0e10f;
		if (i.Int(0, 1) == 0)
		{
			plane_normal = sAround(i, Vec3::sAxisX(), i.Range(-0.3f, 0.3f)) * Vec3::sAxisY();
			plane_constant = i.Range(-0.6f, 0.2f);
		}
		double far = i.Int(0, 3) == 0? 100000.0 : 0.0;
		mOrigin = RVec3(Real(far), 0, Real(-far));

		PhysicsMaterialSimple *materials[4];
		for (int n = 0; n < 4; ++n)
			materials[n] = new PhysicsMaterialSimple(std::to_string(n).c_str(), Color(0));

		// Two equal boxes next to each other give two hits with the same normal
		bool twins = i.Int(0, 5) == 0;
		int num_ground = twins? 2 : i.Int(1, 3);
		for (int n = 0; n < num_ground; ++n)
		{
			int kind = twins? 0 : i.Int(0, 5);
			Quat rotation = Quat::sIdentity();
			Vec3 position = Vec3(n == 0? -0.5f : 0.5f, 0, 0);
			if (!twins)
			{
				int tilt = i.Int(0, 3);
				float angle = tilt == 0? i.Range(-0.1f, 0.1f) : tilt == 1? i.Range(-1.5f, 1.5f) : max_slope + i.Range(-0.001f, 0.001f);
				rotation = sAround(i, i.Int(0, 1) == 0? Vec3::sAxisX() : Vec3::sAxisZ(), tilt == 2? max_slope : angle);
				position = i.V3(-0.2f, 0.2f);
			}
			int motion = kind == 3 || kind == 5? 0 : i.Int(0, 2);
			BodyCreationSettings settings(sGroundShape(kind, materials[n], materials[n + 1]), mOrigin + position, rotation, EMotionType(motion), motion == 0? 0 : 1);
			settings.mIsSensor = i.Int(0, 7) == 0;
			settings.mUserData = i.Bits();
			if (motion != 0)
			{
				settings.mLinearVelocity = i.V3(-2, 2);
				settings.mAngularVelocity = i.V3(-2, 2);
			}
			bodies.CreateAndAddBody(settings, EActivation::Activate);
		}

		CharacterSettings settings;
		settings.mShape = sCharacterShape(i);
		settings.mUp = up;
		settings.mSupportingVolume = Plane(plane_normal, plane_constant);
		settings.mMaxSlopeAngle = max_slope;
		settings.mEnhancedInternalEdgeRemoval = i.Int(0, 1) != 0;
		settings.mLayer = i.Int(0, 7) == 0? ObjectLayer(i.Int(0, 2)) : ObjectLayer(1);
		settings.mMass = i.Range(1, 200);
		settings.mFriction = i.Range(0, 1);
		settings.mGravityFactor = i.Range(0, 2);
		// Without a translation the body cannot be made, because the inertia is zero
		int rotation_dofs = i.Int(0, 7);
		int translation_dofs = i.Int(1, 7);
		settings.mAllowedDOFs = EAllowedDOFs(8 * rotation_dofs + translation_dofs);
		float x = i.Range(-0.6f, 0.6f);
		float y = i.Range(-0.1f, 0.7f);
		float z = i.Range(-0.6f, 0.6f);
		Quat rotation;
		if (i.Int(0, 1) == 0)
			rotation = sAround(i, Vec3::sAxisY(), i.Range(-3, 3));
		else
			rotation = i.Rot();
		uint32 user_data = i.Bits();
		mCharacter = new Character(&settings, mOrigin + Vec3(x, y, z), rotation, user_data, &mSystem);
		mAdded = i.Int(0, 1) != 0;
		if (mAdded)
			mCharacter->AddToPhysicsSystem(i.Int(0, 1) != 0? EActivation::Activate : EActivation::DontActivate);
		// Not through the character, because C++ asserts when a body that is not added is activated
		BodyLockWrite(mSystem.GetBodyLockInterface(), mCharacter->GetBodyID()).GetBody().SetLinearVelocity(i.V3(-3, 3));
	}

	~World()
	{
		if (mAdded)
			mCharacter->RemoveFromPhysicsSystem();
		delete mCharacter;
	}

	Layers		mLayers;
	PhysicsSystem mSystem;
	RVec3		mOrigin;
	Character *	mCharacter = nullptr;
	bool		mAdded = false;
};

void sGroundState(Out &o, const Character &inCharacter)
{
	const char *name = inCharacter.GetGroundMaterial()->GetDebugName();
	o(uint32(inCharacter.GetGroundState()), inCharacter.GetGroundBodyID().GetIndexAndSequenceNumber(), inCharacter.GetGroundSubShapeID().GetValue());
	o(inCharacter.GetGroundPosition(), inCharacter.GetGroundNormal(), inCharacter.GetGroundVelocity(), inCharacter.GetGroundUserData(), uint32(name[0]));
}

void sGround(In &i, Out &o)
{
	World world(i);
	Character &character = *world.mCharacter;
	float max_separation = i.Range(0, 0.3f);
	character.PostSimulation(max_separation);
	sGroundState(o, character);

	// A supporting volume with the ground point exactly on its plane
	if (i.Int(0, 1) == 0)
	{
		Vec3 normal = i.Dir();
		Vec3 local = Vec3(RMat44::sInverseRotationTranslation(character.GetRotation(), character.GetPosition()) * character.GetGroundPosition());
		character.SetSupportingVolume(Plane(normal, -local.Dot(normal)));
		character.PostSimulation(max_separation);
		sGroundState(o, character);
	}

	CharacterSettings s = character.GetCharacterSettings();
	o(s.mUp, s.mSupportingVolume.GetNormal(), s.mSupportingVolume.GetConstant(), s.mMaxSlopeAngle, s.mEnhancedInternalEdgeRemoval);
	o(uint32(s.mLayer), s.mMass, s.mFriction, s.mGravityFactor, uint32(s.mAllowedDOFs), uint32(s.mShape->GetSubType()));

	int layer = i.Int(0, 5);
	if (layer < 3)
		character.SetLayer(ObjectLayer(layer));

	Ref<Shape> shape = sCharacterShape(i);
	int limit = i.Int(0, 3);
	float max_penetration = limit == 0? FLT_MAX : limit == 1? 0.0f : i.Range(-0.05f, 0.4f);
	o(character.SetShape(shape, max_penetration));
	o(character.GetPosition(), character.GetCenterOfMassPosition(), uint32(character.GetShape()->GetSubType()));
	character.PostSimulation(max_separation);
	sGroundState(o, character);

	// The smallest limit that SetShape accepts is the depth of the deepest hit, or close to -1 without one
	Ref<Shape> other = sCharacterShape(i);
	RefConst<Shape> current = character.GetShape();
	float refused = -1.0f, accepted = 10.0f;
	for (int n = 0; n < 60; ++n)
	{
		float limit_to_try = 0.5f * (refused + accepted);
		if (limit_to_try == refused || limit_to_try == accepted)
			break;
		if (character.SetShape(other, limit_to_try))
		{
			accepted = limit_to_try;
			character.SetShape(current, FLT_MAX);
		}
		else
			refused = limit_to_try;
	}
	o(accepted);
}

void sCollision(In &i, Out &o)
{
	World world(i);
	Character &character = *world.mCharacter;
	Ref<Shape> shape = sCharacterShape(i);
	Vec3 position = i.V3(-0.5f, 0.5f);
	Quat rotation = i.Rot();
	Vec3 movement = i.V3(-3, 3);
	float max_separation = i.Range(0, 0.3f);
	Vec3 base_offset = i.V3(-1, 1);
	AllHitCollisionCollector<CollideShapeCollector> collector;
	character.CheckCollision(world.mOrigin + position, rotation, movement, max_separation, shape, world.mOrigin + base_offset, collector);
	o(uint32(collector.mHits.size()));
	for (const CollideShapeResult &hit : collector.mHits)
		o(hit.mBodyID2.GetIndexAndSequenceNumber(), hit.mSubShapeID2.GetValue(), hit.mContactPointOn1, hit.mContactPointOn2, hit.mPenetrationAxis, hit.mPenetrationDepth);
}

/// The functions that the character passes on to its body
void sBody(In &i, Out &o)
{
	World world(i);
	Character &character = *world.mCharacter;
	BodyInterface &bodies = world.mSystem.GetBodyInterface();
	BodyID id = character.GetBodyID();
	for (int n = 0; n < 8; ++n)
	{
		if (i.Int(0, 2) == 0)
			bodies.DeactivateBody(id);
		int operation = i.Int(0, 11);
		EActivation activation = i.Int(0, 1) != 0? EActivation::Activate : EActivation::DontActivate;
		Vec3 a = i.Int(0, 3) == 0? Vec3::sZero() : i.V3(-3, 3);
		Vec3 b = i.V3(-3, 3);
		Quat rotation = i.Rot();
		// C++ asserts when a body that is not added is activated
		if (!world.mAdded && (operation < 4 || operation == 7))
			operation = 4 + operation % 3;
		switch (operation)
		{
		case 0:		character.SetLinearAndAngularVelocity(a, b); break;
		case 1:		character.SetLinearVelocity(a); break;
		case 2:		character.AddLinearVelocity(a); break;
		case 3:		character.AddImpulse(a); break;
		case 4:		character.SetPositionAndRotation(world.mOrigin + a, rotation, activation); break;
		case 5:		character.SetPosition(world.mOrigin + a, activation); break;
		case 6:		character.SetRotation(rotation, activation); break;
		case 7:		character.Activate(); break;
		case 8:
			if (world.mAdded)
				character.RemoveFromPhysicsSystem();
			else
				character.AddToPhysicsSystem(activation);
			world.mAdded = !world.mAdded;
			break;
		case 9:
			character.SetMaxSlopeAngle(abs(a.GetX()));
			character.SetUp(rotation * Vec3::sAxisY());
			character.SetSupportingVolume(Plane(b.NormalizedOr(Vec3::sAxisY()), a.GetY()));
			break;
		case 10:	character.SetLayer(ObjectLayer(activation == EActivation::Activate? 1 : 0)); break;
		default:	character.SetShape(sCharacterShape(i), b.GetX()); break;
		}

		RVec3 position;
		Quat body_rotation;
		character.GetPositionAndRotation(position, body_rotation);
		o(position, body_rotation, character.GetPosition(), character.GetRotation(), character.GetCenterOfMassPosition());
		o(character.GetWorldTransform() * Vec3(1, 2, 3), character.GetLinearVelocity(), bodies.GetAngularVelocity(id));
		o(bodies.IsActive(id), bodies.IsAdded(id), uint32(character.GetLayer()), uint32(bodies.GetObjectLayer(id)));
		TransformedShape shape = character.GetTransformedShape();
		o(shape.mShapePositionCOM, shape.mShapeRotation, uint32(shape.mShape->GetSubType()));
		o(character.GetCosMaxSlopeAngle(), character.GetUp(), character.IsSlopeTooSteep(b.NormalizedOr(Vec3::sAxisY())));
		o(character.GetSupportingVolume().GetNormal(), character.GetSupportingVolume().GetConstant());
	}
}

Register sCharacter("phys.character", {
	{ "ground", sGround },
	{ "collision", sCollision },
	{ "body", sBody },
});

}
