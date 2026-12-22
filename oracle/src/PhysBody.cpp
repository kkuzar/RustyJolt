// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/ObjectStream/TypeDeclarations.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>

/// A shape whose center of mass is not its origin, as `TestShape` in Rust
class OffCenter final : public ConvexShape
{
public:
	explicit			OffCenter(Vec3Arg inCenterOfMass) : ConvexShape(EShapeSubType::UserConvex1), mCenterOfMass(inCenterOfMass) { }

	Vec3				GetCenterOfMass() const override		{ return mCenterOfMass; }
	AABox				GetLocalBounds() const override			{ return AABox(Vec3::sReplicate(-1), Vec3::sReplicate(1)); }
	float				GetInnerRadius() const override			{ return 1; }
	MassProperties		GetMassProperties() const override		{ return { }; }
	Stats				GetStats() const override				{ return Stats(0, 0); }
	float				GetVolume() const override				{ return 1; }
	const Support *		GetSupportFunction(ESupportMode, SupportBuffer &, Vec3Arg) const override { return nullptr; }
	void				CollideSoftBodyVertices(Mat44Arg, Vec3Arg, const CollideSoftBodyVertexIterator &, uint, int) const override { }
	Vec3				GetSurfaceNormal(const SubShapeID &, Vec3Arg inPosition) const override { return inPosition; }
	void				GetSupportingFace(const SubShapeID &, Vec3Arg, Vec3Arg, Mat44Arg, SupportingFace &) const override { }
	bool				CastRay(const RayCast &, const SubShapeIDCreator &, RayCastResult &) const override { return false; }
	void				CastRay(const RayCast &, const RayCastSettings &, const SubShapeIDCreator &, CastRayCollector &, const ShapeFilter &) const override { }
	void				CollidePoint(Vec3Arg, const SubShapeIDCreator &, CollidePointCollector &, const ShapeFilter &) const override { }
	void				GetTrianglesStart(GetTrianglesContext &, const AABox &, Vec3Arg, QuatArg, Vec3Arg) const override { }

private:
	Vec3				mCenterOfMass;
};

class Layers final : public BroadPhaseLayerInterface
{
public:
	uint				GetNumBroadPhaseLayers() const override						{ return 4; }
	BroadPhaseLayer		GetBroadPhaseLayer(ObjectLayer inLayer) const override		{ return BroadPhaseLayer(BroadPhaseLayer::Type(inLayer & 3)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *		GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

/// A body that is freed at the end
class Owned
{
public:
	explicit			Owned(const BodyCreationSettings &inSettings)				{ mManager.Init(1, 1, mLayers); mBody = mManager.AllocateBody(inSettings); }
						~Owned()													{ mManager.FreeBody(mBody); }

	Layers				mLayers;
	BodyManager			mManager;
	Body *				mBody;
};

/// Near the origin, or so far away that single precision is not sufficient
static RVec3 sPosition(In &i)
{
	double range = i.Int(0, 1) != 0? 1.0e6 : 10.0;
	double x = i.RangeD(-range, range), y = i.RangeD(-range, range), z = i.RangeD(-range, range);
	return RVec3(DVec3(x, y, z));
}

/// A sphere or a box
static Ref<Shape> sShape(In &i)
{
	if (i.Int(0, 1) != 0)
		return new SphereShape(i.Range(0.5f, 1.5f));
	Vec3 half_extent = i.V3(0.5f, 1.5f);
	return new BoxShape(half_extent, i.Range(0.0f, 0.1f));
}

static MassProperties sMass(In &i)
{
	Vec3 size = i.V3(0.5f, 2.0f);
	MassProperties mass;
	mass.SetMassAndInertiaOfSolidBox(size, i.Range(10.0f, 1000.0f));
	mass.Rotate(Mat44::sRotation(i.Rot()));
	return mass;
}

/// All members but the shape
static BodyCreationSettings sValues(In &i)
{
	BodyCreationSettings s;
	s.mPosition = sPosition(i);
	s.mRotation = i.Rot();
	s.mLinearVelocity = i.V3(-10, 10);
	s.mAngularVelocity = i.V3(-5, 5);
	uint64 high = i.Bits();
	s.mUserData = high << 32 | i.Bits();
	s.mObjectLayer = ObjectLayer(i.Int(0, 1000));
	s.mCollisionGroup.SetGroupID(i.Bits());
	s.mCollisionGroup.SetSubGroupID(i.Bits());
	s.mMotionType = EMotionType(i.Int(0, 2));
	int dofs = i.Int(0, 5); // Only translation, some, only rotation, or all
	if (dofs > 2)
		s.mAllowedDOFs = EAllowedDOFs::All;
	else if (dofs == 2)
		s.mAllowedDOFs = EAllowedDOFs(i.Int(1, 7) << 3);
	else
		s.mAllowedDOFs = EAllowedDOFs(i.Int(1, dofs == 1? 63 : 7));
	uint32 flags = i.Bits();
	s.mAllowDynamicOrKinematic = flags & 1;
	s.mIsSensor = flags & 2;
	s.mCollideKinematicVsNonDynamic = flags & 4;
	s.mUseManifoldReduction = flags & 8;
	s.mApplyGyroscopicForce = flags & 16;
	s.mMotionQuality = flags & 32? EMotionQuality::LinearCast : EMotionQuality::Discrete;
	s.mEnhancedInternalEdgeRemoval = flags & 64;
	s.mAllowSleeping = flags & 128;
	s.mFriction = i.Range(0, 1);
	s.mRestitution = i.Range(0, 1);
	s.mLinearDamping = i.Range(0, 1);
	s.mAngularDamping = i.Range(0, 1);
	s.mMaxLinearVelocity = i.Range(20, 30);
	s.mMaxAngularVelocity = i.Range(10, 20);
	s.mGravityFactor = i.Range(-1, 2);
	s.mNumVelocityStepsOverride = i.Int(0, 255);
	s.mNumPositionStepsOverride = i.Int(0, 255);
	s.mOverrideMassProperties = EOverrideMassProperties(i.Int(0, 2));
	s.mInertiaMultiplier = i.Range(0.5f, 2.0f);
	s.mMassPropertiesOverride = sMass(i);
	// Without inertia the body gets that of a sphere, if it has a mass
	if (i.Int(0, 3) == 0 && (s.mAllowedDOFs & EAllowedDOFs(7)) != EAllowedDOFs::None)
		s.mMassPropertiesOverride.mInertia = Mat44::sZero();
	return s;
}

static BodyCreationSettings sSettings(In &i)
{
	BodyCreationSettings s = sValues(i);
	if (i.Int(0, 2) == 0)
	{
		s.SetShape(new OffCenter(i.V3(-1, 1)));
		s.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
	}
	else
		s.SetShape(sShape(i));
	return s;
}

static BodyCreationSettings sDynamic(In &i)
{
	BodyCreationSettings s = sSettings(i);
	s.mMotionType = EMotionType::Dynamic;
	return s;
}

/// The number of bytes, then the bytes, padded to 4
static void sPutBytes(Out &o, std::string inBytes)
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

/// The saved state is all that a step changes
static void sPutState(Out &o, const Body &inBody)
{
	StateRecorderImpl state;
	inBody.SaveState(state);
	sPutBytes(o, state.GetData());
	o(inBody.GetWorldSpaceBounds().mMin, inBody.GetWorldSpaceBounds().mMax);
}

static void sPutMass(Out &o, const Body &inBody)
{
	const MotionProperties *mp = inBody.GetMotionPropertiesUnchecked();
	o(mp->GetInverseMassUnchecked(), mp->GetInertiaRotation(), mp->GetLocalSpaceInverseInertiaUnchecked());
}

static void sPutSettings(Out &o, const BodyCreationSettings &inSettings)
{
	std::ostringstream data;
	StreamOutWrapper stream(data);
	inSettings.SaveBinaryState(stream);
	sPutBytes(o, data.str());
	o(inSettings.mUserData);
}

static void sCreate(In &i, Out &o)
{
	Owned owned(sSettings(i));
	Body &b = *owned.mBody;
	sPutState(o, b);
	RVec3 point = b.GetCenterOfMassPosition() + i.V3(-3, 3);
	TransformedShape ts = b.GetTransformedShape();
	o(b.GetPosition(), b.GetWorldTransform(), b.GetCenterOfMassTransform(), b.GetInverseCenterOfMassTransform(), b.GetLinearVelocity(), b.GetAngularVelocity(),
		b.GetPointVelocity(point), b.GetWorldSpaceSurfaceNormal(SubShapeID(), point), uint32(b.GetBroadPhaseLayer().GetValue()), ts.mShapePositionCOM, ts.mShapeRotation);
	if (b.CanBeKinematicOrDynamic())
		sPutMass(o, b);
	if (b.IsDynamic())
		o(b.GetInverseInertia(), b.GetMotionProperties()->GetInverseInertiaDiagonal());

	BodyCreationSettings settings = b.GetBodyCreationSettings();
	sPutSettings(o, settings);
	o(settings.GetShape() == b.GetShape());

	// A body that can only rotate cannot move at all after this
	Owned again(settings);
	sPutState(o, *again.mBody);
	if (b.CanBeKinematicOrDynamic())
		sPutMass(o, *again.mBody);
}

static void sInertia(In &i, Out &o)
{
	Owned owned(sDynamic(i));
	MotionProperties &mp = *owned.mBody->GetMotionProperties();
	for (int n = 0; n < 2; ++n)
	{
		Quat rotation = i.Rot();
		Vec3 v = i.V3();
		o(mp.GetInverseInertiaForRotation(Mat44::sRotation(rotation)), mp.MultiplyWorldSpaceInverseInertiaByVector(rotation, i.V3(-10, 10)));
		o(mp.GetLinearDOFsMask(), mp.GetAngularDOFsMask(), mp.LockTranslation(v), mp.LockAngular(v));

		// An axis can have an infinite inertia
		Vec3 diagonal = i.V3(0.1f, 2.0f);
		diagonal.SetComponent(i.Int(0, 2), 0.0f);
		mp.SetInverseInertia(diagonal, i.Rot());
		mp.ApplyGyroscopicForceInternal(rotation, i.Range(0.0f, 0.1f));
		o(mp.GetAngularVelocity());
	}
}

/// Rotations that are normal, small, too small and zero
static Vec3 sRotationStep(In &i)
{
	static const float cScale[] = { 1.0f, 1.0e-3f, 1.0e-7f, 1.0e-14f, 1.0e-16f, 0.0f };
	Vec3 step = i.V3(-1, 1);
	return step * cScale[i.Int(0, 5)];
}

static void sSteps(In &i, Out &o)
{
	Owned owned(sDynamic(i));
	Body &b = *owned.mBody;
	MotionProperties &mp = *b.GetMotionProperties();
	for (int n = 0; n < 2; ++n)
	{
		b.AddPositionStep(i.V3(-1, 1));
		b.AddRotationStep(sRotationStep(i));
		mp.AddLinearVelocityStep(i.V3(-1, 1));
		mp.AddAngularVelocityStep(i.V3(-1, 1));
		sPutState(o, b);
		b.SubPositionStep(i.V3(-1, 1));
		b.SubRotationStep(sRotationStep(i));
		mp.SubLinearVelocityStep(i.V3(-1, 1));
		mp.SubAngularVelocityStep(i.V3(-1, 1));
		b.CalculateWorldSpaceBoundsInternal();
		sPutState(o, b);
	}
	mp.ApplyLinearVelocityStep(i.V3(-100, 100));
	mp.ApplyAngularVelocityStep(i.V3(-100, 100));
	o(b.GetLinearVelocity(), b.GetAngularVelocity());
}

static void sForces(In &i, Out &o)
{
	Owned owned(sDynamic(i));
	Body &b = *owned.mBody;
	MotionProperties &mp = *b.GetMotionProperties();
	// The large ones reach the maximum velocity
	float scale = i.Int(0, 1) != 0? 1.0e2f : 1.0e5f;
	b.AddForce(scale * i.V3(-1, 1));
	Vec3 force = scale * i.V3(-1, 1);
	b.AddForce(force, b.GetCenterOfMassPosition() + i.V3(-1, 1));
	b.AddTorque(scale * i.V3(-1, 1));
	o(b.GetAccumulatedForce(), b.GetAccumulatedTorque());
	for (int n = 0; n < 2; ++n)
	{
		// A time of more than 1 s with a large damping stops the body
		float delta_time = i.Int(0, 3) != 0? 1.0f / 60.0f : 2.0f;
		mp.ApplyGyroscopicForceInternal(b.GetRotation(), delta_time);
		o(b.GetAngularVelocity());
		mp.ApplyForceTorqueAndDragInternal(b.GetRotation(), i.V3(-10, 10), delta_time);
		o(b.GetLinearVelocity(), b.GetAngularVelocity());
	}
	b.AddImpulse(scale * i.V3(-1, 1));
	Vec3 impulse = scale * i.V3(-1, 1);
	b.AddImpulse(impulse, b.GetCenterOfMassPosition() + i.V3(-1, 1));
	b.AddAngularImpulse(scale * i.V3(-1, 1));
	sPutState(o, b);
	b.ResetForce();
	o(b.GetAccumulatedForce(), b.GetAccumulatedTorque());
	b.ResetTorque();
	o(b.GetAccumulatedTorque());
	b.ResetMotion();
	sPutState(o, b);
}

static void sSetters(In &i, Out &o)
{
	Owned owned(sDynamic(i));
	Body &b = *owned.mBody;
	MotionProperties &mp = *b.GetMotionProperties();
	b.SetLinearVelocityClamped(i.V3(-50, 50));
	b.SetAngularVelocityClamped(i.V3(-50, 50));
	sPutState(o, b);
	mp.SetMaxLinearVelocity(5);
	mp.SetMaxAngularVelocity(5);
	mp.ClampLinearVelocity();
	mp.ClampAngularVelocity();
	sPutState(o, b);
	RVec3 position = sPosition(i);
	Quat rotation = i.Rot();
	b.MoveKinematic(position, rotation, i.Range(0.01f, 1.0f));
	sPutState(o, b);
	Quat small = Quat::sRotation(i.Dir(), 0.01f);
	b.MoveKinematic(b.GetPosition(), (small * b.GetRotation()).Normalized(), i.Range(0.01f, 1.0f));
	sPutState(o, b);
	if (mp.GetInverseMassUnchecked() > 0.0f)
	{
		mp.ScaleToMass(i.Range(0.1f, 100.0f));
		sPutMass(o, b);
	}
	position = sPosition(i);
	rotation = i.Rot();
	b.SetPositionAndRotationInternal(position, rotation, i.Int(0, 1) != 0);
	sPutState(o, b);
	b.SetAllowSleeping(i.Int(0, 1) != 0);
	b.UpdateCenterOfMassInternal(i.V3(-1, 1), false);
	sPutState(o, b);
	Ref<Shape> shape = sShape(i);
	b.SetShapeInternal(shape, i.Int(0, 1) != 0);
	sPutState(o, b);
	sPutMass(o, b);
	b.AddForce(Vec3::sOne());
	b.AddTorque(Vec3::sOne());
	b.SetMotionType(EMotionType(i.Int(0, 2)));
	sPutState(o, b);
}

static void sMembers(In &i, Out &o)
{
	Owned owned(sDynamic(i));
	Body &b = *owned.mBody;
	MotionProperties &mp = *b.GetMotionProperties();
	uint64 high = i.Bits();
	b.SetUserData(high << 32 | i.Bits());
	b.SetFriction(i.Range(0, 1));
	b.SetRestitution(i.Range(0, 1));
	mp.SetLinearDamping(i.Range(0, 1));
	mp.SetAngularDamping(i.Range(0, 1));
	mp.SetGravityFactor(i.Range(-1, 2));
	mp.SetNumVelocityStepsOverride(i.Int(0, 255));
	mp.SetNumPositionStepsOverride(i.Int(0, 255));
	uint32 flags = i.Bits();
	b.SetIsSensor(flags & 1);
	b.SetCollideKinematicVsNonDynamic(flags & 2);
	b.SetUseManifoldReduction(flags & 4);
	b.SetApplyGyroscopicForce(flags & 8);
	b.SetEnhancedInternalEdgeRemoval(flags & 16);
	b.SetLinearVelocity(i.V3(-10, 10));
	b.SetAngularVelocity(i.V3(-5, 5));
	sPutSettings(o, b.GetBodyCreationSettings());
	bool first = b.InvalidateContactCacheInternal();
	bool second = b.InvalidateContactCacheInternal();
	b.ValidateContactCacheInternal();
	o(first, second, b.InvalidateContactCacheInternal());

	b.AddForce(i.V3(-1, 1));
	b.AddTorque(i.V3(-1, 1));
	b.ResetMotion();
	sPutState(o, b);

	// The mass of a kinematic body is used when it becomes dynamic
	b.SetMotionType(EMotionType::Kinematic);
	b.SetShapeInternal(sShape(i), true);
	sPutMass(o, b);
}

/// Values near the limits of 1.0e-15 for a rotation and of 1.0e-12 for the squared velocity in a fluid
static void sLimits(In &i, Out &o)
{
	BodyCreationSettings settings(new SphereShape(1.0f), RVec3::sZero(), Quat::sIdentity(), EMotionType::Dynamic, 0);
	Owned owned(settings);
	Body &b = *owned.mBody;
	b.AddRotationStep(Vec3(1.0e-15f * i.Range(0.999999f, 1.000001f), 0, 0));
	o(b.GetRotation());
	b.SetLinearVelocity(Vec3(1.0e-6f * i.Range(0.999999f, 1.000001f), 0, 0));
	o(b.ApplyBuoyancyImpulse(1.0f, 1.0f, Vec3::sZero(), 1.0f, 1.0e5f, 0.0f, Vec3::sZero(), Vec3::sZero(), 1.0f));
	o(b.GetLinearVelocity());
}

static void sSleep(In &i, Out &o)
{
	Owned owned(sDynamic(i));
	Body &b = *owned.mBody;
	float max_movement = i.Range(0.01f, 0.1f);
	for (int n = 0; n < 8; ++n)
	{
		b.AddPositionStep(i.V3(-0.02f, 0.02f));
		b.AddRotationStep(i.V3(-0.02f, 0.02f));
		o(b.UpdateSleepStateInternal(1.0f / 60.0f, max_movement, 0.05f) == ECanSleep::CanSleep);
	}
	sPutState(o, b);
}

static void sBuoyancy(In &i, Out &o)
{
	BodyCreationSettings settings = sValues(i);
	settings.SetShape(sShape(i));
	settings.mMotionType = EMotionType::Dynamic;
	settings.mAllowedDOFs |= EAllowedDOFs::TranslationX; // An infinite mass gives a NaN
	Owned owned(settings);
	Body &b = *owned.mBody;
	for (int n = 0; n < 2; ++n)
	{
		RVec3 surface = b.GetCenterOfMassPosition() + i.V3(-1, 1);
		Vec3 normal = i.Dir();
		float total, submerged;
		Vec3 center;
		b.GetSubmergedVolume(surface, normal, total, submerged, center);
		o(total, submerged, center);
		float buoyancy = i.Range(0, 2), linear_drag = i.Range(0, 10), angular_drag = i.Range(0, 10);
		// Without a relative velocity there is no drag
		if (i.Int(0, 3) == 0)
			b.ResetMotion();
		Vec3 fluid = i.Int(0, 1) != 0? i.V3(-5, 5) : Vec3::sZero();
		Vec3 gravity = i.V3(-10, 10);
		o(b.ApplyBuoyancyImpulse(surface, normal, buoyancy, linear_drag, angular_drag, fluid, gravity, i.Range(0.01f, 0.5f)));
		o(b.GetLinearVelocity(), b.GetAngularVelocity());
	}
	o(b.ApplyBuoyancyImpulse(1.0f, 0.0f, Vec3::sZero(), 1.0f, 1.0f, 1.0f, Vec3::sZero(), Vec3::sOne(), 1.0f));
}

static void sRestore(In &i, Out &o)
{
	BodyCreationSettings settings = sSettings(i);
	Owned from(settings);
	settings.mPosition = sPosition(i);
	settings.mRotation = i.Rot();
	settings.mLinearVelocity = settings.mAngularVelocity = Vec3::sZero();
	settings.mAllowSleeping = !settings.mAllowSleeping;
	Owned to(settings);
	StateRecorderImpl state;
	from.mBody->SaveState(state);
	to.mBody->RestoreState(state);
	sPutState(o, *to.mBody);
}

static Register sMotion("physics.motion", {
	{ "create", sCreate },
	{ "inertia", sInertia },
	{ "steps", sSteps },
	{ "forces", sForces },
	{ "setters", sSetters },
	{ "members", sMembers },
	{ "limits", sLimits },
	{ "sleep", sSleep },
	{ "buoyancy", sBuoyancy },
	{ "restore", sRestore },
});

static void sMassProperties(In &i, Out &o)
{
	BodyCreationSettings s = sValues(i);
	s.SetShape(sShape(i));
	MassProperties mass = s.GetMassProperties();
	o(s.HasMassProperties(), mass.mMass, mass.mInertia);
}

static void sBinary(In &i, Out &o)
{
	Ref<GroupFilterTable> filter = new GroupFilterTable(i.Int(0, 5));
	Ref<Shape> shape = sShape(i);
	bool with_shapes = i.Int(0, 3) != 0, with_filters = i.Int(0, 3) != 0;
	std::ostringstream data;
	StreamOutWrapper stream(data);
	BodyCreationSettings::ShapeToIDMap shapes;
	BodyCreationSettings::MaterialToIDMap materials;
	BodyCreationSettings::GroupFilterToIDMap filters;
	for (int n = 0; n < 2; ++n)
	{
		// The second has the same shape and filter
		BodyCreationSettings s = sValues(i);
		s.SetShape(shape);
		if (i.Int(0, 3) != 0)
			s.mCollisionGroup.SetGroupFilter(filter);
		s.SaveWithChildren(stream, with_shapes? &shapes : nullptr, with_shapes? &materials : nullptr, with_filters? &filters : nullptr);
	}
	sPutBytes(o, data.str());
}

static void sObjectStream(In &i, Out &o)
{
	BodyCreationSettings s = sValues(i);
	switch (i.Int(0, 2))
	{
	case 0:
		s.SetShapeSettings(new SphereShapeSettings(i.Range(0.5f, 1.5f)));
		break;
	case 1:
		s.SetShapeSettings(new BoxShapeSettings(i.V3(0.5f, 1.5f)));
		break;
	}
	if (i.Int(0, 1) != 0)
	{
		Ref<GroupFilterTable> filter = new GroupFilterTable(i.Int(2, 6));
		filter->DisableCollision(0, 1);
		s.mCollisionGroup.SetGroupFilter(filter);
	}
	for (ObjectStream::EStreamType type : { ObjectStream::EStreamType::Text, ObjectStream::EStreamType::Binary })
	{
		std::ostringstream stream;
		ObjectStreamOut::sWriteObject(stream, type, s);
		sPutBytes(o, stream.str());
	}
}

static Register sBodySettings("physics.body_settings", {
	{ "mass_properties", sMassProperties },
	{ "binary", sBinary },
	{ "object_stream", sObjectStream },
});
