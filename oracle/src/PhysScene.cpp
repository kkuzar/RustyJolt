// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/HashCombine.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Collision/CollisionGroup.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraintPathHermite.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/RackAndPinionConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsScene.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <PerformanceTest/Layers.h>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace {

RefConst<Shape> sShape(In &i, const RefConst<PhysicsMaterial> *inMaterials, int inDepth)
{
	const PhysicsMaterial *material = inMaterials[i.Int(0, 2)];
	// Children are valid: a compound with an invalid scale in it asserts
	switch (i.Int(0, inDepth > 0? 6 : 2))
	{
	case 0:
		return new SphereShape(i.Range(0.2f, 1), material);
	case 1:
		return new BoxShape(i.V3(0.2f, 1), 0.05f, material);
	case 2:
		{
			float half_height = i.Range(0.2f, 1);
			return new CapsuleShape(half_height, i.Range(0.2f, 0.6f), material);
		}
	case 3:
		{
			RefConst<Shape> sphere = new SphereShape(i.Range(0.2f, 1), material);
			return new ScaledShape(sphere, i.V3(0.5f, 2));
		}
	case 4:
		{
			Vec3 position = i.V3(-1, 1);
			Quat rotation = i.Rot();
			RefConst<Shape> box = new BoxShape(i.V3(0.2f, 1), 0.05f, material);
			RefConst<Shape> rotated = new RotatedTranslatedShape(position, rotation, box);
			return new ScaledShape(rotated, i.V3(0.5f, 2));
		}
	case 5:
		{
			StaticCompoundShapeSettings settings;
			settings.SetEmbedded();
			for (int n = i.Int(2, 3); n > 0; --n)
			{
				Vec3 position = i.V3(-1, 1);
				Quat rotation = i.Rot();
				settings.AddShape(position, rotation, sShape(i, inMaterials, inDepth - 1), i.Bits());
			}
			return settings.Create().Get();
		}
	default:
		{
			Vec3 offset = i.V3(-0.5f, 0.5f);
			return new OffsetCenterOfMassShape(sShape(i, inMaterials, inDepth - 1), offset);
		}
	}
}

/// Shapes, materials and group filters are used by several bodies
Ref<PhysicsScene> sScene(In &i)
{
	RefConst<PhysicsMaterial> materials[3];
	for (int m = 1; m < 3; ++m)
	{
		uint32 color = i.Bits();
		materials[m] = new PhysicsMaterialSimple(m == 1? "one" : "two", Color(uint8(color), uint8(color >> 8), uint8(color >> 16), uint8(color >> 24)));
	}
	Ref<GroupFilterTable> filters[3];
	for (int f = 1; f < 3; ++f)
	{
		filters[f] = new GroupFilterTable(4);
		for (int n = i.Int(0, 3); n > 0; --n)
		{
			int a = i.Int(0, 2);
			filters[f]->DisableCollision(a, i.Int(a + 1, 3));
		}
	}
	Array<RefConst<Shape>> shapes;
	for (int n = i.Int(1, 5); n > 0; --n)
		shapes.push_back(sShape(i, materials, 1));

	Ref<PhysicsScene> scene = new PhysicsScene;
	int num_bodies = i.Int(0, 10);
	for (int n = 0; n < num_bodies; ++n)
	{
		RefConst<Shape> shape = shapes[i.Int(0, int(shapes.size()) - 1)];
		Vec3 position = i.V3(-1, 1) + Vec3(float(n % 3) * 1.5f - 1.5f, 1.5f + float(n / 3) * 1.5f, 0);
		Quat rotation = i.Rot();
		EMotionType motion_type = EMotionType(i.Int(0, 2));
		BodyCreationSettings s(shape, RVec3(position), rotation, motion_type, motion_type == EMotionType::Static? Layers::NON_MOVING : Layers::MOVING);
		s.mLinearVelocity = i.V3(-3, 3);
		s.mAngularVelocity = i.V3(-3, 3);
		s.mUserData = i.Bits();
		s.mCollisionGroup.SetGroupFilter(filters[i.Int(0, 2)]);
		s.mCollisionGroup.SetGroupID(i.Int(0, 2));
		s.mCollisionGroup.SetSubGroupID(i.Int(0, 3));
		static const uint8 cDOFs[] = { 0b111111, 0b100011, 0b000111, 0b111000, 0b111101 };
		s.mAllowedDOFs = EAllowedDOFs(cDOFs[i.Int(0, 4)]);
		uint32 flags = i.Bits();
		s.mAllowDynamicOrKinematic = (flags & 1) != 0;
		s.mIsSensor = (flags & 0x0e) == 0;
		s.mCollideKinematicVsNonDynamic = (flags & 0x10) != 0;
		s.mUseManifoldReduction = (flags & 0x20) != 0;
		s.mApplyGyroscopicForce = (flags & 0x40) != 0;
		s.mMotionQuality = (flags & 0x80) != 0? EMotionQuality::LinearCast : EMotionQuality::Discrete;
		s.mEnhancedInternalEdgeRemoval = (flags & 0x100) != 0;
		s.mAllowSleeping = (flags & 0x200) != 0;
		s.mFriction = i.Range(0, 1);
		s.mRestitution = i.Range(0, 1);
		s.mLinearDamping = i.Range(0, 0.2f);
		s.mAngularDamping = i.Range(0, 0.2f);
		// Above the velocities: C++ asserts it
		s.mMaxLinearVelocity = i.Range(100, 500);
		s.mMaxAngularVelocity = i.Range(100, 500);
		s.mGravityFactor = i.Range(-0.5f, 2);
		s.mNumVelocityStepsOverride = i.Int(0, 15);
		s.mNumPositionStepsOverride = i.Int(0, 3);
		s.mOverrideMassProperties = EOverrideMassProperties(i.Int(0, 2));
		s.mInertiaMultiplier = i.Range(0.5f, 2);
		s.mMassPropertiesOverride.mMass = i.Range(1, 10);
		s.mMassPropertiesOverride.mInertia = Mat44::sScale(i.V3(1, 5));
		scene->AddBody(s);
	}
	return scene;
}

std::string sSave(const PhysicsScene &inScene, bool inShapes = true, bool inGroupFilter = true)
{
	std::stringstream data;
	StreamOutWrapper stream(data);
	inScene.SaveBinaryState(stream, inShapes, inGroupFilter);
	return data.str();
}

Ref<PhysicsScene> sRestore(const std::string &inData)
{
	std::stringstream data(inData);
	StreamInWrapper stream(data);
	PhysicsScene::PhysicsSceneResult result = PhysicsScene::sRestoreFromBinaryState(stream);
	if (result.HasError())
		abort();
	return result.Get();
}

void sHash(Out &o, const std::string &inData)
{
	o(uint32(inData.size()), HashBytes(inData.data(), uint(inData.size())));
}

struct System
{
	explicit	System(uint inMaxBodies)
	{
		mSystem.Init(inMaxBodies, 0, 1024, 1024, mBroadPhaseLayers, mObjectVsBroadPhase, mObjectVsObject);
	}

	void		Step(int inSteps)
	{
		TempAllocatorMalloc temp_allocator;
		JobSystemSingleThreaded jobs(cMaxPhysicsJobs);
		for (int n = 0; n < inSteps; ++n)
			if (mSystem.Update(1.0f / 60.0f, 1, &temp_allocator, &jobs) != EPhysicsUpdateError::None)
				abort();
	}

	BPLayerInterfaceImpl mBroadPhaseLayers;
	ObjectVsBroadPhaseLayerFilterImpl mObjectVsBroadPhase;
	ObjectLayerPairFilterImpl mObjectVsObject;
	PhysicsSystem mSystem;
};

void sBytes(In &i, Out &o)
{
	Ref<PhysicsScene> scene = sScene(i);
	for (int flags = 0; flags < 4; ++flags)
	{
		bool shapes = (flags & 1) != 0, group_filter = (flags & 2) != 0;
		std::string data = sSave(*scene, shapes, group_filter);
		sHash(o, data);
		sHash(o, sSave(*sRestore(data), shapes, group_filter));
	}
	o(scene->FixInvalidScales());
	sHash(o, sSave(*scene));
}

/// Creates the bodies in a system that can be too small and reads them back
void sCreate(In &i, Out &o)
{
	Ref<PhysicsScene> scene = sScene(i);
	o(scene->FixInvalidScales());
	System system(uint(i.Int(1, 12)));
	o(scene->CreateBodies(&system.mSystem));
	BodyIDVector active;
	system.mSystem.GetActiveBodies(EBodyType::RigidBody, active);
	o(uint32(active.size()));
	for (BodyID id : active)
		o(id.GetIndexAndSequenceNumber());
	Ref<PhysicsScene> copy = new PhysicsScene;
	copy->FromPhysicsSystem(&system.mSystem);
	o(uint32(copy->GetNumBodies()));
	sHash(o, sSave(*copy));
}

void sState(Out &o, const PhysicsScene &inScene)
{
	o(uint32(inScene.GetNumBodies()));
	for (const BodyCreationSettings &b : inScene.GetBodies())
		o(Vec3(b.mPosition), b.mRotation, b.mLinearVelocity, b.mAngularVelocity);
	sHash(o, sSave(inScene));
}

/// 60 steps, save, restore and 60 steps in a new system
void sSimulate(In &i, Out &o)
{
	Ref<PhysicsScene> scene = sScene(i);
	BodyCreationSettings floor(new BoxShape(Vec3(50, 1, 50)), RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, Layers::NON_MOVING);
	scene->AddBody(floor);
	o(scene->FixInvalidScales());
	for (int round = 0; round < 2; ++round)
	{
		System system(16);
		if (!scene->CreateBodies(&system.mSystem))
			abort();
		system.Step(60);
		Ref<PhysicsScene> copy = new PhysicsScene;
		copy->FromPhysicsSystem(&system.mSystem);
		sState(o, *copy);
		scene = sRestore(sSave(*copy));
	}
}

/// The scenes of `third_party/JoltPhysics/Assets` as the object stream gives them
void sTerrain(In &i, Out &o)
{
	static Words results[2];
	int file = i.Int(0, 1);
	if (results[file].empty())
	{
		std::ifstream stream(std::filesystem::path(__FILE__).parent_path() / "../../third_party/JoltPhysics/Assets" / (file == 0? "terrain1.bof" : "terrain2.bof"), std::ios::binary);
		Ref<PhysicsScene> scene;
		if (!ObjectStreamIn::sReadObject(stream, scene))
			abort();
		Out out;
		out(uint32(scene->GetNumBodies()));
		sHash(out, sSave(*scene));
		out(scene->FixInvalidScales());
		sHash(out, sSave(*scene));
		for (BodyCreationSettings &b : scene->GetBodies())
			b.mObjectLayer = b.mMotionType == EMotionType::Static? Layers::NON_MOVING : Layers::MOVING;
		System system(uint(scene->GetNumBodies()));
		out(scene->CreateBodies(&system.mSystem));
		Ref<PhysicsScene> copy = new PhysicsScene;
		copy->FromPhysicsSystem(&system.mSystem);
		sHash(out, sSave(*copy));
		results[file] = out.mWords;
	}
	for (uint32 word : results[file])
		o(word);
}

/// A constraint of one of the classes with settings; the last one, a path, has none when it is read back from a system
Ref<TwoBodyConstraintSettings> sConstraint(In &i, RVec3Arg inPosition1, RVec3Arg inPosition2, bool inDynamic, bool inPath)
{
	int kind = i.Int(0, inPath? 11 : 10);
	// A gear and a rack need two dynamic bodies: C++ reads the motion properties of both
	if (!inDynamic && (kind == 9 || kind == 10))
		kind = 0;
	uint32 priority = i.Int(0, 3), velocity_steps = i.Int(0, 4), position_steps = i.Int(0, 2);
	float size = i.Range(0.5f, 2);
	Quat q = i.Rot();
	Vec3 offset1 = i.V3(-0.5f, 0.5f);
	Vec3 offset2 = i.V3(-0.5f, 0.5f);
	float lo = i.Range(-1, 0);
	float hi = i.Range(0, 1);
	float f = i.Range(0.1f, 1.5f);
	float g = i.Range(0.1f, 1.5f);
	float h = i.Range(0, 5);
	uint32 flags = i.Bits();

	RVec3 p1 = inPosition1 + offset1, p2 = inPosition2 + offset2;
	Vec3 x = q * Vec3::sAxisX(), y = q * Vec3::sAxisY();
	Ref<TwoBodyConstraintSettings> result;
	switch (kind)
	{
	case 0:
		{
			PointConstraintSettings *s = new PointConstraintSettings;
			s->mPoint1 = s->mPoint2 = p1;
			result = s;
			break;
		}
	case 1:
		{
			FixedConstraintSettings *s = new FixedConstraintSettings;
			s->mAutoDetectPoint = (flags & 1) != 0;
			s->mPoint1 = s->mPoint2 = p1;
			s->mAxisX1 = s->mAxisX2 = x;
			s->mAxisY1 = s->mAxisY2 = y;
			result = s;
			break;
		}
	case 2:
		{
			DistanceConstraintSettings *s = new DistanceConstraintSettings;
			s->mPoint1 = p1;
			s->mPoint2 = p2;
			s->mMinDistance = h * 0.5f;
			s->mMaxDistance = h * 0.5f + g;
			s->mLimitsSpringSettings.mFrequency = (flags & 1) != 0? h : 0.0f;
			result = s;
			break;
		}
	case 3:
		{
			HingeConstraintSettings *s = new HingeConstraintSettings;
			s->mPoint1 = s->mPoint2 = p1;
			s->mHingeAxis1 = s->mHingeAxis2 = x;
			s->mNormalAxis1 = s->mNormalAxis2 = y;
			s->mLimitsMin = lo;
			s->mLimitsMax = hi;
			s->mMaxFrictionTorque = h;
			result = s;
			break;
		}
	case 4:
		{
			SliderConstraintSettings *s = new SliderConstraintSettings;
			s->mAutoDetectPoint = (flags & 1) != 0;
			s->mPoint1 = s->mPoint2 = p1;
			s->mSliderAxis1 = s->mSliderAxis2 = x;
			s->mNormalAxis1 = s->mNormalAxis2 = y;
			s->mLimitsMin = lo;
			s->mLimitsMax = hi;
			s->mMaxFrictionForce = h;
			result = s;
			break;
		}
	case 5:
		{
			ConeConstraintSettings *s = new ConeConstraintSettings;
			s->mPoint1 = s->mPoint2 = p1;
			s->mTwistAxis1 = s->mTwistAxis2 = x;
			s->mHalfConeAngle = f;
			result = s;
			break;
		}
	case 6:
		{
			SwingTwistConstraintSettings *s = new SwingTwistConstraintSettings;
			s->mPosition1 = s->mPosition2 = p1;
			s->mTwistAxis1 = s->mTwistAxis2 = x;
			s->mPlaneAxis1 = s->mPlaneAxis2 = y;
			s->mSwingType = (flags & 1) != 0? ESwingType::Pyramid : ESwingType::Cone;
			s->mNormalHalfConeAngle = f;
			s->mPlaneHalfConeAngle = g;
			s->mTwistMinAngle = lo;
			s->mTwistMaxAngle = hi;
			s->mMaxFrictionTorque = h;
			result = s;
			break;
		}
	case 7:
		{
			SixDOFConstraintSettings *s = new SixDOFConstraintSettings;
			s->mPosition1 = s->mPosition2 = p1;
			s->mAxisX1 = s->mAxisX2 = x;
			s->mAxisY1 = s->mAxisY2 = y;
			s->mSwingType = (flags & 0x40) != 0? ESwingType::Pyramid : ESwingType::Cone;
			for (int a = 0; a < SixDOFConstraintSettings::EAxis::Num; ++a)
				if ((flags & (1 << a)) != 0)
				{
					s->mLimitMin[a] = lo;
					s->mLimitMax[a] = hi;
					s->mMaxFriction[a] = (flags & 0x80) != 0? h : 0.0f;
				}
			result = s;
			break;
		}
	case 8:
		{
			PulleyConstraintSettings *s = new PulleyConstraintSettings;
			s->mBodyPoint1 = p1;
			s->mFixedPoint1 = p1 + Vec3(0, 3, 0);
			s->mBodyPoint2 = p2;
			s->mFixedPoint2 = p2 + Vec3(0, 3, 0);
			s->mRatio = 0.5f + g;
			result = s;
			break;
		}
	case 9:
		{
			GearConstraintSettings *s = new GearConstraintSettings;
			s->mHingeAxis1 = x;
			s->mHingeAxis2 = y;
			s->mRatio = g;
			result = s;
			break;
		}
	case 10:
		{
			RackAndPinionConstraintSettings *s = new RackAndPinionConstraintSettings;
			s->mHingeAxis = x;
			s->mSliderAxis = y;
			s->mRatio = g;
			result = s;
			break;
		}
	default:
		{
			PathConstraintSettings *s = new PathConstraintSettings;
			PathConstraintPathHermite *path = new PathConstraintPathHermite;
			path->AddPoint(offset1, x, y);
			path->AddPoint(offset2, x, y);
			s->mPath = path;
			s->mPathFraction = f * 0.5f;
			s->mMaxFrictionForce = h;
			result = s;
			break;
		}
	}
	result->mConstraintPriority = priority;
	result->mNumVelocityStepsOverride = velocity_steps;
	result->mNumPositionStepsOverride = position_steps;
	// Only for the streams: without the debug renderer a constraint does not keep it
	result->mDrawConstraintSize = inPath? size : 1.0f;
	return result;
}

/// The rigid bodies of sScene with soft bodies, which share their settings and the group filters, and constraints
Ref<PhysicsScene> sMixed(In &i, bool inPath)
{
	Ref<PhysicsScene> scene = sScene(i);
	int num_bodies = int(scene->GetNumBodies());

	Ref<SoftBodySharedSettings> shared[2];
	for (Ref<SoftBodySharedSettings> &s : shared)
	{
		uint grid = i.Int(2, 3);
		s = SoftBodySharedSettings::sCreateCube(grid, i.Range(0.2f, 0.5f));
		uint32 color = i.Bits();
		RefConst<PhysicsMaterial> material;
		if (i.Int(0, 1) != 0)
			material = new PhysicsMaterialSimple("soft", Color(uint8(color), uint8(color >> 8), uint8(color >> 16), uint8(color >> 24)));
		s->mMaterials = { material };
	}

	for (int n = i.Int(0, 3); n > 0; --n)
	{
		int which = i.Int(0, 1);
		Vec3 position = i.V3(-1, 1) + Vec3(float(n) * 1.5f - 3.0f, 4, 2);
		Quat rotation = i.Rot();
		SoftBodyCreationSettings s(shared[which], RVec3(position), rotation, Layers::MOVING);
		int filter = i.Int(0, num_bodies);
		if (filter < num_bodies)
			s.mCollisionGroup = scene->GetBodies()[filter].mCollisionGroup;
		s.mUserData = i.Bits();
		s.mNumIterations = i.Int(1, 5);
		s.mLinearDamping = i.Range(0, 0.2f);
		s.mMaxLinearVelocity = i.Range(100, 500);
		s.mRestitution = i.Range(0, 1);
		s.mFriction = i.Range(0, 1);
		s.mPressure = i.Range(0, 50);
		s.mGravityFactor = i.Range(-0.5f, 2);
		s.mVertexRadius = i.Range(0, 0.05f);
		uint32 flags = i.Bits();
		s.mUpdatePosition = (flags & 1) != 0;
		s.mMakeRotationIdentity = (flags & 2) != 0;
		s.mAllowSleeping = (flags & 4) != 0;
		s.mFacesDoubleSided = (flags & 8) != 0;
		scene->AddSoftBody(s);
	}

	for (int n = num_bodies > 0? i.Int(0, 6) : 0; n > 0; --n)
	{
		int a = i.Int(0, num_bodies - 1), b = i.Int(0, num_bodies - 1);
		uint32 body1 = a, body2 = a == b? PhysicsScene::cFixedToWorld : uint32(b);
		if (i.Int(0, 3) == 0)
			std::swap(body1, body2);
		auto position = [&scene](uint32 inBody) { return inBody == PhysicsScene::cFixedToWorld? RVec3(0, 1, 0) : scene->GetBodies()[inBody].mPosition; };
		auto dynamic = [&scene](uint32 inBody) { return inBody != PhysicsScene::cFixedToWorld && scene->GetBodies()[inBody].mMotionType == EMotionType::Dynamic; };
		Ref<TwoBodyConstraintSettings> settings = sConstraint(i, position(body1), position(body2), dynamic(body1) && dynamic(body2), inPath);
		scene->AddConstraint(settings, body1, body2);
	}
	return scene;
}

/// The vertices of the soft bodies
void sVertices(Out &o, const PhysicsSystem &inSystem)
{
	BodyIDVector ids;
	inSystem.GetBodies(ids);
	std::stringstream data;
	StreamOutWrapper stream(data);
	for (BodyID id : ids)
	{
		BodyLockRead lock(inSystem.GetBodyLockInterface(), id);
		if (lock.Succeeded() && lock.GetBody().IsSoftBody())
			for (const SoftBodyVertex &v : static_cast<const SoftBodyMotionProperties *>(lock.GetBody().GetMotionProperties())->GetVertices())
			{
				stream.Write(v.mPosition);
				stream.Write(v.mVelocity);
			}
	}
	sHash(o, data.str());
}

void sMixedBytes(In &i, Out &o)
{
	Ref<PhysicsScene> scene = sMixed(i, true);
	for (int flags = 0; flags < 4; ++flags)
	{
		bool shapes = (flags & 1) != 0, group_filter = (flags & 2) != 0;
		std::string data = sSave(*scene, shapes, group_filter);
		sHash(o, data);
		sHash(o, sSave(*sRestore(data), shapes, group_filter));
	}
}

/// The ObjectStream files of the same scenes
void sMixedObjectStream(In &i, Out &o)
{
	Ref<PhysicsScene> scene = sMixed(i, true);
	for (ObjectStream::EStreamType type : { ObjectStream::EStreamType::Text, ObjectStream::EStreamType::Binary })
	{
		std::stringstream data;
		if (!ObjectStreamOut::sWriteObject(data, type, *scene))
			abort();
		sHash(o, data.str());
	}
}

void sMixedCreate(In &i, Out &o)
{
	Ref<PhysicsScene> scene = sMixed(i, false);
	o(scene->FixInvalidScales());
	System system(uint(i.Int(1, 16)));
	o(scene->CreateBodies(&system.mSystem));
	o(uint32(system.mSystem.GetNumBodies()), uint32(system.mSystem.GetConstraints().size()));
	Ref<PhysicsScene> copy = new PhysicsScene;
	copy->FromPhysicsSystem(&system.mSystem);
	o(uint32(copy->GetNumBodies()), uint32(copy->GetNumSoftBodies()), uint32(copy->GetNumConstraints()));
	sHash(o, sSave(*copy));
}

/// A state that is not finite can come from random constraints. C++ creates such a body again, Rust refuses it
bool sFinite(const PhysicsSystem &inSystem)
{
	BodyIDVector ids;
	inSystem.GetBodies(ids);
	bool finite = true;
	auto check = [&finite](float inValue) { finite &= std::isfinite(inValue); };
	for (BodyID id : ids)
	{
		BodyLockRead lock(inSystem.GetBodyLockInterface(), id);
		const Body &body = lock.GetBody();
		for (int a = 0; a < 3; ++a)
		{
			check(Vec3(body.GetPosition())[a]);
			check(body.GetLinearVelocity()[a]);
			check(body.GetAngularVelocity()[a]);
		}
		check(body.GetRotation().LengthSq());
		if (body.IsSoftBody())
			for (const SoftBodyVertex &v : static_cast<const SoftBodyMotionProperties *>(body.GetMotionProperties())->GetVertices())
				for (int a = 0; a < 3; ++a)
				{
					check(v.mPosition[a]);
					check(v.mVelocity[a]);
				}
	}
	return finite;
}

/// SolveVelocityConstraint of a pulley also reads mR1xN1 or mRatioR2xN2 of a static body, which C++ never writes (see
/// IndependentAxisConstraintPart.h). Its value does not matter unless it is a NaN or infinite. Here it is 0, as in Rust.
bool sCreateBodies(const PhysicsScene &inScene, PhysicsSystem &ioSystem)
{
	static AllocateFunction allocate;
	static AlignedAllocateFunction aligned_allocate;
	allocate = Allocate;
	aligned_allocate = AlignedAllocate;
	Allocate = [](size_t inSize) { void *p = allocate(inSize); if (inSize == sizeof(PulleyConstraint)) memset(p, 0, inSize); return p; };
	AlignedAllocate = [](size_t inSize, size_t inAlignment) { void *p = aligned_allocate(inSize, inAlignment); if (inSize == sizeof(PulleyConstraint)) memset(p, 0, inSize); return p; };
	bool result = inScene.CreateBodies(&ioSystem);
	Allocate = allocate;
	AlignedAllocate = aligned_allocate;
	return result;
}

/// As sSimulate
void sMixedSimulate(In &i, Out &o)
{
	Ref<PhysicsScene> scene = sMixed(i, false);
	BodyCreationSettings floor(new BoxShape(Vec3(50, 1, 50)), RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, Layers::NON_MOVING);
	scene->AddBody(floor);
	o(scene->FixInvalidScales());
	for (int round = 0; round < 2; ++round)
	{
		System system(32);
		if (!sCreateBodies(*scene, system.mSystem))
			abort();
		system.Step(60);
		bool finite = sFinite(system.mSystem);
		o(finite);
		if (!finite)
			break;
		sVertices(o, system.mSystem);
		Ref<PhysicsScene> copy = new PhysicsScene;
		copy->FromPhysicsSystem(&system.mSystem);
		sState(o, *copy);
		scene = sRestore(sSave(*copy));
	}
}

Register sRegister("phys.scene", { { "bytes", sBytes }, { "create", sCreate }, { "simulate", sSimulate }, { "terrain", sTerrain }, { "mixed_bytes", sMixedBytes }, { "mixed_create", sMixedCreate }, { "mixed_simulate", sMixedSimulate }, { "mixed_object_stream", sMixedObjectStream } });

}
