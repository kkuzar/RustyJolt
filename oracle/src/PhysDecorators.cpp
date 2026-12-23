// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/UnorderedMap.h>
#include <Jolt/Core/UnorderedSet.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVertexIterator.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <sstream>

namespace { // Other files have types and functions with these names

/// A scale that inShape can have, only the result is recorded after one word
Vec3 sScale(In &i, const Shape &inShape)
{
	In raw(i.Bits());
	auto sign = [&raw]() { return raw.Int(0, 2) == 0? -1.0f : 1.0f; };
	float x = sign(), y = sign(), z = sign(), s = raw.Range(0.5f, 2);
	Vec3 scale = s * Vec3(x, y, z);
	if (raw.Int(0, 1) == 0)
		scale *= raw.V3(0.5f, 2);
	scale = inShape.MakeScaleValid(scale);
	if (raw.Int(0, 3) == 0 || !inShape.IsValidScale(scale))
		scale = Vec3::sOne();
	sPush(i.mWords, scale);
	return scale;
}

/// Any rotation, the identity, or any angle or 90 degrees around an axis; only the result is recorded after one word
Quat sRotation(In &i)
{
	In raw(i.Bits());
	Quat q = raw.Rot();
	if (raw.Int(0, 1) == 0)
	{
		Vec3 axis = Vec3::sZero();
		axis.SetComponent(uint(raw.Int(0, 2)), 1.0f);
		q = raw.Int(0, 1) == 0? Quat(Vec4(sqrt(0.5f) * axis, sqrt(0.5f))) : Quat::sRotation(axis, raw.Range(0, 3));
	}
	sPush(i.mWords, q);
	return q;
}

/// A leaf in 0 to 3 decorators
Ref<Shape> sShape(In &i, bool inPlane, int inDepth)
{
	Ref<Shape> shape;
	if (inDepth == 0)
		switch (i.Int(inPlane? 0 : 1, 6))
		{
		case 0:
		case 4: // More planes, or more boxes
			if (inPlane)
			{
				Vec3 normal = i.Dir();
				float constant = i.Range(-1, 1);
				shape = new PlaneShape(Plane(normal, constant), nullptr, i.Range(1, 20));
				break;
			}
			[[fallthrough]];
		case 1:
		case 5:
			shape = new BoxShape(i.V3(0.5f, 2));
			break;
		case 2:
		case 6:
			shape = new SphereShape(i.Range(0.5f, 2));
			break;
		default:
			shape = new EmptyShape(i.V3(-2, 2));
			break;
		}
	else
	{
		int type = i.Int(0, 2);
		Ref<Shape> inner = sShape(i, inPlane, inDepth - 1);
		if (type == 0)
			shape = new ScaledShape(inner, sScale(i, *inner));
		else if (type == 1)
		{
			Vec3 position = i.V3(-2, 2);
			shape = new RotatedTranslatedShape(position, sRotation(i), inner);
		}
		else
			shape = new OffsetCenterOfMassShape(inner, i.V3(-2, 2));
	}
	shape->SetUserData(i.Bits());
	return shape;
}

Ref<Shape> sShape(In &i, bool inPlane = true)
{
	return sShape(i, inPlane, i.Int(0, 3));
}

bool sHasPlane(const Shape &inShape)
{
	return inShape.MustBeStatic();
}

SubShapeIDCreator sID(In &i)
{
	return SubShapeIDCreator().PushID(uint32(i.Int(0, 15)), 4);
}

/// Writes for which shapes it was called
struct Filter final : public ShapeFilter
{
	explicit			Filter(Out &ioOut) : mOut(ioOut) { }

	bool				ShouldCollide(const Shape *inShape2, const SubShapeID &inID2) const override
	{
		mOut(uint32(inShape2->GetSubType()), inID2.GetValue());
		return true;
	}

	bool				ShouldCollide(const Shape *inShape1, const SubShapeID &inID1, const Shape *inShape2, const SubShapeID &inID2) const override
	{
		mOut(uint32(inShape1->GetSubType()), inID1.GetValue(), uint32(inShape2->GetSubType()), inID2.GetValue());
		return true;
	}

	Out &				mOut;
};

void sWrite(Out &o, const TransformedShape &inShape)
{
	o(uint32(inShape.mShape->GetSubType()), inShape.mShapePositionCOM, inShape.mShapeRotation, inShape.GetShapeScale(), inShape.mBodyID.GetIndexAndSequenceNumber(), inShape.mSubShapeIDCreator.GetID().GetValue());
}

void sWrite(Out &o, const Shape::SupportingFace &inFace)
{
	o(uint32(inFace.size()));
	for (Vec3 v : inFace)
		o(v);
}

void sWrite(Out &o, const CollideShapeResult &inHit)
{
	o(inHit.mContactPointOn1, inHit.mContactPointOn2, inHit.mPenetrationAxis, inHit.mPenetrationDepth, inHit.mSubShapeID1.GetValue(), inHit.mSubShapeID2.GetValue(), inHit.mBodyID2.GetIndexAndSequenceNumber());
	sWrite(o, inHit.mShape1Face);
	sWrite(o, inHit.mShape2Face);
}

void sQueries(In &i, Out &o)
{
	Ref<Shape> shape = sShape(i);
	AABox local = shape->GetLocalBounds();
	o(shape->GetCenterOfMass(), local.mMin, local.mMax, shape->GetSubShapeIDBitsRecursive(), shape->GetInnerRadius(), shape->GetVolume(), shape->MustBeStatic());
	MassProperties mass = shape->GetMassProperties();
	Shape::VisitedShapes visited;
	o(mass.mMass, mass.mInertia, shape->GetStatsRecursive(visited).mNumTriangles, shape->GetUserData(), shape->GetSubShapeUserData(SubShapeID()));

	Vec3 scale = sScale(i, *shape), any_scale = i.V3(-2, 2);
	Mat44 transform = i.Transform(10);
	AABox world = shape->GetWorldSpaceBounds(transform, scale);
	o(world.mMin, world.mMax, shape->IsValidScale(scale), shape->IsValidScale(any_scale), shape->MakeScaleValid(any_scale), shape->IsValidScale(Vec3(1, 0, 1)));

	SubShapeID remainder;
	const Shape *leaf = shape->GetLeafShape(SubShapeID(), remainder);
	o(uint32(leaf->GetSubType()), remainder.GetValue());
	for (int n = 0; n < 2; ++n)
	{
		o(shape->GetSurfaceNormal(SubShapeID(), i.V3(-2, 2)));
		Shape::SupportingFace face;
		shape->GetSupportingFace(SubShapeID(), i.V3(-1, 1), scale, transform, face);
		sWrite(o, face);
	}

	sWrite(o, shape->GetSubShapeTransformedShape(SubShapeID(), transform.GetTranslation(), transform.GetQuaternion(), scale, remainder));
	o(remainder.GetValue());

	TransformedShape context;
	context.mBodyID = BodyID(7);
	AllHitCollisionCollector<TransformedShapeCollector> collector;
	collector.SetContext(&context);
	shape->CollectTransformedShapes(AABox::sBiggest(), transform.GetTranslation(), transform.GetQuaternion(), scale, sID(i), collector, Filter(o));
	shape->TransformShape(transform.PreScaled(scale), collector);
	o(uint32(collector.mHits.size()));
	for (const TransformedShape &ts : collector.mHits)
	{
		sWrite(o, ts);

		// The triangles of a plane or of nothing
		if (ts.mShape->GetType() == EShapeType::Convex)
			continue;
		Shape::GetTrianglesContext triangles;
		ts.mShape->GetTrianglesStart(triangles, AABox::sBiggest(), Vec3(ts.mShapePositionCOM), ts.mShapeRotation, ts.GetShapeScale());
		Float3 vertices[3 * 32];
		while (int count = ts.mShape->GetTrianglesNext(triangles, 32, vertices))
			for (int v = 0; v < 3 * count; ++v)
				o(Vec3(vertices[v]));
	}
}

void sRays(In &i, Out &o)
{
	Ref<Shape> shape = sShape(i);
	TransformedShape context;
	context.mBodyID = BodyID(7);
	for (int n = 0; n < 4; ++n)
	{
		Vec3 origin = i.V3(-4, 4);
		RayCast ray { origin, i.V3(-4, 4) - 1.5f * origin };
		SubShapeIDCreator id = sID(i);
		RayCastResult hit;
		hit.mFraction = i.Range(0.2f, 1);
		bool is_hit = shape->CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeConvex = i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
		settings.mTreatConvexAsSolid = i.Int(0, 1) != 0;
		AllHitCollisionCollector<CastRayCollector> all;
		all.SetContext(&context);
		if (i.Int(0, 3) == 0)
			all.ResetEarlyOutFraction(0.0f);
		shape->CastRay(ray, settings, id, all, Filter(o));
		o(uint32(all.mHits.size()));
		for (const RayCastResult &h : all.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());

		AllHitCollisionCollector<CollidePointCollector> points;
		points.SetContext(&context);
		shape->CollidePoint(i.V3(-3, 3), id, points, Filter(o));
		o(uint32(points.mHits.size()));
		for (const CollidePointResult &h : points.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mSubShapeID2.GetValue());
	}
}

void sVolumes(In &i, Out &o)
{
	Ref<Shape> shape = sShape(i);
	Vec3 scale = sScale(i, *shape);
	Mat44 transform = i.Transform(2);
	Vec3 position[8];
	float inv_mass[8], penetration[8];
	Plane plane[8];
	int index[8];
	for (int v = 0; v < 8; ++v)
	{
		position[v] = i.V3(-4, 4);
		inv_mass[v] = float(i.Int(0, 3));
		penetration[v] = i.Range(-4, 1);
		plane[v] = Plane(Vec3::sAxisX(), float(v));
		index[v] = -1;
	}
	CollideSoftBodyVertexIterator vertices { StridedPtr<const Vec3>(position), StridedPtr<const float>(inv_mass), StridedPtr<Plane>(plane), StridedPtr<float>(penetration), StridedPtr<int>(index) };
	shape->CollideSoftBodyVertices(transform, scale, vertices, 8, 7);
	for (int v = 0; v < 8; ++v)
		o(plane[v].GetNormal(), plane[v].GetConstant(), penetration[v], index[v]);

	Vec3 normal = i.Dir();
	Plane surface(normal, i.Range(-2, 2));
	if (!sHasPlane(*shape)) // Not supported
	{
		float total, submerged;
		Vec3 center;
		shape->GetSubmergedVolume(transform, scale, surface, total, submerged, center JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
		o(total, submerged, center);
	}
}

/// The error of the settings, or the bytes of the shape with its children
void sCreate(In &i, Out &o)
{
	auto write = [&o](const ShapeSettings &inSettings) {
		ShapeSettings::ShapeResult result = inSettings.Create();
		std::string text = result.HasError()? std::string(result.GetError().c_str()) : std::string();
		if (result.IsValid())
		{
			std::ostringstream stream;
			StreamOutWrapper wrapper(stream);
			Shape::ShapeToIDMap shapes;
			Shape::MaterialToIDMap materials;
			result.Get()->SaveWithChildren(wrapper, shapes, materials);
			text = stream.str();
		}
		o(result.IsValid(), uint32(text.size()));
		for (char c : text)
			o(uint32(uint8(c))); };

	Vec3 normal = i.Dir();
	if (i.Int(0, 3) == 0)
		normal *= 1.01f;
	float constant = i.Range(-2, 2);
	Ref<PlaneShapeSettings> plane = new PlaneShapeSettings(Plane(normal, constant), nullptr, i.Range(0, 100));
	plane->mUserData = i.Bits();
	write(*plane);
	Ref<EmptyShapeSettings> empty = new EmptyShapeSettings(i.V3(-2, 2));
	empty->mUserData = i.Bits();
	write(*empty);
	Ref<SphereShapeSettings> sphere = new SphereShapeSettings(i.Range(-0.5f, 2));

	const ShapeSettings *inner[] = { nullptr, plane, empty, sphere, sphere, sphere };
	Vec3 scale = i.V3(0.1f, 2);
	if (i.Int(0, 3) == 0)
		scale.SetComponent(uint(i.Int(0, 2)), 1.0e-7f);
	Ref<ScaledShapeSettings> scaled = new ScaledShapeSettings(inner[i.Int(0, 5)], scale);
	scaled->mUserData = i.Bits();
	write(*scaled);
	Vec3 position = i.V3(-2, 2);
	Quat rotation = sRotation(i);
	const ShapeSettings *inner2[] = { nullptr, plane, empty, sphere, scaled, scaled };
	Ref<RotatedTranslatedShapeSettings> rotated = new RotatedTranslatedShapeSettings(position, rotation, inner2[i.Int(0, 5)]);
	rotated->mUserData = i.Bits();
	write(*rotated);
	Vec3 offset = i.V3(-2, 2);
	const ShapeSettings *inner3[] = { nullptr, plane, empty, sphere, rotated, rotated };
	OffsetCenterOfMassShapeSettings com(offset, inner3[i.Int(0, 5)]);
	com.SetEmbedded();
	com.mUserData = i.Bits();
	write(com);
}

/// Two shapes of which at most one has a plane
void sPair(In &i, Ref<Shape> &outShape1, Ref<Shape> &outShape2)
{
	bool plane1 = i.Int(0, 2) == 0;
	outShape1 = sShape(i, plane1);
	outShape2 = sShape(i, !plane1);
}

void sCollide(In &i, Out &o)
{
	TransformedShape context;
	context.mBodyID = BodyID(7);
	for (int n = 0; n < 3; ++n)
	{
		Ref<Shape> shape1, shape2;
		sPair(i, shape1, shape2);
		Vec3 scale1 = sScale(i, *shape1), scale2 = sScale(i, *shape2);
		Mat44 transform1 = i.Transform(2), transform2 = i.Transform(2);
		CollideShapeSettings settings;
		settings.mCollectFacesMode = i.Int(0, 2) == 0? ECollectFacesMode::NoFaces : ECollectFacesMode::CollectFaces;
		settings.mMaxSeparationDistance = i.Range(0, 2);
		SubShapeIDCreator id1 = sID(i), id2 = sID(i);
		AllHitCollisionCollector<CollideShapeCollector> all;
		all.SetContext(&context);
		CollisionDispatch::sCollideShapeVsShape(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, all, Filter(o));
		o(uint32(all.mHits.size()));
		for (const CollideShapeResult &hit : all.mHits)
			sWrite(o, hit);
	}
}

void sCast(In &i, Out &o)
{
	TransformedShape context;
	context.mBodyID = BodyID(7);
	for (int n = 0; n < 6; ++n)
	{
		Ref<Shape> shape1, shape2;
		sPair(i, shape1, shape2);
		Vec3 scale1 = sScale(i, *shape1), scale2 = sScale(i, *shape2);
		Mat44 transform2 = i.Transform(2), start = i.Transform(4);
		// About to the middle of shape 2
		Vec3 direction = i.V3(-2, 2) - 1.5f * start.GetTranslation();
		ShapeCastSettings settings;
		settings.mCollectFacesMode = i.Int(0, 2) == 0? ECollectFacesMode::NoFaces : ECollectFacesMode::CollectFaces;
		settings.mBackFaceModeConvex = i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
		settings.mUseShrunkenShapeAndConvexRadius = i.Int(0, 1) != 0;
		settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
		settings.mExtraConvexRadius = 0.1f * float(i.Int(0, 1));
		SubShapeIDCreator id1 = sID(i), id2 = sID(i);
		AllHitCollisionCollector<CastShapeCollector> all;
		all.SetContext(&context);
		int early_out = i.Int(0, 3);
		if (early_out < 2)
			all.ResetEarlyOutFraction(early_out == 0? 0.3f : -4.0f);
		ShapeCast cast(shape1, scale1, start, direction);
		CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, settings, shape2, scale2, Filter(o), transform2, id1, id2, all);
		o(uint32(all.mHits.size()));
		for (const ShapeCastResult &hit : all.mHits)
		{
			sWrite(o, static_cast<const CollideShapeResult &>(hit));
			o(hit.mFraction, hit.mIsBackFaceHit);
		}
	}
}
}

static Register sDecorators("phys.decorators", {
	{ "queries", sQueries },
	{ "rays", sRays },
	{ "volumes", sVolumes },
	{ "create", sCreate },
	{ "collide", sCollide },
	{ "cast", sCast },
});
