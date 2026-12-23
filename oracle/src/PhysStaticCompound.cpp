// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/HashCombine.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/UnorderedMap.h>
#include <Jolt/Core/UnorderedSet.h>
#include <Jolt/Geometry/OrientedBox.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideShapeVsShapePerLeaf.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVertexIterator.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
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

/// Often on a grid, so that distances and centers are equal; only the result is recorded after one word
Vec3 sPosition(In &i)
{
	In raw(i.Bits());
	Vec3 position = raw.V3(-4, 4);
	if (raw.Int(0, 1) == 0)
		position = Vec3(round(position.GetX()), round(position.GetY()), 0);
	sPush(i.mWords, position);
	return position;
}

/// Which static shapes to make. They do not collide with each other, and a path in a mesh needs a triangle.
enum class EStatic { None, Plane, Any };

RefConst<Shape> sCompound(In &i, EStatic inStatic, int inDepth);

/// A shape without children, or a compound when inDepth > 0. One in two is in a decorator.
RefConst<Shape> sShape(In &i, EStatic inStatic, int inDepth)
{
	RefConst<Shape> shape;
	switch (i.Int(inStatic == EStatic::Any? -1 : inStatic == EStatic::Plane? 0 : 1, inDepth > 0? 10 : 8))
	{
	case -1: // 8 triangles
		{
			VertexList vertices;
			IndexedTriangleList triangles;
			for (int v = 0; v < 9; ++v)
				vertices.push_back(Float3(1.5f * float(v % 3 - 1), i.Range(-0.5f, 0.5f), 1.5f * float(v / 3 - 1)));
			for (uint32 v : { 0, 1, 3, 4 })
			{
				triangles.push_back(IndexedTriangle(v, v + 3, v + 4, 0));
				triangles.push_back(IndexedTriangle(v, v + 4, v + 1, 0));
			}
			shape = MeshShapeSettings(vertices, triangles).Create().Get();
		}
		break;
	case 0:
		{
			Vec3 normal = i.Dir();
			float constant = i.Range(-1, 1);
			shape = new PlaneShape(Plane(normal, constant), nullptr, i.Range(1, 5));
		}
		break;
	case 1:
	case 2:
	case 3:
		shape = new BoxShape(i.V3(0.2f, 1.5f));
		break;
	case 4:
	case 5:
		shape = new SphereShape(i.Range(0.2f, 1.5f));
		break;
	case 6:
		{
			Array<Vec3> points;
			for (int n = 0; n < 6; ++n)
			{
				float sign = n & 1? 1.0f : -1.0f;
				Vec3 point = Vec3::sZero();
				point.SetComponent(n / 2, sign);
				point += i.V3(-0.3f, 0.3f);
				points.push_back(Vec3(point.GetX(), point.GetY(), point.GetZ())); // SetComponent does not set W, which is saved
			}
			shape = ConvexHullShapeSettings(points).Create().Get();
		}
		break;
	case 7:
		shape = new EmptyShape(i.V3(-2, 2));
		break;
	case 8:
		{
			float half_height = i.Range(0.2f, 1.5f);
			shape = new CapsuleShape(half_height, i.Range(0.2f, 1));
		}
		break;
	default:
		shape = sCompound(i, inStatic, inDepth - 1);
		break;
	}
	switch (i.Int(0, 5))
	{
	case 0:
		shape = new ScaledShape(shape, sScale(i, *shape));
		break;
	case 1:
		{
			Vec3 position = i.V3(-2, 2);
			shape = new RotatedTranslatedShape(position, sRotation(i), shape);
		}
		break;
	case 2:
		shape = new OffsetCenterOfMassShape(shape, i.V3(-2, 2));
		break;
	default:
		break;
	}
	const_cast<Shape *>(shape.GetPtr())->SetUserData(i.Bits());
	return shape;
}

RefConst<Shape> sCompound(In &i, EStatic inStatic, int inDepth)
{
	int count = i.Int(2, inDepth > 0? 5 : 3);
	if (inDepth > 0 && i.Int(0, 7) == 0)
		count += 6; // The world space bounds are then those of the local ones
	StaticCompoundShapeSettings settings;
	settings.SetEmbedded();
	for (int n = 0; n < count; ++n)
	{
		Vec3 position = sPosition(i);
		Quat rotation = sRotation(i);
		RefConst<Shape> shape = sShape(i, inStatic, inDepth);
		settings.AddShape(position, rotation, shape, i.Bits());
	}
	settings.mUserData = i.Bits();
	return settings.Create().Get();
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

/// The path to one of the shapes without children
SubShapeID sLeaf(In &i, const Shape &inShape)
{
	AllHitCollisionCollector<TransformedShapeCollector> collector;
	inShape.CollectTransformedShapes(AABox::sBiggest(), Vec3::sZero(), Quat::sIdentity(), Vec3::sOne(), SubShapeIDCreator(), collector, { });
	uint32 bits = i.Bits();
	return collector.mHits.empty()? SubShapeID() : collector.mHits[bits % collector.mHits.size()].mSubShapeIDCreator.GetID();
}

void sQueries(In &i, Out &o)
{
	RefConst<Shape> shape = sCompound(i, EStatic::Plane, 1);
	const StaticCompoundShape *compound = static_cast<const StaticCompoundShape *>(shape.GetPtr());
	AABox local = shape->GetLocalBounds();
	o(shape->GetCenterOfMass(), local.mMin, local.mMax, shape->GetSubShapeIDBitsRecursive(), shape->GetInnerRadius(), shape->GetVolume(), shape->MustBeStatic());
	MassProperties mass = shape->GetMassProperties();
	Shape::VisitedShapes visited;
	o(mass.mMass, mass.mInertia, shape->GetStatsRecursive(visited).mNumTriangles, shape->GetUserData());

	Vec3 scale = sScale(i, *shape), any_scale = i.V3(-2, 2);
	Mat44 transform = i.Transform(10);
	AABox world = shape->GetWorldSpaceBounds(transform, scale);
	o(world.mMin, world.mMax, shape->IsValidScale(scale), shape->IsValidScale(any_scale), shape->MakeScaleValid(any_scale), shape->MakeScaleValid(any_scale * Vec3(1, 0, 1)), shape->IsValidScale(Vec3(1, 0, 1)));

	for (int n = 0; n < 3; ++n)
	{
		SubShapeID id = sLeaf(i, *shape), remainder;
		uint32 index = compound->GetSubShapeIndexFromID(id, remainder);
		o(index, remainder.GetValue(), compound->GetCompoundUserData(index), compound->GetSubShapeIDFromIndex(int(index), SubShapeIDCreator().PushID(5, 3)).GetID().GetValue());
		const Shape *leaf = shape->GetLeafShape(id, remainder);
		o(uint32(leaf->GetSubType()), remainder.GetValue(), shape->GetSubShapeUserData(id));
		o(shape->GetSurfaceNormal(id, i.V3(-2, 2)));
		Shape::SupportingFace face;
		shape->GetSupportingFace(id, i.V3(-1, 1), scale, transform, face);
		sWrite(o, face);
		sWrite(o, shape->GetSubShapeTransformedShape(id, transform.GetTranslation(), transform.GetQuaternion(), scale, remainder));
		o(remainder.GetValue());
	}

	uint indices[16];
	Vec3 center = i.V3(-4, 4), extent = i.V3(0, 4);
	int max_indices = i.Int(1, 16);
	AABox box(center - extent, center + extent);
	auto write = [&](int inCount) {
		o(inCount);
		for (int n = 0; n < inCount; ++n)
			o(uint32(indices[n])); };
	write(compound->GetIntersectingSubShapes(box, indices, max_indices));
	Mat44 orientation = i.Transform(4);
	write(compound->GetIntersectingSubShapes(OrientedBox(orientation, extent), indices, max_indices));

	TransformedShape context;
	context.mBodyID = BodyID(7);
	AllHitCollisionCollector<TransformedShapeCollector> collector;
	collector.SetContext(&context);
	AABox world_box(transform.GetTranslation() + center - extent, transform.GetTranslation() + center + extent);
	shape->CollectTransformedShapes(world_box, transform.GetTranslation(), transform.GetQuaternion(), scale, sID(i), collector, Filter(o));
	o(uint32(collector.mHits.size()));
	shape->TransformShape(transform.PreScaled(scale), collector);
	o(uint32(collector.mHits.size()));
	for (const TransformedShape &ts : collector.mHits)
		sWrite(o, ts);
}

/// Takes one of the collectors. With the closest hit the walk gets shorter with each hit.
template <class C> C &sCollector(In &i, AllHitCollisionCollector<C> &inAll, ClosestHitCollisionCollector<C> &inOne)
{
	if (i.Int(0, 1) != 0)
		return inOne;
	return inAll;
}

void sRays(In &i, Out &o)
{
	RefConst<Shape> shape = sCompound(i, EStatic::Any, 1);
	TransformedShape context;
	context.mBodyID = BodyID(7);
	for (int n = 0; n < 4; ++n)
	{
		Vec3 origin = i.V3(-6, 6);
		RayCast ray { origin, i.V3(-6, 6) - 1.5f * origin };
		SubShapeIDCreator id = sID(i);
		RayCastResult hit;
		hit.mFraction = i.Range(0.2f, 1);
		bool is_hit = shape->CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeConvex = i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
		settings.mTreatConvexAsSolid = i.Int(0, 1) != 0;
		AllHitCollisionCollector<CastRayCollector> all;
		ClosestHitCollisionCollector<CastRayCollector> one;
		CastRayCollector &collector = sCollector(i, all, one);
		collector.SetContext(&context);
		if (i.Int(0, 3) == 0)
			collector.ResetEarlyOutFraction(0.0f);
		shape->CastRay(ray, settings, id, collector, Filter(o));
		if (one.HadHit())
			all.mHits.push_back(one.mHit);
		o(uint32(all.mHits.size()));
		for (const RayCastResult &h : all.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());

		AllHitCollisionCollector<CollidePointCollector> points;
		points.SetContext(&context);
		shape->CollidePoint(i.V3(-4, 4), id, points, Filter(o));
		o(uint32(points.mHits.size()));
		for (const CollidePointResult &h : points.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mSubShapeID2.GetValue());
	}
}

void sVolumes(In &i, Out &o)
{
	RefConst<Shape> shape = sCompound(i, EStatic::Any, 1);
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
	if (!shape->MustBeStatic()) // Not supported
	{
		float total, submerged;
		Vec3 center;
		shape->GetSubmergedVolume(transform, scale, surface, total, submerged, center JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
		o(total, submerged, center);
	}
}

/// The hash of the error or of the bytes of the shape with its children
void sWrite(Out &o, const Shape::ShapeResult &inResult)
{
	auto save = [](const Shape *inShape) {
		std::ostringstream stream;
		StreamOutWrapper wrapper(stream);
		Shape::ShapeToIDMap shapes;
		Shape::MaterialToIDMap materials;
		inShape->SaveWithChildren(wrapper, shapes, materials);
		return stream.str(); };

	std::string text;
	if (inResult.IsValid())
	{
		text = save(inResult.Get());
		std::istringstream stream(text);
		StreamInWrapper wrapper(stream);
		Shape::IDToShapeMap shapes;
		Shape::IDToMaterialMap materials;
		o(save(Shape::sRestoreWithChildren(wrapper, shapes, materials).Get()) == text);
	}
	else
		text = inResult.GetError().c_str();
	o(inResult.IsValid(), uint32(text.size()), HashBytes(text.data(), uint(text.size())));
}

/// Settings with 0 to 6 children, each a wrong or correct shape. Without a shape C++ crashes when there are more.
void sCreate(In &i, Out &o)
{
	Ref<ShapeSettings> children[5];
	children[1] = new SphereShapeSettings(i.Range(0.5f, 2));
	children[2] = new BoxShapeSettings(i.V3(0.1f, 2));
	children[3] = new EmptyShapeSettings(i.V3(-2, 2));
	children[4] = new SphereShapeSettings(-1.0f);
	for (int level = 0; level < 2; ++level)
	{
		Ref<StaticCompoundShapeSettings> settings = new StaticCompoundShapeSettings;
		int count = level == 0? i.Int(2, 6) : i.Int(0, 4);
		for (int n = 0; n < count; ++n)
		{
			int child = i.Int(0, count == 1? 3 : 30);
			bool origin = i.Int(0, 2) == 0;
			Vec3 position = sPosition(i);
			Quat rotation = sRotation(i);
			if (origin)
				position = Vec3::sZero();
			settings->AddShape(position, rotation, child == 0 && count == 1? nullptr : child == 30? children[4] : children[1 + child % 3], i.Bits());
		}
		settings->mUserData = i.Bits();
		sWrite(o, settings->Create());
		if (level == 0)
			children[1] = settings;
	}
}

/// The tree of many children
void sTree(In &i, Out &o)
{
	Ref<Shape> sphere = new SphereShape(i.Range(0.1f, 2));
	StaticCompoundShapeSettings settings;
	settings.SetEmbedded();
	int count = i.Int(5, 40);
	bool same = i.Int(0, 7) == 0; // No plane splits them
	Vec3 position = Vec3::sZero();
	for (int n = 0; n < count; ++n)
	{
		if (n == 0 || !same)
			position = sPosition(i);
		settings.AddShape(position, Quat::sIdentity(), sphere);
	}
	Shape::ShapeResult result = settings.Create();
	sWrite(o, result);
	uint indices[40];
	int found = static_cast<const StaticCompoundShape *>(result.Get().GetPtr())->GetIntersectingSubShapes(AABox(Vec3::sReplicate(-2), Vec3::sReplicate(3)), indices, 40);
	o(found);
	for (int n = 0; n < found; ++n)
		o(uint32(indices[n]));
}

void sScaleShape(In &i, Out &o)
{
	RefConst<Shape> shape = i.Int(0, 2) == 0? sShape(i, EStatic::None, 1) : sCompound(i, EStatic::None, 1);
	for (int n = 0; n < 3; ++n)
	{
		Vec3 scale = i.V3(-2, 2);
		scale = scale.GetSign() * Vec3::sMax(scale.Abs(), Vec3::sReplicate(0.1f)); // Near 0 the rotations are not exact
		switch (i.Int(0, 6))
		{
		case 0:		scale = sScale(i, *shape);			break;
		case 1:		scale = Vec3::sZero();				break;
		case 2:		scale = Vec3::sReplicate(1.0f);		break;
		default:	break;
		}
		sWrite(o, shape->ScaleShape(scale));
	}
}

/// Two shapes of which at least one is a compound, and at most one has static shapes
void sPair(In &i, RefConst<Shape> &outShape1, RefConst<Shape> &outShape2)
{
	EStatic static1 = EStatic::None, static2 = EStatic::Any;
	if (i.Int(0, 2) == 0)
		std::swap(static1, static2);
	int compounds = i.Int(0, 2);
	outShape1 = compounds == 0? sShape(i, static1, 0) : sCompound(i, static1, compounds == 1? 1 : 0);
	outShape2 = compounds == 1? sShape(i, static2, 0) : sCompound(i, static2, compounds == 0? 1 : 0);
}

void sCollide(In &i, Out &o)
{
	TransformedShape context;
	context.mBodyID = BodyID(7);
	RefConst<Shape> shape1, shape2;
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

/// At most one hit for each pair of shapes without children
void sPerLeaf(In &i, Out &o)
{
	RefConst<Shape> shape1, shape2;
	sPair(i, shape1, shape2);
	Vec3 scale1 = sScale(i, *shape1), scale2 = sScale(i, *shape2);
	Mat44 transform1 = i.Transform(2), transform2 = i.Transform(2);
	CollideShapeSettings settings;
	settings.mMaxSeparationDistance = i.Range(0, 1);
	SubShapeIDCreator id1 = sID(i), id2 = sID(i);
	bool any = i.Int(0, 1) != 0;
	TransformedShape context;
	context.mBodyID = BodyID(7);
	AllHitCollisionCollector<CollideShapeCollector> all;
	ClosestHitCollisionCollector<CollideShapeCollector> one;
	CollideShapeCollector &collector = sCollector(i, all, one);
	collector.SetContext(&context);
	if (any)
		CollideShapeVsShapePerLeaf<AnyHitCollisionCollector<CollideShapeCollector>>(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, collector, Filter(o));
	else
		CollideShapeVsShapePerLeaf<ClosestHitCollisionCollector<CollideShapeCollector>>(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, collector, Filter(o));
	if (one.HadHit())
		all.mHits.push_back(one.mHit);
	o(uint32(all.mHits.size()));
	for (const CollideShapeResult &hit : all.mHits)
		sWrite(o, hit);
}

void sCast(In &i, Out &o)
{
	TransformedShape context;
	context.mBodyID = BodyID(7);
	RefConst<Shape> shape1, shape2;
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
	ClosestHitCollisionCollector<CastShapeCollector> one;
	CastShapeCollector &collector = sCollector(i, all, one);
	collector.SetContext(&context);
	int early_out = i.Int(0, 3);
	if (early_out < 2)
		collector.ResetEarlyOutFraction(early_out == 0? 0.3f : -4.0f);
	ShapeCast cast(shape1, scale1, start, direction);
	CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, settings, shape2, scale2, Filter(o), transform2, id1, id2, collector);
	if (one.HadHit())
		all.mHits.push_back(one.mHit);
	o(uint32(all.mHits.size()));
	for (const ShapeCastResult &hit : all.mHits)
	{
		sWrite(o, static_cast<const CollideShapeResult &>(hit));
		o(hit.mFraction, hit.mIsBackFaceHit);
	}
}
}

static Register sStaticCompound("phys.static_compound", {
	{ "queries", sQueries },
	{ "rays", sRays },
	{ "volumes", sVolumes },
	{ "create", sCreate },
	{ "tree", sTree },
	{ "scale_shape", sScaleShape },
	{ "collide", sCollide },
	{ "per_leaf", sPerLeaf },
	{ "cast", sCast },
});
