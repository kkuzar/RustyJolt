// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/UnorderedMap.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <sstream>

/// Records what it gets in its local space
class Probe final : public ConvexShape
{
public:
						Probe(Out &o, Vec3Arg inCenterOfMass) : ConvexShape(EShapeSubType::UserConvex1), mOut(o), mCenterOfMass(inCenterOfMass) { SetUserData(7); }

	Vec3				GetCenterOfMass() const override		{ return mCenterOfMass; }
	AABox				GetLocalBounds() const override			{ return AABox(Vec3::sReplicate(-1), Vec3::sReplicate(1)); }
	float				GetInnerRadius() const override			{ return 1; }
	MassProperties		GetMassProperties() const override		{ return { }; }
	Stats				GetStats() const override				{ return Stats(0, 0); }
	float				GetVolume() const override				{ return 1; }
	const Support *		GetSupportFunction(ESupportMode, SupportBuffer &, Vec3Arg) const override { return nullptr; }
	void				CollideSoftBodyVertices(Mat44Arg, Vec3Arg, const CollideSoftBodyVertexIterator &, uint, int) const override { }

	Vec3				GetSurfaceNormal(const SubShapeID &inID, Vec3Arg inPosition) const override
	{
		mOut(inID.GetValue(), inPosition);
		return inPosition;
	}

	void				GetSupportingFace(const SubShapeID &inID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inTransform, SupportingFace &outVertices) const override
	{
		mOut(inID.GetValue(), inDirection, inScale, inTransform);
		outVertices.push_back(inTransform * inDirection);
	}

	bool				CastRay(const RayCast &inRay, const SubShapeIDCreator &inID, RayCastResult &ioHit) const override
	{
		mOut(inRay.mOrigin, inRay.mDirection);
		if (ioHit.mFraction <= 0.5f)
			return false;
		ioHit.mFraction = 0.5f;
		ioHit.mSubShapeID2 = inID.GetID();
		return true;
	}

	void				CastRay(const RayCast &inRay, const RayCastSettings &, const SubShapeIDCreator &inID, CastRayCollector &ioCollector, const ShapeFilter &) const override
	{
		mOut(inRay.mOrigin, inRay.mDirection);
		RayCastResult hit;
		hit.mBodyID = TransformedShape::sGetBodyID(ioCollector.GetContext());
		hit.mFraction = 0.5f;
		hit.mSubShapeID2 = inID.GetID();
		ioCollector.AddHit(hit);
	}

	void				CollidePoint(Vec3Arg inPoint, const SubShapeIDCreator &inID, CollidePointCollector &ioCollector, const ShapeFilter &) const override
	{
		mOut(inPoint);
		ioCollector.AddHit({ TransformedShape::sGetBodyID(ioCollector.GetContext()), inID.GetID() });
	}

	void				CollectTransformedShapes(const AABox &inBox, Vec3Arg inPosition, QuatArg inRotation, Vec3Arg inScale, const SubShapeIDCreator &inID, TransformedShapeCollector &ioCollector, const ShapeFilter &inFilter) const override
	{
		mOut(inBox.mMin, inBox.mMax, inPosition, inRotation, inScale);
		ConvexShape::CollectTransformedShapes(inBox, inPosition, inRotation, inScale, inID, ioCollector, inFilter);
	}

	void				GetTrianglesStart(GetTrianglesContext &, const AABox &inBox, Vec3Arg inPosition, QuatArg inRotation, Vec3Arg inScale) const override
	{
		mOut(inBox.mMin, inBox.mMax, inPosition, inRotation, inScale);
	}

	void				SaveBinaryState(StreamOut &inStream) const override { Shape::SaveBinaryState(inStream); }
	void				SaveSubShapeState(ShapeList &outShapes) const override { outShapes = mChildren; }

	ShapeList			mChildren;

private:
	Out &				mOut;
	Vec3				mCenterOfMass;
};

static Vec3 sScale(In &i, bool inUniform)
{
	Vec3 scale = i.V3(0.5f, 2.0f);
	if (inUniform)
		scale = Vec3::sReplicate(scale.GetX());
	int signs = i.Int(0, 7);
	return scale * Vec3(signs & 1? -1.0f : 1.0f, signs & 2? -1.0f : 1.0f, signs & 4? -1.0f : 1.0f);
}

/// Near the origin, or so far away that single precision is not sufficient
static RVec3 sPosition(In &i)
{
	double range = i.Int(0, 1) != 0? 1.0e6 : 10.0;
	double x = i.RangeD(-range, range), y = i.RangeD(-range, range), z = i.RangeD(-range, range);
	return RVec3(DVec3(x, y, z));
}

static TransformedShape sPlace(In &i, const Shape *inShape, bool inUniform)
{
	RVec3 position = sPosition(i);
	Quat rotation = i.Rot();
	Vec3 scale = sScale(i, inUniform);
	SubShapeIDCreator id;
	if (i.Int(0, 1) != 0)
		id = id.PushID(i.Int(0, 7), 3);
	TransformedShape ts(position, rotation, inShape, BodyID(i.Int(0, 100)), id);
	ts.SetShapeScale(scale);
	return ts;
}

static Ref<Shape> sShape(In &i, bool &outSphere)
{
	outSphere = i.Int(0, 1) != 0;
	if (outSphere)
		return new SphereShape(i.Range(0.5f, 1.5f));
	Vec3 half_extent = i.V3(0.5f, 1.5f);
	return new BoxShape(half_extent, i.Range(0.0f, 0.1f));
}

static void sPut(Out &o, const TransformedShape &inTS)
{
	o(inTS.mShapePositionCOM, inTS.mShapeRotation, inTS.GetShapeScale(), inTS.mBodyID.GetIndexAndSequenceNumber(), inTS.mSubShapeIDCreator.GetID().GetValue());
}

static void sPut(Out &o, const CollideShapeResult &inR)
{
	o(inR.mContactPointOn1, inR.mContactPointOn2, inR.mPenetrationAxis, inR.mPenetrationDepth, inR.mSubShapeID1.GetValue(), inR.mSubShapeID2.GetValue(), inR.mBodyID2.GetIndexAndSequenceNumber());
	for (const CollideShapeResult::Face *face : { &inR.mShape1Face, &inR.mShape2Face })
	{
		o(uint32(face->size()));
		for (Vec3 v : *face)
			o(v);
	}
}

static void sTransforms(In &i, Out &o)
{
	Ref<Probe> probe = new Probe(o, i.V3(-1, 1));
	TransformedShape ts = sPlace(i, probe, false);
	RMat44 world = ts.GetWorldTransform();
	AABox bounds = ts.GetWorldSpaceBounds();
	o(ts.GetCenterOfMassTransform(), ts.GetInverseCenterOfMassTransform(), world, bounds.mMin, bounds.mMax);
	ts.SetWorldTransform(world);
	sPut(o, ts);
	RVec3 position = sPosition(i);
	Quat rotation = i.Rot();
	ts.SetWorldTransform(position, rotation, sScale(i, false));
	sPut(o, ts);
}

static void sQueries(In &i, Out &o)
{
	Ref<Probe> probe = new Probe(o, Vec3::sZero());
	TransformedShape ts = sPlace(i, probe, false);
	RVec3 point = ts.mShapePositionCOM + i.V3(-3, 3);
	Vec3 direction = i.V3(-3, 3);

	RayCastResult hit;
	RRayCast ray(point, direction);
	for (int n = 0; n < 2; ++n)
	{
		bool is_hit = ts.CastRay(ray, hit);
		o(is_hit, hit.mFraction, hit.mBodyID.GetIndexAndSequenceNumber(), hit.mSubShapeID2.GetValue());
	}
	AllHitCollisionCollector<CastRayCollector> rays;
	ts.CastRay(ray, RayCastSettings(), rays);
	o(rays.mHits[0].mFraction, rays.mHits[0].mBodyID.GetIndexAndSequenceNumber(), rays.mHits[0].mSubShapeID2.GetValue());
	AllHitCollisionCollector<CollidePointCollector> points;
	ts.CollidePoint(point, points);
	o(points.mHits[0].mBodyID.GetIndexAndSequenceNumber(), points.mHits[0].mSubShapeID2.GetValue());

	AABox box(Vec3(point), 1.5f);
	AllHitCollisionCollector<TransformedShapeCollector> shapes;
	ts.CollectTransformedShapes(box, shapes);
	sPut(o, shapes.mHits[0]);
	Shape::GetTrianglesContext context;
	ts.GetTrianglesStart(context, box, point);

	SubShapeID id = ts.mSubShapeIDCreator.PushID(5, 4).GetID();
	o(ts.GetWorldSpaceSurfaceNormal(id, point));
	Shape::SupportingFace face;
	ts.GetSupportingFace(id, direction, point, face);
	o(face[0]);
	o(ts.GetSubShapeUserData(id));
	SubShapeID remainder;
	TransformedShape child = ts.GetSubShapeTransformedShape(id, remainder);
	sPut(o, child);
	o(remainder.GetValue());
}

static void sShapeCasts(In &i, Out &o)
{
	Ref<Probe> probe = new Probe(o, i.V3(-1, 1));
	Vec3 scale = sScale(i, false);
	RVec3 position = sPosition(i);
	Quat rotation = i.Rot();
	Vec3 direction = i.V3(-3, 3);
	float fraction = i.Range(0, 1);
	RShapeCast r_cast = RShapeCast::sFromWorldTransform(probe, scale, RMat44::sRotationTranslation(rotation, position), direction);
	o(r_cast.mCenterOfMassStart, r_cast.GetPointOnRay(fraction), r_cast.mShapeWorldBounds.mMin, r_cast.mShapeWorldBounds.mMax);
	Mat44 transform = i.Transform(10);
	ShapeCast cast = ShapeCast::sFromWorldTransform(probe, scale, transform, direction);
	for (const ShapeCast &c : { cast, cast.PostTransformed(transform) })
		o(c.mCenterOfMassStart, c.mDirection, c.GetPointOnRay(fraction), c.mShapeWorldBounds.mMin, c.mShapeWorldBounds.mMax);
}

/// Two shapes, the second one near the first
struct Pair
{
	explicit			Pair(In &i)
	{
		bool sphere1, sphere2;
		mShape1 = sShape(i, sphere1);
		mShape2 = sShape(i, sphere2);
		mTS2 = sPlace(i, mShape2, sphere2);
		mScale1 = sScale(i, sphere1);
		Quat rotation = i.Rot();
		mTransform1 = RMat44::sRotationTranslation(rotation, mTS2.mShapePositionCOM + i.V3(-2, 2));
		mBaseOffset = mTS2.mShapePositionCOM;
		if (i.Int(0, 1) != 0)
			mBaseOffset += i.V3(-1, 1);
		mFaces = i.Int(0, 1) != 0? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
	}

	Ref<Shape>			mShape1, mShape2;
	TransformedShape	mTS2;
	Vec3				mScale1;
	RMat44				mTransform1;
	RVec3				mBaseOffset;
	ECollectFacesMode	mFaces;
};

static void sCollide(In &i, Out &o)
{
	Pair p(i);
	CollideShapeSettings settings;
	settings.mCollectFacesMode = p.mFaces;
	settings.mMaxSeparationDistance = i.Range(0, 1);
	AllHitCollisionCollector<CollideShapeCollector> hits;
	p.mTS2.CollideShape(p.mShape1, p.mScale1, p.mTransform1, settings, p.mBaseOffset, hits);
	o(uint32(hits.mHits.size()));
	for (const CollideShapeResult &hit : hits.mHits)
		sPut(o, hit);
}

static void sCast(In &i, Out &o)
{
	Pair p(i);
	Vec3 offset = i.V3(-4, 4);
	ShapeCastSettings settings;
	settings.mCollectFacesMode = p.mFaces;
	settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
	RShapeCast cast(p.mShape1, p.mScale1, p.mTransform1.PostTranslated(-offset), 2.0f * offset);
	AllHitCollisionCollector<CastShapeCollector> hits;
	p.mTS2.CastShape(cast, settings, p.mBaseOffset, hits);
	o(uint32(hits.mHits.size()));
	for (const ShapeCastResult &hit : hits.mHits)
	{
		o(hit.mFraction, hit.mIsBackFaceHit);
		sPut(o, hit);
	}
}

static void sStream(In &i, Out &o)
{
	Ref<PhysicsMaterial> material = new PhysicsMaterialSimple("Material", Color(i.Bits()));
	Ref<SphereShape> sphere = new SphereShape(i.Range(0.5f, 1.5f), material);
	sphere->SetUserData(i.Bits());
	sphere->SetDensity(i.Range(1, 2000));
	Vec3 half_extent = i.V3(0.0f, 1.5f);
	Ref<BoxShape> box = new BoxShape(half_extent, i.Range(0.0f, 0.1f), i.Int(0, 1) != 0? material : nullptr);
	Ref<Probe> parent = new Probe(o, Vec3::sZero());
	parent->SetMaterial(material);
	for (int n = i.Int(0, 5); n > 0; --n)
	{
		const Shape *children[] = { nullptr, sphere, box };
		parent->mChildren.push_back(children[i.Int(0, 2)]);
	}

	std::stringstream data;
	StreamOutWrapper stream(data);
	Shape::ShapeToIDMap shapes;
	Shape::MaterialToIDMap materials;
	for (const Ref<Shape> &shape : { Ref<Shape>(parent), Ref<Shape>(sphere), Ref<Shape>(box), Ref<Shape>(parent) })
		shape->SaveWithChildren(stream, shapes, materials);
	std::string bytes = data.str();
	o(uint32(bytes.size()));
	for (char byte : bytes)
		o(uint32(uint8(byte)));
}

static Register sShapeStream("phys.shape_stream", { { "shapes", sStream } });

static Register sTransformedShape("phys.transformed_shape", {
	{ "transforms", sTransforms },
	{ "queries", sQueries },
	{ "shape_casts", sShapeCasts },
	{ "collide_shape", sCollide },
	{ "cast_shape", sCast },
});
