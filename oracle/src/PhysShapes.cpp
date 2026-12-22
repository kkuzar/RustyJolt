// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Geometry/RayAABox.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVertexIterator.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ScaleHelpers.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <sstream>

/// Records only the value that inDraw returns, and a word before it
template <class D>
static auto sRecord(In &i, const D &inDraw)
{
	In raw(i.Bits());
	auto v = inDraw(raw);
	sPush(i.mWords, v);
	return v;
}

using Points = StaticArray<Vec3, 8>;

/// The hull of points with a convex radius: a shape of the application, which uses all functions of ConvexShape
class PointsShape final : public ConvexShape
{
public:
						PointsShape(const Points &inPoints, float inConvexRadius) : ConvexShape(EShapeSubType::UserConvex1), mPoints(inPoints), mConvexRadius(inConvexRadius) { }

	AABox				GetLocalBounds() const override
	{
		AABox bounds;
		for (Vec3 p : mPoints)
			bounds.Encapsulate(p);
		bounds.ExpandBy(Vec3::sReplicate(mConvexRadius));
		return bounds;
	}

	const Support *		GetSupportFunction(ESupportMode inMode, SupportBuffer &inBuffer, Vec3Arg inScale) const override
	{
		return new (&inBuffer) Hull(mPoints, inScale, ScaleHelpers::ScaleConvexRadius(mConvexRadius, inScale), inMode == ESupportMode::IncludeConvexRadius);
	}

	float				GetInnerRadius() const override			{ return mConvexRadius; }
	MassProperties		GetMassProperties() const override		{ return { }; }
	Vec3				GetSurfaceNormal(const SubShapeID &, Vec3Arg inPosition) const override { return inPosition; }
	Stats				GetStats() const override				{ return Stats(0, 0); }
	float				GetVolume() const override				{ return 0; }
	void				CollideSoftBodyVertices(Mat44Arg, Vec3Arg, const CollideSoftBodyVertexIterator &, uint, int) const override { }
#ifdef JPH_DEBUG_RENDERER
	void				Draw(DebugRenderer *, RMat44Arg, Vec3Arg, ColorArg, bool, bool) const override { }
#endif

private:
	/// As HullNoConvex, or with the radius in the support points
	class Hull final : public Support
	{
	public:
						Hull(const Points &inPoints, Vec3Arg inScale, float inRadius, bool inInclude) : mRadius(inRadius), mInclude(inInclude)
		{
			for (Vec3 p : inPoints)
				mPoints.push_back(inScale * p);
		}

		Vec3			GetSupport(Vec3Arg inDirection) const override
		{
			Vec3 support = Vec3::sZero();
			float best_dot = -FLT_MAX;
			for (Vec3 p : mPoints)
			{
				float dot = p.Dot(inDirection);
				if (dot > best_dot)
				{
					best_dot = dot;
					support = p;
				}
			}
			float length = inDirection.Length();
			return mInclude && length > 0.0f? support + (mRadius / length) * inDirection : support;
		}

		float			GetConvexRadius() const override		{ return mInclude? 0.0f : mRadius; }

		Points			mPoints;
		float			mRadius;
		bool			mInclude;
	};

	Points				mPoints;
	float				mConvexRadius;
};

/// A sphere, a box or points, with a valid scale. Half of them have sizes that are multiples of 0.5, so that they touch
/// exactly or are flat, and one in three has no scale. These choices are not recorded, only the values.
struct ShapeAndScale
{
	explicit			ShapeAndScale(In &i, int inMaxType = 2)
	{
		In raw(i.Bits());
		bool grid = raw.Int(0, 1) == 0;
		auto number = [&](int inMin, int inMax) { return grid? 0.5f * float(raw.Int(inMin, inMax)) : raw.Range(0.5f * float(inMin), 0.5f * float(inMax)); };
		auto vector = [&](int inMin, int inMax) { float x = number(inMin, inMax), y = number(inMin, inMax), z = number(inMin, inMax); return Vec3(x, y, z); };
		auto rec = [&](auto inV) { sPush(i.mWords, inV); return inV; };

		int type = rec(raw.Int(0, inMaxType));
		float density = rec(raw.Range(1, 2000));
		if (type == 0)
			mShape = new SphereShape(rec(number(1, 4)));
		else
		{
			float radius = rec(raw.Int(0, 2) == 0? 0.0f : raw.Range(0, 0.2f));
			if (type == 1)
				mShape = new BoxShape(rec(vector(0, 4)), radius);
			else
			{
				Points points;
				for (int n = rec(raw.Int(1, 8)); n > 0; --n)
					points.push_back(rec(vector(-3, 3)));
				mShape = new PointsShape(points, radius);
			}
		}
		mShape->SetDensity(density);

		mScale = Vec3::sOne();
		if (raw.Int(0, 2) != 0)
		{
			auto sign = [&]() { return raw.Int(0, 1) == 0? 1.0f : -1.0f; };
			float s = grid? 1.0f : raw.Range(0.5f, 2), x = sign(), y = sign(), z = sign();
			mScale = s * Vec3(x, y, z);
			if (type != 0 && raw.Int(0, 1) == 0)
			{
				x = number(1, 4); y = number(1, 4); z = number(1, 4);
				mScale *= Vec3(x, y, z);
			}
		}
		sPush(i.mWords, mScale);
	}

	Ref<ConvexShape>	mShape;
	Vec3				mScale;
};

/// No transform, a translation by multiples of 0.5, or any one
static Mat44 sTransform(In &i, float inRange)
{
	return sRecord(i, [inRange](In &raw) {
		int type = raw.Int(0, 3);
		if (type == 0)
			return Mat44::sIdentity();
		if (type == 1)
		{
			int x = raw.Int(-3, 3), y = raw.Int(-3, 3), z = raw.Int(-3, 3);
			return Mat44::sTranslation(0.5f * Vec3(float(x), float(y), float(z)));
		}
		Quat q = raw.Rot();
		return Mat44::sRotationTranslation(q, raw.V3(-inRange, inRange)); });
}

/// A point near the shapes, one in two times with multiples of 0.5
static Vec3 sPoint(In &i)
{
	return sRecord(i, [](In &raw) {
		if (raw.Int(0, 1) == 0)
			return raw.V3(-2, 2);
		int x = raw.Int(-4, 4), y = raw.Int(-4, 4), z = raw.Int(-4, 4);
		return 0.5f * Vec3(float(x), float(y), float(z)); });
}

static SubShapeIDCreator sID(In &i)
{
	return SubShapeIDCreator().PushID(uint32(i.Int(0, 15)), 4);
}

/// One in four collectors starts with an early out fraction of inValues
template <class C>
static void sSetCollector(In &i, C &ioCollector, TransformedShape &ioContext, std::array<float, 4> inValues)
{
	ioContext.mBodyID = BodyID(uint32(i.Int(0, 100)));
	if (i.Int(0, 1) == 0)
		ioCollector.SetContext(&ioContext);
	int early_out = i.Int(0, 15);
	if (early_out < 4)
		ioCollector.ResetEarlyOutFraction(inValues[size_t(early_out)]);
}

namespace { // Another file has a type with this name
struct Filter final : public ShapeFilter
{
	bool				ShouldCollide(const Shape *, const SubShapeID &inID) const override { return inID.GetValue() != SubShapeIDCreator().PushID(0, 4).GetID().GetValue(); }
};
}

static const std::array<float, 4> cFractions { 0.0f, 0.25f, 0.5f, -0.1f };

static void sRays(In &i, Out &o, const Shape &inShape)
{
	for (int n = 0; n < 6; ++n)
	{
		// No ray that meets the sides of a box at both 0 and -0: there NEON can select the other zero
		In raw(i.Bits());
		Vec3 origin, end;
		bool zeros[2];
		do
		{
			origin = sPoint(raw);
			end = sPoint(raw);
			AABox bounds = inShape.GetLocalBounds();
			RayInvDirection inv(end - origin);
			zeros[0] = zeros[1] = false;
			for (Vec3 t : { (bounds.mMin - origin) * inv.mInvDirection, (bounds.mMax - origin) * inv.mInvDirection })
				for (int a = 0; a < 3; ++a)
					if (t[a] == 0.0f && inv.mIsParallel[a] == 0)
						zeros[std::signbit(t[a])] = true;
		} while (!cIsReference && inShape.GetSubType() == EShapeSubType::Box && zeros[0] && zeros[1]);
		sPush(i.mWords, origin);
		sPush(i.mWords, end);
		RayCast ray { origin, end - origin };
		SubShapeIDCreator id = sID(i);

		RayCastResult hit;
		hit.mFraction = sRecord(i, [](In &raw) { return raw.Int(0, 3) == 0? 0.25f : 1.0f; });
		bool is_hit = inShape.CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeConvex = i.Int(0, 2) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
		settings.mTreatConvexAsSolid = i.Int(0, 1) != 0;
		TransformedShape context;
		AllHitCollisionCollector<CastRayCollector> all;
		sSetCollector(i, all, context, cFractions);
		inShape.CastRay(ray, settings, id, all, Filter());
		o(uint32(all.mHits.size()));
		for (const RayCastResult &h : all.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());

		// The front hit lowers the early out fraction before the test of the back
		ClosestHitCollisionCollector<CastRayCollector> closest;
		inShape.CastRay(ray, settings, id, closest);
		o(closest.HadHit(), closest.mHit.mFraction);

		AllHitCollisionCollector<CollidePointCollector> points;
		sSetCollector(i, points, context, cFractions);
		inShape.CollidePoint(end, id, points, Filter());
		o(uint32(points.mHits.size()));
		for (const CollidePointResult &h : points.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mSubShapeID2.GetValue());
	}
}

/// All triangles, in two calls when there are more than 100. The vertices are combined to one number, except the first ones.
static void sTriangles(In &i, Out &o, const Shape &inShape, Vec3Arg inScale)
{
	Quat rotation = i.Rot();
	Vec3 position = i.V3(-10, 10);
	Shape::GetTrianglesContext context;
	inShape.GetTrianglesStart(context, AABox::sBiggest(), position, rotation, inScale);
	uint32 hash = 0;
	for (;;)
	{
		Float3 vertices[300];
		const PhysicsMaterial *materials[100];
		int count = inShape.GetTrianglesNext(context, 100, vertices, materials);
		o(count);
		if (count == 0)
			break;
		o(Vec3(vertices[0]), Vec3(vertices[1]), Vec3(vertices[2]));
		for (int v = 0; v < 3 * count; ++v)
			for (float f : { vertices[v].x, vertices[v].y, vertices[v].z })
				hash = 31 * hash + BitCast<uint32>(f);
	}
	o(hash);
}

static void sQueries(In &i, Out &o)
{
	ShapeAndScale s(i, 1);
	const ConvexShape &shape = *s.mShape;
	AABox local = shape.GetLocalBounds();
	o(local.mMin, local.mMax, shape.GetSubShapeIDBitsRecursive(), shape.GetInnerRadius(), shape.GetVolume(), shape.GetStats().mNumTriangles);
	MassProperties mass = shape.GetMassProperties();
	o(mass.mMass, mass.mInertia);

	Mat44 transform = sTransform(i, 10);
	AABox world = shape.GetWorldSpaceBounds(transform, s.mScale);
	o(world.mMin, world.mMax);
	DMat44 transform_d(transform);
	transform_d.SetTranslation(DVec3(transform.GetTranslation()) * 1.0e5);
	world = shape.GetWorldSpaceBounds(transform_d, s.mScale);
	o(world.mMin, world.mMax);

	Vec3 scale = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? raw.V3(-2, 2) : raw.V3(-2.0e-6f, 2.0e-6f); });
	o(shape.IsValidScale(s.mScale), shape.IsValidScale(scale), shape.MakeScaleValid(scale));

	for (int n = 0; n < 4; ++n)
		o(shape.GetSurfaceNormal(SubShapeID(), sPoint(i)));

	for (int n = 0; n < 3; ++n)
	{
		Shape::SupportingFace face;
		shape.GetSupportingFace(SubShapeID(), sPoint(i), s.mScale, transform, face);
		o(uint32(face.size()));
		for (Vec3 v : face)
			o(v);
	}

	for (ConvexShape::ESupportMode mode : { ConvexShape::ESupportMode::ExcludeConvexRadius, ConvexShape::ESupportMode::IncludeConvexRadius, ConvexShape::ESupportMode::Default })
	{
		ConvexShape::SupportBuffer buffer;
		const ConvexShape::Support *support = shape.GetSupportFunction(mode, buffer, s.mScale);
		o(support->GetConvexRadius());
		for (int n = 0; n < 3; ++n)
			o(support->GetSupport(sPoint(i)));
	}
}

static void sSubmerged(In &i, Out &o)
{
	ShapeAndScale s(i);
	for (int n = 0; n < 4; ++n)
	{
		Mat44 transform = sTransform(i, 2);
		float constant = sRecord(i, [n](In &raw) { return n == 0? 0.5f * float(raw.Int(-4, 4)) : raw.Range(-2, 2); });
		Plane surface(i.Dir(), constant);
		float total, submerged;
		Vec3 center;
		s.mShape->GetSubmergedVolume(transform, s.mScale, surface, total, submerged, center JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
		o(total, submerged, center);
	}
}

static void sSoftBody(In &i, Out &o)
{
	ShapeAndScale s(i, 1);
	Mat44 transform = sTransform(i, 2);
	Vec3 position[8];
	float inv_mass[8], penetration[8];
	Plane plane[8];
	int index[8];
	for (int v = 0; v < 8; ++v)
	{
		position[v] = sPoint(i);
		inv_mass[v] = float(i.Int(0, 3));
		penetration[v] = sRecord(i, [](In &raw) { return raw.Int(0, 2) == 0? raw.Range(-1, 1) : -FLT_MAX; });
		plane[v] = Plane(Vec3::sAxisX(), float(v));
		index[v] = -1;
	}
	CollideSoftBodyVertexIterator vertices { StridedPtr<const Vec3>(position), StridedPtr<const float>(inv_mass), StridedPtr<Plane>(plane), StridedPtr<float>(penetration), StridedPtr<int>(index) };
	s.mShape->CollideSoftBodyVertices(transform, s.mScale, vertices, 8, 7);
	for (int v = 0; v < 8; ++v)
		o(plane[v].GetNormal(), plane[v].GetConstant(), penetration[v], index[v]);
}

/// The errors of the settings, and the bytes of the shape without an error
static void sCreate(In &i, Out &o)
{
	auto number = [&i]() { return sRecord(i, [](In &raw) { int kind = raw.Int(0, 5); return kind == 0? 0.0f : raw.Range(kind == 1? -1.0f : 0.0f, 1); }); };
	auto write = [&o](const ShapeSettings &inSettings) {
		ShapeSettings::ShapeResult result = inSettings.Create();
		std::string text = result.HasError()? std::string(result.GetError().c_str()) : std::string();
		if (result.IsValid())
		{
			std::ostringstream stream;
			StreamOutWrapper wrapper(stream);
			result.Get()->SaveBinaryState(wrapper);
			text = stream.str();
		}
		o(result.IsValid(), uint32(text.size()));
		for (char c : text)
			o(uint32(uint8(c))); };

	SphereShapeSettings sphere(number());
	sphere.mUserData = i.Bits();
	sphere.mDensity = i.Range(0, 2000);
	write(sphere);
	float x = number(), y = number(), z = number();
	BoxShapeSettings box(Vec3(x, y, z), number());
	box.mUserData = i.Bits();
	box.mDensity = i.Range(0, 2000);
	write(box);
}

static Register sShapes("phys.shape", {
	{ "queries", sQueries },
	{ "rays", [](In &i, Out &o) { ShapeAndScale s(i); sRays(i, o, *s.mShape); } },
	{ "triangles", [](In &i, Out &o) { ShapeAndScale s(i); sTriangles(i, o, *s.mShape, s.mScale); } },
	{ "submerged_volume", sSubmerged },
	{ "soft_body", sSoftBody },
	{ "create", sCreate },
});

static void sHit(Out &o, const CollideShapeResult &inHit)
{
	o(inHit.mContactPointOn1, inHit.mContactPointOn2, inHit.mPenetrationAxis, inHit.mPenetrationDepth, inHit.mSubShapeID1.GetValue(), inHit.mSubShapeID2.GetValue(), inHit.mBodyID2.GetIndexAndSequenceNumber());
	for (const CollideShapeResult::Face *face : { &inHit.mShape1Face, &inHit.mShape2Face })
	{
		o(uint32(face->size()));
		for (Vec3 v : *face)
			o(v);
	}
}

static void sHit(Out &o, const ShapeCastResult &inHit)
{
	sHit(o, static_cast<const CollideShapeResult &>(inHit));
	o(inHit.mFraction, inHit.mIsBackFaceHit);
}

static void sSettings(In &i, CollideSettingsBase &o)
{
	o.mActiveEdgeMode = i.Int(0, 1) == 0? EActiveEdgeMode::CollideOnlyWithActive : EActiveEdgeMode::CollideWithAll;
	o.mCollectFacesMode = i.Int(0, 1) == 0? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
	o.mActiveEdgeMovementDirection = i.V3(-1, 1);
	if (i.Int(0, 3) == 0)
	{
		o.mCollisionTolerance = 0.05f;
		o.mPenetrationTolerance = 1.0e-2f;
	}
}

static constexpr int cNumCases = 4;

static Register sCollideConvex("phys.collide_convex", {
	{ "all", [](In &i, Out &o) {
		// One collector for all cases, so that the hits of the first ones limit the others
		AllHitCollisionCollector<CollideShapeCollector> all;
		ClosestHitCollisionCollector<CollideShapeCollector> closest;
		for (int c = 0; c < cNumCases; ++c)
		{
			ShapeAndScale s1(i), s2(i);
			Mat44 transform1 = sTransform(i, 10), relative = sTransform(i, 1.5f), transform2 = transform1 * relative;

			CollideShapeSettings settings;
			sSettings(i, settings);
			settings.mBackFaceMode = i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
			settings.mMaxSeparationDistance = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? 0.0f : raw.Range(0, 3); });

			SubShapeIDCreator id1 = sID(i), id2 = sID(i);
			CollisionDispatch::CollideShape collide = i.Int(0, 2) == 0? CollisionDispatch::sReversedCollideShape : CollisionDispatch::sCollideShapeVsShape;
			TransformedShape context;
			all.Reset();
			sSetCollector(i, all, context, { -0.25f, 0.0f, 0.1f, -1.0f });
			for (CollideShapeCollector *collector : { static_cast<CollideShapeCollector *>(&all), static_cast<CollideShapeCollector *>(&closest) })
				collide(s1.mShape, s2.mShape, s1.mScale, s2.mScale, transform1, transform2, id1, id2, settings, *collector, ShapeFilter());
			all.SetContext(nullptr);
			o(uint32(all.mHits.size()));
			for (const CollideShapeResult &hit : all.mHits)
				sHit(o, hit);
		}
		o(closest.HadHit(), closest.GetEarlyOutFraction());
		if (closest.HadHit())
			sHit(o, closest.mHit); } },
});

static Register sCastConvex("phys.cast_convex", {
	{ "all", [](In &i, Out &o) {
		AllHitCollisionCollector<CastShapeCollector> all;
		ClosestHitCollisionCollector<CastShapeCollector> closest;
		for (int c = 0; c < cNumCases; ++c)
		{
			ShapeAndScale s1(i), s2(i);
			Mat44 transform2 = sTransform(i, 10), start = sTransform(i, 1.5f);
			// Three in four casts start further away
			Vec3 direction = 2.0f * sPoint(i);
			if (i.Int(0, 3) != 0)
				start.SetTranslation(start.GetTranslation() - direction);

			ShapeCastSettings settings;
			sSettings(i, settings);
			settings.mBackFaceModeTriangles = i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
			settings.mBackFaceModeConvex = i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
			settings.mUseShrunkenShapeAndConvexRadius = i.Int(0, 1) != 0;
			settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
			settings.mExtraConvexRadius = sRecord(i, [](In &raw) { return raw.Int(0, 3) == 0? 0.1f : 0.0f; });

			SubShapeIDCreator id1 = sID(i), id2 = sID(i);
			int function = i.Int(0, 2);
			TransformedShape context;
			all.Reset();
			sSetCollector(i, all, context, cFractions);
			for (CastShapeCollector *collector : { static_cast<CastShapeCollector *>(&all), static_cast<CastShapeCollector *>(&closest) })
				if (function == 0)
				{
					ShapeCast cast(s1.mShape, s1.mScale, transform2 * start, transform2.Multiply3x3(direction));
					CollisionDispatch::sCastShapeVsShapeWorldSpace(cast, settings, s2.mShape, s2.mScale, ShapeFilter(), transform2, id1, id2, *collector);
				}
				else
				{
					ShapeCast cast(s1.mShape, s1.mScale, start, direction);
					(function == 1? CollisionDispatch::sReversedCastShape : CollisionDispatch::sCastShapeVsShapeLocalSpace)(cast, settings, s2.mShape, s2.mScale, ShapeFilter(), transform2, id1, id2, *collector);
				}
			all.SetContext(nullptr);
			o(uint32(all.mHits.size()));
			for (const ShapeCastResult &hit : all.mHits)
				sHit(o, hit);
		}
		o(closest.HadHit(), closest.GetEarlyOutFraction());
		if (closest.HadHit())
			sHit(o, closest.mHit); } },
});
