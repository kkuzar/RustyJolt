// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Collision/CastConvexVsTriangles.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CastSphereVsTriangles.h>
#include <Jolt/Physics/Collision/CollideConvexVsTriangles.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSphereVsTriangles.h>
#include <Jolt/Physics/Collision/Shape/ScaleHelpers.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVerticesVsTriangles.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <sstream>

/// Records only the value that inDraw returns
template <class D>
static auto sRecord(In &i, const D &inDraw)
{
	In raw(i.Bits());
	auto v = inDraw(raw);
	sPush(i.mWords, v);
	return v;
}

/// A point, one in two times with multiples of 0.5, so that shapes touch exactly
static Vec3 sPoint(In &i)
{
	return sRecord(i, [](In &raw) {
		if (raw.Int(0, 1) == 0)
			return raw.V3(-2, 2);
		int x = raw.Int(-4, 4), y = raw.Int(-4, 4), z = raw.Int(-4, 4);
		return 0.5f * Vec3(float(x), float(y), float(z)); });
}

/// No transform, a translation by multiples of 0.5, or any one
static Mat44 sTransform(In &i, float inRange)
{
	return sRecord(i, [inRange](In &raw) {
		int type = raw.Int(0, 3);
		if (type == 0)
			return Mat44::sIdentity();
		if (type == 1)
		{
			int x = raw.Int(-2, 2), y = raw.Int(-2, 2), z = raw.Int(-2, 2);
			return Mat44::sTranslation(0.5f * Vec3(float(x), float(y), float(z)));
		}
		Quat q = raw.Rot();
		return Mat44::sRotationTranslation(q, raw.V3(-inRange, inRange)); });
}

/// None, uniform with any signs, or any one if inUniform is false
static Vec3 sScale(In &i, bool inUniform)
{
	return sRecord(i, [inUniform](In &raw) {
		int type = raw.Int(0, 2);
		if (type == 0)
			return Vec3::sOne();
		auto sign = [&raw]() { return raw.Int(0, 1) == 0? 1.0f : -1.0f; };
		float x = sign(), y = sign(), z = sign();
		if (type == 1 || inUniform)
			return raw.Range(0.5f, 2) * Vec3(x, y, z);
		return raw.V3(0.5f, 2) * Vec3(x, y, z); });
}

struct Vertices
{
	Vec3				mV[3];
};

/// One in six triangles is a line and one in six is a point
static Vertices sVertices(In &i)
{
	Vertices t;
	t.mV[0] = sPoint(i);
	int type = i.Int(0, 5);
	t.mV[1] = type == 0? t.mV[0] : sPoint(i);
	t.mV[2] = type == 0? t.mV[0] : type == 1? 0.5f * (t.mV[0] + t.mV[1]) : sPoint(i);
	return t;
}

static float sConvexRadius(In &i)
{
	return sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? 0.0f : raw.Range(0, 0.3f); });
}

static Ref<TriangleShape> sTriangle(In &i, float inConvexRadius)
{
	Vertices t = sVertices(i);
	Ref<TriangleShape> shape = new TriangleShape(t.mV[0], t.mV[1], t.mV[2], inConvexRadius);
	return shape;
}

/// A sphere, a box or a triangle with a convex radius, and its scale
static Ref<ConvexShape> sConvex(In &i, int inMaxType, Vec3 &outScale)
{
	int type = i.Int(0, inMaxType);
	float radius = sConvexRadius(i);
	outScale = sScale(i, type == 0 || (type == 2 && radius > 0.0f));
	if (type == 0)
		return new SphereShape(radius + 0.5f);
	if (type == 1)
		return new BoxShape(i.V3(0.3f, 1.5f), radius);
	return sTriangle(i, radius).GetPtr();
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

static const std::array<float, 4> cFractions { 0.0f, 0.25f, 0.5f, -0.1f };
static const std::array<float, 4> cDepths { -0.25f, 0.0f, 0.1f, -1.0f };

namespace { // Another file has a type with this name
struct Filter final : public ShapeFilter
{
	bool				ShouldCollide(const Shape *, const SubShapeID &inID) const override { return inID.GetValue() != SubShapeIDCreator().PushID(0, 4).GetID().GetValue(); }
};
}

static EBackFaceMode sBackFaceMode(In &i)
{
	return i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
}

static void sQueries(In &i, Out &o)
{
	float radius = sConvexRadius(i);
	Ref<TriangleShape> shape = sTriangle(i, radius);
	Vec3 scale = sScale(i, radius > 0.0f);
	AABox local = shape->GetLocalBounds();
	o(local.mMin, local.mMax, shape->GetSubShapeIDBitsRecursive(), shape->GetInnerRadius(), shape->GetVolume(), shape->GetStats().mNumTriangles);
	MassProperties mass = shape->GetMassProperties();
	o(mass.mMass, mass.mInertia, shape->GetSurfaceNormal(SubShapeID(), sPoint(i)));

	Mat44 transform = sTransform(i, 10);
	AABox world = shape->GetWorldSpaceBounds(transform, scale);
	o(world.mMin, world.mMax);

	Vec3 any_scale = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? raw.V3(-2, 2) : raw.V3(-2.0e-6f, 2.0e-6f); });
	o(shape->IsValidScale(scale), shape->IsValidScale(any_scale), shape->MakeScaleValid(any_scale));

	Shape::SupportingFace face;
	shape->GetSupportingFace(SubShapeID(), sPoint(i), scale, transform, face);
	o(uint32(face.size()));
	for (Vec3 v : face)
		o(v);

	for (ConvexShape::ESupportMode mode : { ConvexShape::ESupportMode::ExcludeConvexRadius, ConvexShape::ESupportMode::IncludeConvexRadius, ConvexShape::ESupportMode::Default })
	{
		ConvexShape::SupportBuffer buffer;
		const ConvexShape::Support *support = shape->GetSupportFunction(mode, buffer, scale);
		o(support->GetConvexRadius());
		for (int n = 0; n < 3; ++n)
			o(support->GetSupport(sPoint(i)));
	}

	float total, submerged;
	Vec3 center;
	shape->GetSubmergedVolume(transform, scale, Plane(i.Dir(), 0.5f), total, submerged, center JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
	o(total, submerged, center);

	Quat rotation = i.Rot();
	Vec3 position = i.V3(-10, 10);
	Shape::GetTrianglesContext context;
	shape->GetTrianglesStart(context, AABox::sBiggest(), position, rotation, scale);
	Float3 vertices[96];
	const PhysicsMaterial *materials[32];
	int count = shape->GetTrianglesNext(context, 32, vertices, materials);
	o(count, Vec3(vertices[0]), Vec3(vertices[1]), Vec3(vertices[2]), shape->GetTrianglesNext(context, 32, vertices, materials));
}

static void sRays(In &i, Out &o)
{
	Ref<TriangleShape> shape = sTriangle(i, sConvexRadius(i));
	Vec3 center = (shape->GetVertex1() + shape->GetVertex2() + shape->GetVertex3()) / 3.0f;
	for (int n = 0; n < 6; ++n)
	{
		// Three of four rays go to the center
		Vec3 origin = sPoint(i), end = i.Int(0, 3) == 0? sPoint(i) : 2.0f * center - origin;
		RayCast ray { origin, end - origin };
		SubShapeIDCreator id = sID(i);

		RayCastResult hit;
		hit.mFraction = sRecord(i, [](In &raw) { return raw.Int(0, 3) == 0? 0.25f : 1.0f; });
		bool is_hit = shape->CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeTriangles = sBackFaceMode(i);
		TransformedShape context;
		AllHitCollisionCollector<CastRayCollector> all;
		sSetCollector(i, all, context, cFractions);
		shape->CastRay(ray, settings, id, all, Filter());
		all.SetContext(nullptr);
		o(uint32(all.mHits.size()));
		for (const RayCastResult &h : all.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());

		AllHitCollisionCollector<CollidePointCollector> points;
		shape->CollidePoint(center, id, points);
		o(uint32(points.mHits.size()));
	}
}

struct SoftBodyVertices
{
	explicit			SoftBodyVertices(In &i)
	{
		for (int v = 0; v < 8; ++v)
		{
			mPosition[v] = sPoint(i);
			mInvMass[v] = float(i.Int(0, 3));
			mPenetration[v] = sRecord(i, [](In &raw) { return raw.Int(0, 2) == 0? raw.Range(-1, 1) : -FLT_MAX; });
			mPlane[v] = Plane(Vec3::sAxisX(), float(v));
			mIndex[v] = -1;
		}
	}

	CollideSoftBodyVertexIterator Begin()
	{
		return { StridedPtr<const Vec3>(mPosition), StridedPtr<const float>(mInvMass), StridedPtr<Plane>(mPlane), StridedPtr<float>(mPenetration), StridedPtr<int>(mIndex) };
	}

	void				Write(Out &o) const
	{
		for (int v = 0; v < 8; ++v)
			o(mPlane[v].GetNormal(), mPlane[v].GetConstant(), mPenetration[v], mIndex[v]);
	}

	Vec3				mPosition[8];
	float				mInvMass[8], mPenetration[8];
	Plane				mPlane[8];
	int					mIndex[8];
};

/// The errors of the settings, and the bytes of the shape without an error
static void sCreate(In &i, Out &o)
{
	Vertices t = sVertices(i);
	TriangleShapeSettings settings(t.mV[0], t.mV[1], t.mV[2], sRecord(i, [](In &raw) { int kind = raw.Int(0, 3); return kind == 0? -0.0f : raw.Range(kind == 1? -1.0f : 0.0f, 1); }));
	settings.mUserData = i.Bits();
	settings.mDensity = i.Range(0, 2000);
	ShapeSettings::ShapeResult result = settings.Create();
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
		o(uint32(uint8(c)));
}

static Register sTriangleShape("phys.triangle", {
	{ "queries", sQueries },
	{ "rays", sRays },
	{ "soft_body", [](In &i, Out &o) {
		Ref<TriangleShape> shape = sTriangle(i, 0.0f);
		Vec3 scale = sScale(i, false);
		Mat44 transform = sTransform(i, 1);
		SoftBodyVertices vertices(i);
		shape->CollideSoftBodyVertices(transform, scale, vertices.Begin(), 8, 7);
		vertices.Write(o); } },
	{ "create", sCreate },
});

// The directed cases: exact numbers, for which random values are too rare

/// Records a vector with its axes turned
static Vec3 sTurned(In &i, int inAxis, Vec3Arg inV)
{
	Vec3 v(inV[inAxis], inV[(inAxis + 1) % 3], inV[(inAxis + 2) % 3]);
	sPush(i.mWords, v);
	return v;
}

/// A triangle, and for each vertex, edge and side a point on it and the direction away from it
struct Features
{
	explicit			Features(In &i) : mAxis(i.Int(0, 2))
	{
		mTriangle.mV[0] = sTurned(i, mAxis, Vec3(-2, 0, -2));
		mTriangle.mV[1] = sTurned(i, mAxis, Vec3(-2, 0, 2));
		mTriangle.mV[2] = sTurned(i, mAxis, Vec3(2, 0, -2));
	}

	/// A point at a distance from a feature, and the direction
	std::pair<Vec3, Vec3> Get(In &i, int inFeature, float inDistance) const
	{
		static const Vec3 cFeatures[cNum][2] = {
			{ Vec3(-2, 0, -2), Vec3(-1, 0, 0) }, { Vec3(-2, 0, 2), Vec3(0, 0, 1) }, { Vec3(2, 0, -2), Vec3(1, 0, 0) },
			{ Vec3(-2, 0, 0), Vec3(-1, 0, 0) }, { Vec3(0, 0, 0), Vec3(1, 0, 1) }, { Vec3(-1, 0, -2), Vec3(0, 0, -1) },
			{ Vec3(-1, 0, -1), Vec3(0, 1, 0) }, { Vec3(-1, 0, -1), Vec3(0, -1, 0) } };
		const Vec3 *f = cFeatures[inFeature];
		Vec3 point = sTurned(i, mAxis, f[0] + inDistance * f[1]);
		return { point, sTurned(i, mAxis, f[1]) };
	}

	static constexpr int cNum = 8;
	int					mAxis;
	Vertices			mTriangle;
};

static CollideShapeSettings sFeatureSettings()
{
	CollideShapeSettings settings;
	settings.mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
	settings.mBackFaceMode = EBackFaceMode::CollideWithBackFaces;
	return settings;
}

/// Each vertex and edge with each mask of active edges
static void sActiveEdges(In &i, Out &o)
{
	Features features(i);
	const Vec3 *t = features.mTriangle.mV;
	Ref<SphereShape> sphere = new SphereShape(1.0f);
	CollideShapeSettings settings = sFeatureSettings();
	float distance = sRecord(i, [](In &raw) { return raw.Range(0.25f, 0.5f); });
	for (int f = 0; f < 6; ++f)
	{
		Vec3 center = features.Get(i, f, distance).first;
		for (int edges = 1; edges < 8; ++edges)
		{
			ClosestHitCollisionCollector<CollideShapeCollector> collector;
			CollideSphereVsTriangles collider(sphere, Vec3::sOne(), Vec3::sOne(), Mat44::sTranslation(center), Mat44::sIdentity(), SubShapeID(), settings, collector);
			collider.Collide(t[0], t[1], t[2], uint8(edges), SubShapeID());
			o(collector.mHit.mPenetrationAxis);
		}
	}
}

/// The hit, and if there is one with exactly its early out fraction
template <class Collector, class F>
static void sTwice(Out &o, const F &inFunction)
{
	ClosestHitCollisionCollector<Collector> first, second;
	inFunction(first);
	o(first.HadHit());
	if (!first.HadHit())
		return;
	o(first.mHit.mPenetrationAxis, first.mHit.mPenetrationDepth, first.mHit.GetEarlyOutFraction());
	second.ResetEarlyOutFraction(first.mHit.GetEarlyOutFraction());
	inFunction(second);
	o(second.HadHit());
}

/// All colliders and the dispatch, also with the center of the shape on the triangle
static void sExact(In &i, Out &o)
{
	Features features(i);
	const Vec3 *t = features.mTriangle.mV;
	Ref<TriangleShape> triangle = new TriangleShape(t[0], t[1], t[2]);
	Ref<ConvexShape> shapes[] = { new SphereShape(1.0f), new BoxShape(Vec3::sReplicate(0.75f), 0.0f) };
	CollideShapeSettings settings = sFeatureSettings();
	ShapeCastSettings cast_settings;
	cast_settings.mBackFaceModeTriangles = cast_settings.mBackFaceModeConvex = EBackFaceMode::CollideWithBackFaces;
	cast_settings.mReturnDeepestPoint = true;
	Vec3 one = Vec3::sOne();
	Mat44 identity = Mat44::sIdentity();
	SubShapeIDCreator id;
	for (int n = 0; n < 4; ++n)
	{
		int feature = i.Int(0, Features::cNum - 1);
		auto [center, out] = features.Get(i, feature, i.Int(0, 1) == 0? 0.0f : 0.5f);
		uint8 edges = uint8(i.Int(0, 7));
		float start = i.Int(0, 1) == 0? 0.0f : 4.0f;
		for (const Ref<ConvexShape> &shape : shapes)
		{
			bool is_sphere = shape->GetSubType() == EShapeSubType::Sphere;
			Mat44 transform = Mat44::sTranslation(center);
			sTwice<CollideShapeCollector>(o, [&](CollideShapeCollector &ioCollector) {
				if (is_sphere)
					CollideSphereVsTriangles(static_cast<const SphereShape *>(shape.GetPtr()), one, one, transform, identity, SubShapeID(), settings, ioCollector).Collide(t[0], t[1], t[2], edges, SubShapeID());
				else
					CollideConvexVsTriangles(shape, one, one, transform, identity, SubShapeID(), settings, ioCollector).Collide(t[0], t[1], t[2], edges, SubShapeID()); });
			sTwice<CollideShapeCollector>(o, [&](CollideShapeCollector &ioCollector) {
				CollisionDispatch::sCollideShapeVsShape(shape, triangle, one, one, transform, identity, id, id, settings, ioCollector); });

			ShapeCast cast(shape, one, Mat44::sTranslation(center + start * out), -8.0f * out);
			sTwice<CastShapeCollector>(o, [&](CastShapeCollector &ioCollector) {
				if (is_sphere)
					CastSphereVsTriangles(cast, cast_settings, one, identity, id, ioCollector).Cast(t[0], t[1], t[2], edges, SubShapeID());
				else
					CastConvexVsTriangles(cast, cast_settings, one, identity, id, ioCollector).Cast(t[0], t[1], t[2], edges, SubShapeID()); });
			sTwice<CastShapeCollector>(o, [&](CastShapeCollector &ioCollector) {
				CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, cast_settings, triangle, one, ShapeFilter(), identity, id, id, ioCollector); });
		}
	}
}

/// A small sphere that comes from so far away that its center is on the triangle at the hit, so that there is no normal
static void sCastFar(In &i, Out &o)
{
	int axis = i.Int(0, 2);
	float height = i.Int(0, 1) == 0? 0.0f : 0x1p-18f; // Less than the radius. If it is not 0, the cast hits the back
	bool is_line = i.Int(0, 1) == 0;
	Vec3 v0 = sTurned(i, axis, Vec3(4096, height, -4)), v1 = sTurned(i, axis, Vec3(4096, height, 4));
	Vec3 v2 = sTurned(i, axis, is_line? Vec3(4096, height, -4) : Vec3(4104, height, 0));
	Vec3 direction = sTurned(i, axis, float(i.Int(1, 2)) * Vec3(4096, height, 0));
	Ref<SphereShape> sphere = new SphereShape(1.0e-5f);
	ShapeCastSettings settings;
	settings.mBackFaceModeTriangles = EBackFaceMode::CollideWithBackFaces;
	sTwice<CastShapeCollector>(o, [&](CastShapeCollector &ioCollector) {
		ShapeCast cast(sphere, Vec3::sOne(), Mat44::sIdentity(), direction);
		CastSphereVsTriangles(cast, settings, Vec3::sOne(), Mat44::sIdentity(), SubShapeIDCreator(), ioCollector).Cast(v0, v1, v2, 0b111, SubShapeID()); });
}

/// Vertices behind a triangle, close to the thickness that triangles have
static void sThickness(In &i, Out &o)
{
	Features features(i);
	const Vec3 *t = features.mTriangle.mV;
	SoftBodyVertices vertices(i);
	static const float cDepths[] = { 0.0f, 0.05f, 0.099f, 0x1.999998p-4f, 0.1f, 0x1.99999cp-4f, 0.101f, 0.2f };
	for (int v = 0; v < 8; ++v)
	{
		vertices.mPosition[v] = features.Get(i, 7, cDepths[v]).first;
		vertices.mInvMass[v] = 1.0f;
		vertices.mPenetration[v] = -FLT_MAX;
	}
	TriangleShape(t[0], t[1], t[2]).CollideSoftBodyVertices(Mat44::sIdentity(), Vec3::sOne(), vertices.Begin(), 8, 7);
	vertices.Write(o);
}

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

template <class C>
static void sHits(Out &o, C &ioCollector)
{
	ioCollector.SetContext(nullptr);
	o(uint32(ioCollector.mHits.size()));
	for (const auto &hit : ioCollector.mHits)
		sHit(o, hit);
}

static void sSettings(In &i, CollideSettingsBase &o)
{
	o.mActiveEdgeMode = i.Int(0, 3) != 0? EActiveEdgeMode::CollideOnlyWithActive : EActiveEdgeMode::CollideWithAll;
	o.mCollectFacesMode = i.Int(0, 1) == 0? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
	o.mActiveEdgeMovementDirection = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? Vec3::sZero() : raw.V3(-1, 1); });
	if (i.Int(0, 3) == 0)
	{
		o.mCollisionTolerance = 0.05f;
		o.mPenetrationTolerance = 1.0e-2f;
	}
}

static CollideShapeSettings sCollideSettings(In &i)
{
	CollideShapeSettings settings;
	sSettings(i, settings);
	settings.mBackFaceMode = sBackFaceMode(i);
	settings.mMaxSeparationDistance = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? 0.0f : raw.Range(0, 2); });
	return settings;
}

static ShapeCastSettings sCastSettings(In &i)
{
	ShapeCastSettings settings;
	sSettings(i, settings);
	settings.mBackFaceModeTriangles = sBackFaceMode(i);
	settings.mBackFaceModeConvex = sBackFaceMode(i);
	settings.mUseShrunkenShapeAndConvexRadius = i.Int(0, 1) != 0;
	settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
	settings.mExtraConvexRadius = sRecord(i, [](In &raw) { return raw.Int(0, 3) == 0? 0.1f : 0.0f; });
	return settings;
}

/// Three in four casts start further away
static ShapeCast sCast(In &i, const Shape *inShape, Vec3Arg inScale)
{
	Mat44 start = sTransform(i, 1);
	Vec3 direction = 2.0f * sPoint(i);
	if (i.Int(0, 3) != 0)
		start.SetTranslation(start.GetTranslation() - direction);
	return ShapeCast(inShape, inScale, start, direction);
}

static constexpr int cNumTriangles = 8;

/// Gives triangles with each mask of active edges to a function of inCollider
template <class C, class F>
static void sForTriangles(In &i, C &ioCollider, const F &inFunction)
{
	for (int n = 0; n < cNumTriangles; ++n)
	{
		Vertices t = sVertices(i);
		uint8 active_edges = uint8(i.Int(0, 7));
		(ioCollider.*inFunction)(t.mV[0], t.mV[1], t.mV[2], active_edges, sID(i).GetID());
	}
}

/// The same collider for all triangles, once with all hits and once with a collector that lowers the early out fraction
template <class Collector, class F>
static void sWithCollectors(In &i, Out &o, const std::array<float, 4> &inEarlyOut, const F &inFunction)
{
	AllHitCollisionCollector<Collector> all;
	TransformedShape context;
	sSetCollector(i, all, context, inEarlyOut);
	inFunction(all);
	sHits(o, all);

	ClosestHitCollisionCollector<Collector> closest;
	inFunction(closest);
	o(closest.HadHit(), closest.GetEarlyOutFraction());
	if (closest.HadHit())
		sHit(o, closest.mHit);
}

static Register sVsTriangles("phys.vs_triangles", {
	{ "collide_convex", [](In &i, Out &o) {
		Vec3 scale1;
		Ref<ConvexShape> shape = sConvex(i, 2, scale1);
		Vec3 scale2 = sScale(i, false);
		Mat44 transform1 = sTransform(i, 10), transform2 = transform1 * sTransform(i, 1);
		CollideShapeSettings settings = sCollideSettings(i);
		SubShapeID id1 = sID(i).GetID();
		sWithCollectors<CollideShapeCollector>(i, o, cDepths, [&](CollideShapeCollector &ioCollector) {
			CollideConvexVsTriangles collider(shape, scale1, scale2, transform1, transform2, id1, settings, ioCollector);
			sForTriangles(i, collider, &CollideConvexVsTriangles::Collide); }); } },
	{ "collide_sphere", [](In &i, Out &o) {
		Vec3 scale1;
		Ref<ConvexShape> shape = sConvex(i, 0, scale1);
		Vec3 scale2 = sScale(i, false);
		Mat44 transform1 = sTransform(i, 10), transform2 = transform1 * sTransform(i, 1);
		CollideShapeSettings settings = sCollideSettings(i);
		SubShapeID id1 = sID(i).GetID();
		sWithCollectors<CollideShapeCollector>(i, o, cDepths, [&](CollideShapeCollector &ioCollector) {
			CollideSphereVsTriangles collider(static_cast<const SphereShape *>(shape.GetPtr()), scale1, scale2, transform1, transform2, id1, settings, ioCollector);
			sForTriangles(i, collider, &CollideSphereVsTriangles::Collide); }); } },
	{ "cast_convex", [](In &i, Out &o) {
		Vec3 scale1;
		Ref<ConvexShape> shape = sConvex(i, 2, scale1);
		Vec3 scale2 = sScale(i, false);
		Mat44 transform2 = sTransform(i, 10);
		ShapeCast cast = sCast(i, shape, scale1);
		ShapeCastSettings settings = sCastSettings(i);
		SubShapeIDCreator id1 = sID(i);
		sWithCollectors<CastShapeCollector>(i, o, cFractions, [&](CastShapeCollector &ioCollector) {
			CastConvexVsTriangles caster(cast, settings, scale2, transform2, id1, ioCollector);
			sForTriangles(i, caster, &CastConvexVsTriangles::Cast); }); } },
	{ "cast_sphere", [](In &i, Out &o) {
		Vec3 scale1;
		Ref<ConvexShape> shape = sConvex(i, 0, scale1);
		Vec3 scale2 = sScale(i, false);
		Mat44 transform2 = sTransform(i, 10);
		ShapeCast cast = sCast(i, shape, scale1);
		ShapeCastSettings settings = sCastSettings(i);
		SubShapeIDCreator id1 = sID(i);
		sWithCollectors<CastShapeCollector>(i, o, cFractions, [&](CastShapeCollector &ioCollector) {
			CastSphereVsTriangles caster(cast, settings, scale2, transform2, id1, ioCollector);
			sForTriangles(i, caster, &CastSphereVsTriangles::Cast); }); } },
	{ "soft_body", [](In &i, Out &o) {
		Vec3 scale = sScale(i, false);
		Mat44 transform = sTransform(i, 1);
		SoftBodyVertices vertices(i);
		CollideSoftBodyVerticesVsTriangles collider(transform, scale);
		Vertices triangles[4];
		for (Vertices &t : triangles)
			t = sVertices(i);
		CollideSoftBodyVertexIterator v = vertices.Begin();
		for (int n = 0; n < 8; ++n, ++v)
		{
			collider.StartVertex(v);
			for (const Vertices &t : triangles)
				collider.ProcessTriangle(t.mV[0], t.mV[1], t.mV[2]);
			collider.FinishVertex(v, 7);
		}
		vertices.Write(o); } },
	{ "dispatch", [](In &i, Out &o) {
		Vec3 scale1, scale2;
		Ref<ConvexShape> shape1 = sConvex(i, 2, scale1);
		float radius = sConvexRadius(i);
		scale2 = sScale(i, radius > 0.0f);
		Ref<ConvexShape> shape2 = sTriangle(i, radius).GetPtr();
		if (i.Int(0, 1) == 0)
		{
			std::swap(shape1, shape2);
			std::swap(scale1, scale2);
		}
		Mat44 transform1 = sTransform(i, 10), transform2 = transform1 * sTransform(i, 1);
		SubShapeIDCreator id1 = sID(i), id2 = sID(i);

		CollideShapeSettings collide_settings = sCollideSettings(i);
		sWithCollectors<CollideShapeCollector>(i, o, cDepths, [&](CollideShapeCollector &ioCollector) {
			CollisionDispatch::sCollideShapeVsShape(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, collide_settings, ioCollector); });

		ShapeCast cast = sCast(i, shape1, scale1);
		ShapeCastSettings cast_settings = sCastSettings(i);
		sWithCollectors<CastShapeCollector>(i, o, cFractions, [&](CastShapeCollector &ioCollector) {
			CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, cast_settings, shape2, scale2, ShapeFilter(), transform2, id1, id2, ioCollector); }); } },
	{ "active_edges", sActiveEdges },
	{ "exact", sExact },
	{ "cast_far", sCastFar },
	{ "thickness", sThickness },
});
