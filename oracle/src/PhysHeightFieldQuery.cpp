// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVertexIterator.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

namespace { // Other files have types and functions with these names

/// Draws without a record and records only the value that inDraw returns
template <class D>
static auto sRecord(In &i, const D &inDraw)
{
	In raw(i.Bits());
	auto v = inDraw(raw);
	sPush(i.mWords, v);
	return v;
}

/// One of the values
static float sOneOf(In &i, std::initializer_list<float> inValues)
{
	return sRecord(i, [&](In &raw) { return inValues.begin()[raw.Int(0, int(inValues.size()) - 1)]; });
}

/// Any point, one with multiples of 0.5, so that shapes touch exactly, or one above an edge between two leaves, where the
/// result depends on the nodes that are not visited
static Vec3 sPoint(In &i, float inRange)
{
	return sRecord(i, [inRange](In &raw) {
		int type = raw.Int(0, 2), r = int(2.0f * inRange), x = raw.Int(-r, r);
		if (type != 0)
		{
			Vec3 p = raw.V3(-inRange, inRange);
			if (type == 1)
				p.SetX(0.5f * float(x));
			return p;
		}
		int y = raw.Int(-2, 2), z = raw.Int(-r, r);
		return 0.5f * Vec3(float(x), float(y), float(z)); });
}

/// No transform, a translation, or any one
static Mat44 sTransform(In &i, float inRange)
{
	return sRecord(i, [inRange](In &raw) {
		int type = raw.Int(0, 3);
		if (type == 0)
			return Mat44::sIdentity();
		Quat q = type == 1? Quat::sIdentity() : raw.Rot();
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

static uint64 sHash(const Words &inWords)											{ return HashBytes(inWords.data(), uint(inWords.size() * sizeof(uint32))); }

/// A height field and the space of its samples, where the points of the queries come from
struct Field
{
	explicit			Field(In &i)
	{
		// Some have enough blocks for 3 and more grids, also a number that is not a power of 2
		int size = i.Int(0, 7);
		int block = size == 0? 2 : size == 1? 8 : i.Int(2, 4);
		mCount = size == 0? i.Int(16, 24) : i.Int(block + 1, 3 * block);
		int kind = i.Int(0, 2); // Flat, a few heights, any heights
		int holes = i.Int(0, 7); // None, some, or only holes
		HeightFieldShapeSettings settings;
		settings.mSampleCount = uint32(mCount);
		settings.mBlockSize = uint32(block);
		settings.mBitsPerSample = uint32(i.Int(0, 2) == 0? i.Int(1, 16) : 8);
		settings.mActiveEdgeCosThresholdAngle = sOneOf(i, { 0.996195f, 0.996195f, 0.8f, -1.0f });
		mScale = sRecord(i, [](In &raw) {
			Vec3 s = raw.Int(0, 1) == 0? Vec3::sOne() : raw.V3(0.5f, 1.5f);
			int flip = raw.Int(0, 5); // With a negative Y the ranges are inside out and C++ hits nothing
			return flip == 0? s * Vec3(-1, 1, 1) : flip == 1? s * Vec3(1, -1, 1) : s; });
		mOffset = sRecord(i, [this](In &raw) { return raw.Int(0, 1) == 0? Vec3::sZero() : raw.V3(-2, 2); }) - mScale * Vec3(0.5f * float(mCount - 1), 0, 0.5f * float(mCount - 1));
		settings.mOffset = mOffset;
		settings.mScale = mScale;

		In heights(i.Bits());
		for (int s = 0; s < mCount * mCount; ++s)
		{
			float height = kind == 0? 0.0f : kind == 1? 0.25f * float(heights.Int(0, 2)) : heights.Range(-0.75f, 0.75f);
			if (holes == 0? true : holes < 4 && heights.Int(0, 9) == 0)
				height = HeightFieldShapeConstants::cNoCollisionValue;
			settings.mHeightSamples.push_back(height);
			sPush(i.mWords, height);
		}

		int num_materials = i.Int(0, 3);
		for (int m = 0; m < num_materials; ++m)
			settings.mMaterials.push_back(m == 1? nullptr : new PhysicsMaterialSimple("", Color::sBlack));
		if (num_materials > 1)
			for (int s = 0; s < (mCount - 1) * (mCount - 1); ++s)
				settings.mMaterialIndices.push_back(uint8(s % num_materials));
		mMaterials = settings.mMaterials;
		settings.SetEmbedded();
		mShape = settings.Create().Get();
	}

	/// A point near the field. Multiples of 0.5 samples give points above edges and corners, where results are equal
	Vec3				Point(In &i) const
	{
		Vec3 sample = sRecord(i, [this](In &raw) {
			int type = raw.Int(0, 2);
			Vec3 p(raw.Range(-1, float(mCount)), raw.Range(-1.5f, 1.5f), raw.Range(-1, float(mCount)));
			if (type == 0)
				p = Vec3(0.5f * float(raw.Int(-2, 2 * mCount)), 0.5f * float(raw.Int(-2, 2)), 0.5f * float(raw.Int(-2, 2 * mCount)));
			return p; });
		return mOffset + mScale * sample;
	}

	const HeightFieldShape *Get() const											{ return static_cast<const HeightFieldShape *>(mShape.GetPtr()); }

	/// -1 for the default. C++ returns a null pointer for a material that is not set, Rust the default.
	int					GetMaterial(const PhysicsMaterial *inMaterial) const
	{
		if (inMaterial == nullptr || inMaterial == PhysicsMaterial::sDefault)
			return -1;
		for (size_t m = 0; m < mMaterials.size(); ++m)
			if (mMaterials[m] == inMaterial)
				return int(m);
		return -2;
	}

	int					mCount;
	Vec3				mOffset;
	Vec3				mScale;
	PhysicsMaterialList	mMaterials;
	RefConst<Shape>		mShape;
};

static void sQueries(In &i, Out &o)
{
	Field field(i);
	const HeightFieldShape *shape = field.Get();
	AABox local = shape->GetLocalBounds();
	o(local.mMin, local.mMax, shape->GetStats().mNumTriangles);

	Mat44 transform = sTransform(i, 10);
	Vec3 scale = sScale(i, false);

	// What is known about the triangles that rays hit
	for (int n = 0; n < 3; ++n)
	{
		Vec3 origin = field.Point(i), direction = i.V3(-1, 1);
		RayCastResult hit;
		bool is_hit = shape->CastRay({ origin + Vec3(0, 8, 0), Vec3(0, -16, 0) }, SubShapeIDCreator(), hit);
		o(is_hit, hit.mFraction);
		if (!is_hit)
			continue;
		SubShapeID id = hit.mSubShapeID2;
		o(id.GetValue(), shape->GetSurfaceNormal(id, origin), field.GetMaterial(shape->GetMaterial(id)));
		Shape::SupportingFace face;
		shape->GetSupportingFace(id, direction, scale, transform, face);
		for (Vec3 v : face)
			o(v);
	}

	// All triangles in a box, in parts
	Quat rotation = i.Rot();
	Vec3 position = i.V3(-1, 1);
	Vec3 center = position + rotation * (scale * field.Point(i));
	sPush(i.mWords, center);
	Vec3 extent = sRecord(i, [](In &raw) { return raw.Int(0, 2) != 0? raw.V3(0.2f, 3) : Vec3::sReplicate(100); });
	Shape::GetTrianglesContext context;
	shape->GetTrianglesStart(context, AABox(center - extent, center + extent), position, rotation, scale);
	int max_triangles = i.Int(Shape::cGetTrianglesMinTrianglesRequested, 40);
	for (int count = -1; count != 0;)
	{
		Float3 vertices[3 * 40];
		const PhysicsMaterial *materials[40];
		count = shape->GetTrianglesNext(context, max_triangles, vertices, materials);
		Words words;
		for (int v = 0; v < 3 * count; ++v)
			sPush(words, Vec3(vertices[v]));
		for (int m = 0; m < count; ++m)
			sPush(words, field.GetMaterial(materials[m]));
		o(count, sHash(words));
		if (count > 0)
			o(Vec3(vertices[0]));
	}
}

/// One in four collectors starts with an early out fraction of inValues
template <class C>
static void sSetCollector(In &i, C &ioCollector, TransformedShape &ioContext, std::initializer_list<float> inValues)
{
	ioContext.mBodyID = BodyID(uint32(i.Int(0, 100)));
	if (i.Int(0, 1) == 0)
		ioCollector.SetContext(&ioContext);
	if (i.Int(0, 3) == 0)
		ioCollector.ResetEarlyOutFraction(sOneOf(i, inValues));
}

static SubShapeIDCreator sID(In &i)
{
	return SubShapeIDCreator().PushID(uint32(i.Int(0, 15)), 4);
}

static EBackFaceMode sBackFaceMode(In &i)
{
	return i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
}

struct Filter final : public ShapeFilter
{
	bool				ShouldCollide(const Shape *, const SubShapeID &inID) const override { return inID.GetValue() != SubShapeIDCreator().PushID(0, 4).GetID().GetValue(); }
};

/// Stops the query after a number of hits
template <class Base>
class AbortCollector final : public Base
{
public:
	explicit			AbortCollector(int inCount)								: mLeft(inCount) { }

	void				AddHit(const typename Base::ResultType &inResult) override
	{
		mHits.push_back(inResult);
		if (--mLeft == 0)
			this->ForceEarlyOut();
	}

	Array<typename Base::ResultType> mHits;
	int					mLeft;
};

static void sRays(In &i, Out &o)
{
	Field field(i);
	const HeightFieldShape *shape = field.Get();
	for (int n = 0; n < 6; ++n)
	{
		Vec3 origin = field.Point(i), target = field.Point(i), direction = 2.0f * (target - origin);
		if (int type = i.Int(0, 3); type < 2) // Straight down: hits a flat field at exactly 0.5, or at 1/3 with rounding
			direction = Vec3(0, (type == 0? -2.0f : -3.0f) * (origin.GetY() - field.mOffset.GetY()), 0);
		RayCast ray { origin, direction };
		SubShapeIDCreator id = sID(i);

		RayCastResult hit;
		hit.mFraction = sOneOf(i, { 1.0f + FLT_EPSILON, 1.0f + FLT_EPSILON, 0.5f, 0.25f, 0.0f });
		bool is_hit = shape->CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeTriangles = sBackFaceMode(i);
		settings.mBackFaceModeConvex = sBackFaceMode(i);
		TransformedShape context;
		AllHitCollisionCollector<CastRayCollector> all;
		sSetCollector(i, all, context, { 0.0f, 0.25f, 0.5f, -0.1f });
		shape->CastRay(ray, settings, id, all, Filter());
		all.SetContext(nullptr);
		AbortCollector<CastRayCollector> abort(i.Int(1, 2));
		shape->CastRay(ray, settings, id, abort);
		for (const Array<RayCastResult> *hits : { &all.mHits, &abort.mHits })
		{
			o(uint32(hits->size()));
			for (const RayCastResult &h : *hits)
				o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());
		}
		ClosestHitCollisionCollector<CastRayCollector> closest;
		shape->CastRay(ray, settings, id, closest);
		o(closest.HadHit(), closest.mHit.mFraction, closest.mHit.mSubShapeID2.GetValue());

		AllHitCollisionCollector<CollidePointCollector> points;
		shape->CollidePoint(origin, id, points, Filter());
		o(uint32(points.mHits.size()));
	}
}

static void sSoftBody(In &i, Out &o)
{
	Field field(i);
	Mat44 transform = sTransform(i, 1);
	Vec3 scale = sScale(i, false);
	constexpr int cNum = 6;
	Vec3 positions[cNum];
	float inv_masses[cNum], penetrations[cNum];
	Plane planes[cNum];
	int indices[cNum];
	for (int v = 0; v < cNum; ++v)
	{
		positions[v] = transform * (scale * field.Point(i));
		sPush(i.mWords, positions[v]);
		inv_masses[v] = float(i.Int(0, 3));
		penetrations[v] = sOneOf(i, { -FLT_MAX, -FLT_MAX, 0.0f, -1.0f });
		planes[v] = Plane(Vec3::sAxisX(), float(v));
		indices[v] = -1;
	}
	CollideSoftBodyVertexIterator begin { StridedPtr<const Vec3>(positions), StridedPtr<const float>(inv_masses), StridedPtr<Plane>(planes), StridedPtr<float>(penetrations), StridedPtr<int>(indices) };
	field.mShape->CollideSoftBodyVertices(transform, scale, begin, cNum, 7);
	for (int v = 0; v < cNum; ++v)
		o(planes[v].GetNormal(), planes[v].GetConstant(), penetrations[v], indices[v]);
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

/// All hits as a number, a hash and the depths, then the closest hit, then the hits until the collector stops the query
template <class Collector, class F>
static void sWithCollectors(In &i, Out &o, std::initializer_list<float> inEarlyOut, const F &inFunction)
{
	AllHitCollisionCollector<Collector> all;
	TransformedShape context;
	sSetCollector(i, all, context, inEarlyOut);
	inFunction(all);
	all.SetContext(nullptr);
	Out hits;
	for (const auto &hit : all.mHits)
		sHit(hits, hit);
	o(uint32(all.mHits.size()), sHash(hits.mWords));
	for (const auto &hit : all.mHits)
		o(hit.GetEarlyOutFraction());

	ClosestHitCollisionCollector<Collector> closest;
	inFunction(closest);
	o(closest.HadHit(), closest.GetEarlyOutFraction());
	if (closest.HadHit())
		sHit(o, closest.mHit);

	AbortCollector<Collector> abort(i.Int(1, 4));
	inFunction(abort);
	Out first;
	for (const auto &hit : abort.mHits)
		sHit(first, hit);
	o(uint32(abort.mHits.size()), sHash(first.mWords));
}

static void sBaseSettings(In &i, CollideSettingsBase &o)
{
	o.mActiveEdgeMode = i.Int(0, 3) != 0? EActiveEdgeMode::CollideOnlyWithActive : EActiveEdgeMode::CollideWithAll;
	o.mCollectFacesMode = i.Int(0, 1) == 0? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
	o.mActiveEdgeMovementDirection = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? Vec3::sZero() : raw.V3(-1, 1); });
}

/// A sphere, or any convex shape, and its scale
static Ref<ConvexShape> sConvex(In &i, bool inSphere, Vec3 &outScale)
{
	int type = inSphere? 0 : i.Int(1, 3);
	outScale = sScale(i, type == 0);
	if (type == 0)
		return new SphereShape(sOneOf(i, { 0.25f, 0.5f, 0.7f }));
	if (type == 1)
		return new BoxShape(sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? Vec3::sReplicate(0.5f) : raw.V3(0.1f, 0.8f); }), 0.05f);
	if (type == 2)
	{
		Array<Vec3> points;
		for (int p = 0; p < 6; ++p)
			points.push_back(i.V3(-0.7f, 0.7f));
		return static_cast<ConvexShape *>(ConvexHullShapeSettings(points).Create().Get().GetPtr());
	}
	Vec3 v1 = sPoint(i, 1), v2 = sPoint(i, 1), v3 = sPoint(i, 1);
	return new TriangleShape(v1, v2, v3);
}

static void sCollide(In &i, Out &o, bool inSphere)
{
	Field field(i);
	Vec3 scale1, scale2 = sScale(i, false);
	RefConst<Shape> shape1 = sConvex(i, inSphere, scale1).GetPtr(), shape2 = field.mShape;
	Mat44 transform2 = sTransform(i, 10);
	Mat44 local = sTransform(i, 0.5f);
	local.SetTranslation(scale2 * field.Point(i));
	Mat44 transform1 = transform2 * local;
	sPush(i.mWords, transform1);
	if (i.Int(0, 3) == 0)
	{
		std::swap(shape1, shape2);
		std::swap(scale1, scale2);
		std::swap(transform1, transform2);
	}
	CollideShapeSettings settings;
	sBaseSettings(i, settings);
	settings.mBackFaceMode = sBackFaceMode(i);
	settings.mMaxSeparationDistance = sOneOf(i, { 0.0f, 0.0f, 0.02f, 0.5f });
	SubShapeIDCreator id1 = sID(i), id2 = sID(i);
	sWithCollectors<CollideShapeCollector>(i, o, { -0.25f, 0.0f, 0.1f, -10.0f }, [&](CollideShapeCollector &ioCollector) {
		CollisionDispatch::sCollideShapeVsShape(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, ioCollector); });
}

static void sCast(In &i, Out &o, bool inSphere)
{
	Field field(i);
	Vec3 scale1, scale2 = sScale(i, false);
	RefConst<Shape> shape1 = sConvex(i, inSphere, scale1).GetPtr(), shape2 = field.mShape;
	Mat44 transform2 = sTransform(i, 10);
	Mat44 start = sTransform(i, 0.5f);
	// Long casts cross many blocks, so that the order and the pruning of the walk show
	Vec3 target = scale2 * field.Point(i), from = scale2 * field.Point(i);
	Vec3 direction = i.Int(0, 1) == 0? 2.0f * (target - from) : Vec3(0, sOneOf(i, { -2.0f, -4.0f, 2.0f }), 0);
	start.SetTranslation(i.Int(0, 3) == 0? target : target - 0.5f * direction);
	// Beside the last column or row, where the ranges of a grid end
	In aside(i.Bits());
	if (int side = aside.Int(0, 7); side < 2)
	{
		float last = float(field.Get()->GetSampleCount() - 1);
		float out = last + aside.Range(0, 1.5f), height = aside.Range(-1, 1), along = aside.Range(0, last);
		Vec3 sample = side == 0? Vec3(out, height, along) : Vec3(along, height, out);
		start.SetTranslation(scale2 * (field.mOffset + field.mScale * sample));
	}
	sPush(i.mWords, start);
	sPush(i.mWords, direction);
	if (i.Int(0, 3) == 0)
	{
		std::swap(shape1, shape2);
		std::swap(scale1, scale2);
	}
	ShapeCastSettings settings;
	sBaseSettings(i, settings);
	settings.mBackFaceModeTriangles = sBackFaceMode(i);
	settings.mBackFaceModeConvex = sBackFaceMode(i);
	settings.mUseShrunkenShapeAndConvexRadius = i.Int(0, 1) != 0;
	settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
	settings.mExtraConvexRadius = sOneOf(i, { 0.0f, 0.0f, 0.1f });
	SubShapeIDCreator id1 = sID(i), id2 = sID(i);
	ShapeCast cast(shape1, scale1, start, direction);
	sWithCollectors<CastShapeCollector>(i, o, { 0.0f, 0.25f, 0.5f, -10.0f }, [&](CastShapeCollector &ioCollector) {
		CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, settings, shape2, scale2, ShapeFilter(), transform2, id1, id2, ioCollector); });
}

/// Records of a long run (3000 records, seed 67) in which a walk that visits other nodes than C++ does gives other
/// results. They are rare, so random records do not find them. One record in 8 replays each.
static void sReplay(In &i, Out &o, const char *inFunction, std::initializer_list<uint32> inRecords, void (*inRun)(In &, Out &))
{
	int choice = i.Int(0, 7);
	if (choice >= int(inRecords.size()))
		return;
	In replay(uint32(HashBytes(inFunction, uint(strlen(inFunction)), 67)) + inRecords.begin()[choice]);
	inRun(replay, o);
	i.mWords.insert(i.mWords.end(), replay.mWords.begin(), replay.mWords.end());
}

static void sCastConvex(In &i, Out &o) { sCast(i, o, false); }
static void sCastSphere(In &i, Out &o) { sCast(i, o, true); }

}

static Register sHeightFieldQuery("phys.height_field_query", {
	{ "queries", sQueries },
	{ "rays", sRays },
	{ "soft_body", sSoftBody },
	{ "collide_convex", [](In &i, Out &o) { sCollide(i, o, false); } },
	{ "collide_sphere", [](In &i, Out &o) { sCollide(i, o, true); } },
	{ "cast_convex", sCastConvex },
	{ "cast_sphere", sCastSphere },
	{ "rays_order", [](In &i, Out &o) { sReplay(i, o, "rays", { 696 }, sRays); } },
	{ "cast_convex_order", [](In &i, Out &o) { sReplay(i, o, "cast_convex", { 918, 1560 }, sCastConvex); } },
	{ "cast_sphere_order", [](In &i, Out &o) { sReplay(i, o, "cast_sphere", { 413, 908 }, sCastSphere); } },
});
