// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVertexIterator.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <sstream>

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

static PhysicsMaterialList sMaterials(int inCount)
{
	PhysicsMaterialList materials;
	for (int m = 0; m < inCount; ++m)
		materials.push_back(m == 1? nullptr : new PhysicsMaterialSimple("", Color::sBlack));
	return materials;
}

/// Everything except the triangles
static void sSettings(In &i, MeshShapeSettings &o)
{
	o.mUserData = i.Bits();
	o.mMaxTrianglesPerLeaf = uint(i.Int(1, 8));
	o.mActiveEdgeCosThresholdAngle = sOneOf(i, { 0.996195f, 0.996195f, 0.8f, 0.0f, -0.0f, -1.0f, 1.0f, 2.0f });
	o.mPerTriangleUserData = i.Int(0, 1) != 0;
	o.mBuildQuality = i.Int(0, 1) == 0? MeshShapeSettings::EBuildQuality::FavorRuntimePerformance : MeshShapeSettings::EBuildQuality::FavorBuildSpeed;
}

struct Mesh
{
	explicit			Mesh(In &i, int inMinN, int inMaxN)
	{
		int n = i.Int(inMinN, inMaxN);
		int kind = i.Int(0, 2); // Flat, a few heights, any heights
		for (int z = 0; z <= n; ++z)
			for (int x = 0; x <= n; ++x)
			{
				float height = kind == 0? 0.0f : sRecord(i, [kind](In &raw) { return kind == 1? 0.25f * float(raw.Int(0, 2)) : raw.Range(-0.75f, 0.75f); });
				mSettings.mTriangleVertices.push_back(Float3(float(x) - 0.5f * float(n), height, float(z) - 0.5f * float(n)));
			}
		int num_materials = i.Int(0, 3);
		mSettings.mMaterials = sMaterials(num_materials);
		for (int z = 0; z < n; ++z)
			for (int x = 0; x < n; ++x)
			{
				uint32 v = uint32(z * (n + 1) + x), next_row = v + uint32(n) + 1, t = uint32(mSettings.mIndexedTriangles.size());
				uint32 material = num_materials == 0? 0 : t % uint32(num_materials);
				mSettings.mIndexedTriangles.push_back(IndexedTriangle(v, next_row, next_row + 1, material, 7 * t));
				mSettings.mIndexedTriangles.push_back(IndexedTriangle(v, next_row + 1, v + 1, material, 7 * t + 1));
			}
		sSettings(i, mSettings);
		mSettings.SetEmbedded();
		mShape = mSettings.Create().Get();
	}

	const MeshShape *	Get() const													{ return static_cast<const MeshShape *>(mShape.GetPtr()); }

	/// -1 for the default. C++ returns a null pointer for a material that is not set, Rust the default.
	int					GetMaterial(const PhysicsMaterial *inMaterial) const
	{
		if (inMaterial == nullptr || inMaterial == PhysicsMaterial::sDefault)
			return -1;
		for (size_t m = 0; m < mSettings.mMaterials.size(); ++m)
			if (mSettings.mMaterials[m] == inMaterial)
				return int(m);
		return -2;
	}

	MeshShapeSettings	mSettings;
	RefConst<Shape>		mShape;
};

/// A list of triangles with duplicates, lines and wrong values: what sanitize leaves, and the error or the bytes
static void sCreate(In &i, Out &o)
{
	// The last vertex can be so far away that small triangles are points after the compression
	VertexList vertices;
	for (int v = 0; v < 7; ++v)
	{
		Float3 vertex;
		sPoint(i, 1).StoreFloat3(&vertex);
		vertices.push_back(vertex);
	}
	vertices.push_back(Float3(0, sOneOf(i, { 1.0f, 1.0f, 4.0e6f }), 0));

	int constructor = i.Int(0, 3), num_materials = sRecord(i, [](In &raw) { static const int cCounts[] = { 0, 2, 3, 32, 33 }; return cCounts[raw.Int(0, 4)]; });
	int max_material = i.Int(0, 3) == 0? 3 : 0;
	IndexedTriangleList indexed;
	for (int n = i.Int(0, 9); n > 0; --n)
	{
		uint32 a = uint32(i.Int(0, 7)), b = uint32(i.Int(0, 7)), c = uint32(i.Int(0, 7));
		indexed.push_back(IndexedTriangle(a, b, c, uint32(i.Int(0, max_material)), uint32(i.Int(0, 1))));
		if (i.Int(0, 3) == 0) // The same triangle again, with the other user data one in two times
			indexed.push_back(IndexedTriangle(c, a, b, indexed.back().mMaterialIndex, uint32(i.Int(0, 1))));
	}

	MeshShapeSettings settings;
	if (constructor == 0)
	{
		TriangleList triangles;
		for (const IndexedTriangle &t : indexed)
			triangles.push_back(Triangle(vertices[t.mIdx[0]], vertices[t.mIdx[1]], vertices[t.mIdx[2]], t.mMaterialIndex, t.mUserData));
		settings = MeshShapeSettings(triangles, sMaterials(num_materials));
	}
	else if (constructor == 1)
	{
		settings.mTriangleVertices = vertices;
		settings.mIndexedTriangles = indexed;
		settings.mMaterials = sMaterials(num_materials);
	}
	else
		settings = MeshShapeSettings(vertices, indexed, sMaterials(num_materials));
	settings.SetEmbedded();
	sSettings(i, settings);
	if (i.Int(0, 7) == 0)
		settings.mMaxTrianglesPerLeaf = i.Int(0, 1) == 0? 0 : 9;

	o(uint32(settings.mTriangleVertices.size()), uint32(settings.mIndexedTriangles.size()));
	for (const IndexedTriangle &t : settings.mIndexedTriangles)
		o(t.mIdx[0], t.mIdx[1], t.mIdx[2], t.mMaterialIndex, t.mUserData);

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
	text.resize((text.size() + 3) & ~size_t(3));
	for (size_t c = 0; c < text.size(); c += 4)
	{
		uint32 word;
		memcpy(&word, &text[c], 4);
		o(word);
	}
}

static void sQueries(In &i, Out &o)
{
	Mesh mesh(i, 1, 6);
	const MeshShape *shape = mesh.Get();
	AABox local = shape->GetLocalBounds();
	o(local.mMin, local.mMax, shape->GetSubShapeIDBitsRecursive(), shape->GetInnerRadius(), shape->GetVolume(), shape->GetStats().mNumTriangles, shape->MustBeStatic());
	MassProperties mass = shape->GetMassProperties();
	o(mass.mMass, mass.mInertia);

	Mat44 transform = sTransform(i, 10);
	Vec3 scale = sScale(i, false);
	AABox world = shape->GetWorldSpaceBounds(transform, scale);
	o(world.mMin, world.mMax);
	Vec3 any_scale = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? raw.V3(-2, 2) : raw.V3(-2.0e-6f, 2.0e-6f); });
	o(shape->IsValidScale(scale), shape->IsValidScale(any_scale), shape->MakeScaleValid(any_scale));

	// What is known about the triangles that rays hit
	for (int n = 0; n < 4; ++n)
	{
		Vec3 origin = sPoint(i, 2), direction = i.V3(-1, 1);
		RayCastResult hit;
		if (!shape->CastRay({ origin - Vec3(0, 4, 0), Vec3(0, 8, 0) }, SubShapeIDCreator(), hit))
			continue;
		SubShapeID id = hit.mSubShapeID2;
		o(id.GetValue(), shape->GetSurfaceNormal(id, origin), shape->GetMaterialIndex(id), mesh.GetMaterial(shape->GetMaterial(id)));
		if (mesh.mSettings.mPerTriangleUserData) // Without it the result of C++ is not defined
			o(shape->GetTriangleUserData(id));
		Shape::SupportingFace face;
		shape->GetSupportingFace(id, direction, scale, transform, face);
		for (Vec3 v : face)
			o(v);
	}

	// All triangles in a box, in parts
	Quat rotation = i.Rot();
	Vec3 position = i.V3(-1, 1);
	Vec3 extent = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? raw.V3(0.2f, 1) : Vec3::sReplicate(100); });
	Shape::GetTrianglesContext context;
	shape->GetTrianglesStart(context, AABox(-extent, extent), position, rotation, scale);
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
			sPush(words, mesh.GetMaterial(materials[m]));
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

namespace { // Other files have a type with this name
struct Filter final : public ShapeFilter
{
	bool				ShouldCollide(const Shape *, const SubShapeID &inID) const override { return inID.GetValue() != SubShapeIDCreator().PushID(0, 4).GetID().GetValue(); }
};
}

static void sRays(In &i, Out &o)
{
	Mesh mesh(i, 1, 4);
	const MeshShape *shape = mesh.Get();
	for (int n = 0; n < 8; ++n)
	{
		Vec3 origin = sPoint(i, 2), direction = sPoint(i, 2);
		if (int type = i.Int(0, 3); type < 2) // Hits a flat mesh at exactly 0.5, or at 1/3 with rounding
			direction = Vec3(0, (type == 0? -2.0f : -3.0f) * origin.GetY(), 0);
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
		o(uint32(all.mHits.size()));
		for (const RayCastResult &h : all.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());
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
	Mesh mesh(i, 1, 4);
	Mat44 transform = sTransform(i, 1);
	Vec3 scale = sScale(i, false);
	constexpr int cNum = 8;
	Vec3 positions[cNum];
	float inv_masses[cNum], penetrations[cNum];
	Plane planes[cNum];
	int indices[cNum];
	for (int v = 0; v < cNum; ++v)
	{
		positions[v] = transform * (scale * sPoint(i, 2));
		sPush(i.mWords, positions[v]);
		inv_masses[v] = float(i.Int(0, 3));
		penetrations[v] = sOneOf(i, { -FLT_MAX, -FLT_MAX, 0.0f, -1.0f });
		planes[v] = Plane(Vec3::sAxisX(), float(v));
		indices[v] = -1;
	}
	CollideSoftBodyVertexIterator begin { StridedPtr<const Vec3>(positions), StridedPtr<const float>(inv_masses), StridedPtr<Plane>(planes), StridedPtr<float>(penetrations), StridedPtr<int>(indices) };
	mesh.mShape->CollideSoftBodyVertices(transform, scale, begin, cNum, 7);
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

/// All hits as a number, a hash and the depths, then the closest hit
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
	Mesh mesh(i, 1, 4);
	Vec3 scale1, scale2 = sScale(i, false);
	RefConst<Shape> shape1 = sConvex(i, inSphere, scale1).GetPtr(), shape2 = mesh.mShape;
	Mat44 transform2 = sTransform(i, 10);
	Mat44 local = sTransform(i, 0.5f);
	local.SetTranslation(scale2 * sPoint(i, 1.5f));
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
	Mesh mesh(i, 1, 4);
	Vec3 scale1, scale2 = sScale(i, false);
	RefConst<Shape> shape1 = sConvex(i, inSphere, scale1).GetPtr(), shape2 = mesh.mShape;
	Mat44 transform2 = sTransform(i, 10);
	Mat44 start = sTransform(i, 0.5f);
	Vec3 target = scale2 * sPoint(i, 1.5f), direction = 2.0f * sPoint(i, 1.5f);
	start.SetTranslation(i.Int(0, 3) == 0? target : target - direction);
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

namespace {
struct OneLayer final : public BroadPhaseLayerInterface
{
	uint				GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer		GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *		GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};
}

/// A shape on a flat floor of squares, close to an edge between two. If the squares do not share vertices, there is a small
/// gap, which only a larger tolerance closes. All hits, with and without the removal of internal edges.
static void sInternalEdges(In &i, Out &o)
{
	float gap = sOneOf(i, { 0.0f, 0.02f });
	VertexList vertices;
	IndexedTriangleList triangles;
	for (int x = -1; x < 1; ++x)
	{
		uint32 v = uint32(vertices.size());
		float min_x = float(x), max_x = float(x + 1) - gap;
		for (Float3 vertex : { Float3(min_x, 0, -1), Float3(min_x, 0, 1), Float3(max_x, 0, 1), Float3(max_x, 0, -1) })
			vertices.push_back(vertex);
		triangles.push_back(IndexedTriangle(v, v + 1, v + 2));
		triangles.push_back(IndexedTriangle(v, v + 2, v + 3));
	}
	if (gap == 0.0f)
		for (IndexedTriangle &t : triangles)
			for (uint32 &idx : t.mIdx)
				idx = idx == 4? 3 : idx == 5? 2 : idx;

	OneLayer layer;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter object_vs_object;
	PhysicsSystem system;
	system.Init(1, 0, 1, 1, layer, object_vs_broad_phase, object_vs_object);
	system.GetBodyInterface().CreateAndAddBody(BodyCreationSettings(new MeshShapeSettings(vertices, triangles), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, 0), EActivation::DontActivate);

	RefConst<Shape> shape;
	if (i.Int(0, 1) == 0)
		shape = new SphereShape(0.5f);
	else
		shape = new BoxShape(Vec3::sReplicate(0.5f));
	Vec3 position = sRecord(i, [](In &raw) { float x = raw.Range(-0.4f, 0.4f), y = raw.Range(0.42f, 0.49f), z = raw.Range(-0.6f, 0.6f); return Vec3(x, y, z); });
	CollideShapeSettings settings;
	sBaseSettings(i, settings);
	settings.mInternalEdgeRemovalVertexToleranceSq = sOneOf(i, { 1.0e-8f, 1.0e-3f });
	for (bool remove : { false, true })
	{
		AllHitCollisionCollector<CollideShapeCollector> all;
		RMat44 transform = RMat44::sTranslation(RVec3(position));
		if (remove)
			system.GetNarrowPhaseQuery().CollideShapeWithInternalEdgeRemoval(shape, Vec3::sOne(), transform, settings, RVec3::sZero(), all);
		else
			system.GetNarrowPhaseQuery().CollideShape(shape, Vec3::sOne(), transform, settings, RVec3::sZero(), all);
		all.SetContext(nullptr);
		o(uint32(all.mHits.size()));
		for (const CollideShapeResult &hit : all.mHits)
			sHit(o, hit);
	}
}

static Register sMesh("phys.mesh", {
	{ "create", sCreate },
	{ "queries", sQueries },
	{ "rays", sRays },
	{ "soft_body", sSoftBody },
	{ "collide_convex", [](In &i, Out &o) { sCollide(i, o, false); } },
	{ "collide_sphere", [](In &i, Out &o) { sCollide(i, o, true); } },
	{ "cast_convex", [](In &i, Out &o) { sCast(i, o, false); } },
	{ "cast_sphere", [](In &i, Out &o) { sCast(i, o, true); } },
	{ "internal_edges", sInternalEdges },
});
