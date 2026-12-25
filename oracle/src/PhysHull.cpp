// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVertexIterator.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <fstream>
#include <sstream>

using Points = Array<Vec3>;

/// The point clouds of the samples of Jolt
static const std::vector<Points> &sAssets()
{
	static const std::vector<Points> assets = []() {
		std::string path = __FILE__;
		std::ifstream file(path.substr(0, path.rfind("oracle")) + "third_party/JoltPhysics/Assets/convex_hulls.bin", std::ios::binary);
		std::vector<Points> clouds;
		uint32 length;
		while (file.read(reinterpret_cast<char *>(&length), sizeof(length)))
		{
			Points &cloud = clouds.emplace_back();
			for (uint32 p = 0; p < length; ++p)
			{
				Float3 v;
				file.read(reinterpret_cast<char *>(&v), sizeof(v));
				cloud.push_back(Vec3(v));
			}
		}
		if (clouds.empty())
		{
			fprintf(stderr, "convex_hulls.bin is missing\n");
			exit(1);
		}
		return clouds; }();
	return assets;
}

/// Records only the value that inDraw returns
template <class D>
static auto sRecord(In &i, const D &inDraw)
{
	In raw(i.Bits());
	auto v = inDraw(raw);
	sPush(i.mWords, v);
	return v;
}

enum EKind { Asset, Cloud, Box, Sphere, Disc, ThreePoints, NumKinds };

/// The points of a hull. An asset is recorded as its number.
static Points sPoints(In &i, int inKind)
{
	In raw(i.Bits());
	sPush(i.mWords, inKind);
	Points points;
	if (inKind == Asset)
		return sAssets()[size_t(i.Int(0, int(sAssets().size()) - 1))];
	if (inKind == Cloud)
	{
		// One in two times with multiples of 0.5, which gives large faces, duplicates and flat hulls
		bool grid = raw.Int(0, 1) == 0;
		for (int n = raw.Int(3, 24); n > 0; --n)
		{
			Vec3 p = raw.V3(-1.5f, 1.5f);
			int x = raw.Int(-2, 2), y = raw.Int(-2, 2), z = raw.Int(-2, 2);
			points.push_back(grid? 0.5f * Vec3(float(x), float(y), float(z)) : p);
		}
	}
	else if (inKind == Box)
	{
		Mat44 m = raw.Int(0, 1) == 0? Mat44::sIdentity() : raw.Transform(3.0f);
		Vec3 extent = raw.V3(0.02f, 2.0f);
		for (int p = 0; p < 8; ++p)
			points.push_back(m * (extent * Vec3(p & 1? 1.0f : -1.0f, p & 2? 1.0f : -1.0f, p & 4? 1.0f : -1.0f)));
	}
	else
	{
		// More corners in a face than the 16 that GetSupportingFace returns
		Mat44 m = raw.Int(0, 1) == 0? Mat44::sIdentity() : raw.Transform(3.0f);
		int n = inKind == ThreePoints? 3 : raw.Int(4, 40);
		bool thick = raw.Int(0, 1) == 0;
		for (int p = 0; p < n; ++p)
		{
			Vec3 v = raw.Dir();
			if (inKind != Sphere)
			{
				float angle = 2.0f * JPH_PI * (float(p) + raw.Range(0, 0.5f)) / float(n);
				v = Vec3(Sin(angle), 0, Cos(angle));
			}
			points.push_back(m * v);
			if (inKind == Disc && thick)
				points.push_back(m * (v + Vec3(0, 0.3f, 0)));
		}
	}
	sPush(i.mWords, uint32(points.size()));
	for (Vec3 &p : points)
	{
		p = Vec3(p.GetX(), p.GetY(), p.GetZ()); // The shape saves the hidden fourth float, which new hulls in Rust have as Z. See sRestore.
		sPush(i.mWords, p);
	}
	return points;
}

static ConvexHullShapeSettings sSettings(In &i, const Points &inPoints)
{
	ConvexHullShapeSettings settings(inPoints, sRecord(i, [](In &raw) { return raw.Int(0, 2) == 0? 0.0f : raw.Range(0, 0.2f); }));
	settings.mMaxErrorConvexRadius = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? 0.05f : raw.Range(0, 0.5f); });
	settings.mHullTolerance = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? 1.0e-3f : raw.Range(0, 0.1f); });
	settings.mUserData = i.Bits();
	settings.mDensity = i.Range(1, 2000);
	return settings;
}

/// A hull and a scale: none, or one that can be negative
struct HullAndScale
{
						HullAndScale(In &i, int inKind)
	{
		// Again until there is a hull
		for (;;)
		{
			size_t size = i.mWords.size();
			ConvexHullShapeSettings settings = sSettings(i, sPoints(i, inKind));
			ShapeSettings::ShapeResult result = settings.Create();
			if (result.IsValid())
			{
				mShape = StaticCast<ConvexHullShape>(result.Get());
				break;
			}
			i.mWords.resize(size);
		}
		mScale = sRecord(i, [](In &raw) {
			int type = raw.Int(0, 3);
			if (type == 0)
				return Vec3::sOne();
			Vec3 scale = type == 1? Vec3::sReplicate(raw.Range(0.5f, 2)) : raw.V3(0.5f, 2);
			float x = raw.Int(0, 1) == 0? 1.0f : -1.0f, y = raw.Int(0, 1) == 0? 1.0f : -1.0f, z = raw.Int(0, 1) == 0? 1.0f : -1.0f;
			return scale * Vec3(x, y, z); });
	}
	explicit			HullAndScale(In &i) : HullAndScale(i, i.Int(0, NumKinds - 1)) { }

	/// A point near the hull: a corner, a point on a plane, or any one
	Vec3				Point(In &i) const
	{
		return sRecord(i, [this](In &raw) {
			int type = raw.Int(0, 3);
			uint index = raw.Bits();
			if (type == 0)
				return mShape->GetPoint(index % mShape->GetNumPoints());
			AABox bounds = mShape->GetLocalBounds();
			bounds.ExpandBy(Vec3::sReplicate(0.2f));
			Vec3 p = bounds.mMin + raw.V3(0, 1) * bounds.GetSize();
			return type == 1? mShape->GetPlanes()[index % mShape->GetNumFaces()].ProjectPointOnPlane(p) : p; });
	}

	Ref<ConvexHullShape> mShape;
	Vec3				mScale;
};

static uint32 sHash(const std::string &inBytes)
{
	uint32 hash = 0x811c9dc5;
	for (char c : inBytes)
		hash = (hash ^ uint8(c)) * 0x01000193;
	return hash;
}

static void sWrite(Out &o, const ShapeSettings &inSettings)
{
	ShapeSettings::ShapeResult result = inSettings.Create();
	o(result.IsValid());
	if (result.IsValid())
	{
		std::ostringstream stream;
		StreamOutWrapper wrapper(stream);
		result.Get()->SaveBinaryState(wrapper);
		std::string bytes = stream.str();
		o(uint32(bytes.size()), sHash(bytes));
	}
	else
		o(sHash(result.GetError().c_str()));
}

/// The bytes of the shape, or the error
static void sCreate(In &i, Out &o)
{
	int kind = i.Int(0, NumKinds + 1);
	if (kind < NumKinds)
		return sWrite(o, sSettings(i, sPoints(i, kind)));

	// An error: a negative radius, too few points, a line, a hull that leaves out a point
	Points points;
	int error = i.Int(0, 3);
	if (error == 3)
	{
		static const uint32 cPoints[5][3] = {
			{ 0x3a09f940, 0xba3f3bbf, 0xb9598f26 },
			{ 0x3a4020c4, 0xba8ea6de, 0xb8b95d18 },
			{ 0x3aa55d86, 0x390d961a, 0x38125e5b },
			{ 0x3aa1dafd, 0x3a42193e, 0xbaa2c10f },
			{ 0xba8de386, 0x3a102d1b, 0x381dc656 },
		};
		for (const uint32 *p : cPoints)
			points.push_back(Vec3(BitCast<float>(p[0]), BitCast<float>(p[1]), BitCast<float>(p[2])));
		for (Vec3 p : points)
			sPush(i.mWords, p);
		ConvexHullShapeSettings settings(points);
		settings.mHullTolerance = 1.0e-6f;
		return sWrite(o, settings);
	}
	int count = error == 1? 2 : 5;
	for (int p = 0; p < count; ++p)
		points.push_back(error == 2? Vec3(float(p), 0, 0) : i.Dir());
	sWrite(o, ConvexHullShapeSettings(points, error == 0? -0.1f : 0.1f));
}

/// Support points without the convex radius, which use the faces for shrinking
static void sShrunk(In &i, Out &o, const ConvexShape &inShape, Vec3 inScale)
{
	ConvexShape::SupportBuffer buffer;
	const ConvexShape::Support *support = inShape.GetSupportFunction(ConvexShape::ESupportMode::ExcludeConvexRadius, buffer, inScale);
	o(support->GetConvexRadius());
	for (int n = 0; n < 4; ++n)
		o(support->GetSupport(i.Dir()));
}

/// The error of the builder with a tolerance of 0.001 is 3.94 and 4.005 times the tolerance. With the tolerance 0 it is 2.3
/// times the coplanar distance.
static const std::vector<std::array<uint32, 3>> cErrorHulls[] = {
	{
		{ 0x3e22bec4, 0xbf06d716, 0x3f1b59d3 },
		{ 0xbe3387f0, 0x3f14bd5e, 0xbf2b5d78 },
		{ 0x3cfeb100, 0xbdd2f773, 0x3df3157f },
		{ 0x3e24f9ec, 0xbf08b005, 0x3f1d7a8c },
		{ 0x3dfa2fe8, 0xbe383902, 0x3c118569 },
		{ 0x3e687618, 0xbf2a7aa9, 0x3f30eb6c },
	},
	{
		{ 0xbe9b1d78, 0x3eb1dd18, 0x3e1a2e89 },
		{ 0x3eed0924, 0x3e5088f4, 0xbf3d00ae },
		{ 0xbeb8df70, 0x3f619c0f, 0xbe13472f },
		{ 0xbd69bd3c, 0x3e0e9942, 0xbcba33d5 },
		{ 0xbf186594, 0x3f40078e, 0x3e7f2844 },
		{ 0xbe8b14d2, 0x3f29b934, 0xbddd9925 },
		{ 0x3ec5ceb4, 0xbe681954, 0xbeaef746 },
	},
	{
		{ 0xbe885955, 0xbec54eec, 0xbeb15a2c },
		{ 0x3d728c78, 0x3e22ef38, 0xbe55154c },
		{ 0x3d984d54, 0x3e4bb73c, 0xbe83e8bd },
		{ 0x3c419548, 0x3cf16a07, 0xbd25c2ab },
		{ 0xbe0e8c2c, 0xbec182b6, 0x3efd13b4 },
	},
};

/// A prism with a pyramid as roof. The faces of the roof have the angle inTilt to the horizontal plane.
static Points sRoof(int inNumSides, float inTilt)
{
	Points points;
	for (int p = 0; p < inNumSides; ++p)
	{
		float angle = 2.0f * JPH_PI * float(p) / float(inNumSides);
		Vec3 v = inNumSides == 4? Vec3(p == 0 || p == 3? 1.0f : -1.0f, p < 2? 1.0f : -1.0f, 0) : Vec3(Cos(angle), Sin(angle), 0);
		points.push_back(Vec3(v.GetX(), v.GetY(), 0));
		points.push_back(Vec3(v.GetX(), v.GetY(), -1));
	}
	points.push_back(Vec3(0, 0, (inNumSides == 4? 1.0f : 0.5f) * Sin(inTilt) / Cos(inTilt)));
	return points;
}

/// Hulls near the limits of the constructor
static void sLimits(In &i, Out &o)
{
	auto test = [&](const Points &inPoints, float inTolerance) {
		sPush(i.mWords, uint32(inPoints.size()));
		for (Vec3 p : inPoints)
			sPush(i.mWords, p);
		sPush(i.mWords, inTolerance);
		ConvexHullShapeSettings settings(inPoints, 0.05f);
		settings.mHullTolerance = inTolerance;
		sWrite(o, settings);
		ShapeSettings::ShapeResult result = settings.Create();
		if (result.IsValid())
			sShrunk(i, o, *StaticCast<ConvexShape>(result.Get()), Vec3::sOne());
	};
	In raw(i.Bits());
	int error = raw.Int(0, 2);
	Points points;
	for (const std::array<uint32, 3> &p : cErrorHulls[error])
		points.push_back(Vec3(BitCast<float>(p[0]), BitCast<float>(p[1]), BitCast<float>(p[2])));
	test(points, error == 2? 0.0f : 1.0e-3f);
	test(sRoof(3, raw.Range(0.1385f, 0.1412f)), 1.0e-5f); // The normals of the roof have a volume near 0.05
	test(sRoof(3, raw.Range(0.01f, 0.01015f)), 1.0e-5f); // Near 1 degree between the normals
	test(sRoof(4, raw.Int(0, 1) == 0? 0.05f : 0.5f), 1.0e-5f); // Equal angles or equal volumes
}

/// A file with points whose fourth float is not Z. Half of the files have two equal planes, so that a corner moves back along
/// one normal.
static void sRestore(In &i, Out &o)
{
	In raw(i.Bits());
	Mat44 m = raw.Transform(3.0f);
	Points points;
	for (int n = raw.Int(4, 8); n > 0; --n)
		points.push_back(m * raw.V3(-1, 1));
	ShapeSettings::ShapeResult result = ConvexHullShapeSettings(points, 0.05f).Create();
	auto save = [](const Shape &inShape) { std::ostringstream stream; StreamOutWrapper wrapper(stream); inShape.SaveBinaryState(wrapper); return stream.str(); };
	std::string bytes = save(*result.Get());

	const ConvexHullShape *shape = StaticCast<ConvexHullShape>(result.Get());
	size_t first_point = 1 + 8 + 4 + 12 + 64 + 24 + 4, planes = first_point + 32 * shape->GetNumPoints() + 4 + 4 * shape->GetNumFaces() + 4;
	if (memcmp(&bytes[first_point + 8], &bytes[first_point + 12], 4) == 0)
	{
		fprintf(stderr, "The fourth float is Z\n");
		exit(1);
	}
	if (raw.Int(0, 1) == 0)
		memcpy(&bytes[planes], &bytes[planes + 16], 16);

	sPush(i.mWords, uint32(bytes.size()));
	bytes.resize((bytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < bytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, &bytes[b], 4);
		sPush(i.mWords, word);
	}

	std::istringstream stream(bytes);
	StreamInWrapper wrapper(stream);
	RefConst<Shape> restored = Shape::sRestoreFromBinaryState(wrapper).Get();
	std::string again = save(*restored);
	o(uint32(again.size()), sHash(again));
	sShrunk(i, o, *StaticCast<ConvexShape>(restored), Vec3::sOne());
	sShrunk(i, o, *StaticCast<ConvexShape>(restored), Vec3(1, -1.5f, 0.5f));
}

static void sFace(Out &o, const Shape::SupportingFace &inFace)
{
	o(uint32(inFace.size()));
	for (Vec3 v : inFace)
		o(v);
}

static void sQueries(In &i, Out &o)
{
	HullAndScale h(i);
	const ConvexHullShape &shape = *h.mShape;
	AABox local = shape.GetLocalBounds();
	o(shape.GetCenterOfMass(), local.mMin, local.mMax, shape.GetSubShapeIDBitsRecursive(), shape.GetInnerRadius(), shape.GetVolume(), shape.GetConvexRadius());
	o(shape.GetStats().mNumTriangles, shape.GetNumPoints(), shape.GetNumFaces());
	MassProperties mass = shape.GetMassProperties();
	o(mass.mMass, mass.mInertia);

	Mat44 transform = i.Transform(10);
	AABox world = shape.GetWorldSpaceBounds(transform, h.mScale);
	o(world.mMin, world.mMax);

	Vec3 scale = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? raw.V3(-2, 2) : raw.V3(-2.0e-6f, 2.0e-6f); });
	o(shape.IsValidScale(h.mScale), shape.IsValidScale(scale), shape.MakeScaleValid(scale));

	for (int n = 0; n < 4; ++n)
		o(shape.GetSurfaceNormal(SubShapeID(), h.Point(i)));
	for (int n = 0; n < 3; ++n)
	{
		Shape::SupportingFace face;
		shape.GetSupportingFace(SubShapeID(), i.Dir(), h.mScale, transform, face);
		sFace(o, face);
	}
	for (ConvexShape::ESupportMode mode : { ConvexShape::ESupportMode::ExcludeConvexRadius, ConvexShape::ESupportMode::IncludeConvexRadius, ConvexShape::ESupportMode::Default })
	{
		ConvexShape::SupportBuffer buffer;
		const ConvexShape::Support *support = shape.GetSupportFunction(mode, buffer, h.mScale);
		o(support->GetConvexRadius());
		for (int n = 0; n < 8; ++n)
			o(support->GetSupport(i.Dir()));
	}
}

namespace { // Another file has a type with this name
struct Filter final : public ShapeFilter
{
	bool				ShouldCollide(const Shape *, const SubShapeID &inID) const override { return inID.GetValue() != SubShapeIDCreator().PushID(0, 4).GetID().GetValue(); }
};
}

static SubShapeIDCreator sID(In &i)
{
	return SubShapeIDCreator().PushID(uint32(i.Int(0, 7)), 4);
}

static void sRays(In &i, Out &o, const HullAndScale &inHull)
{
	const ConvexHullShape &shape = *inHull.mShape;
	for (int n = 0; n < 8; ++n)
	{
		// From one point through another. In one of 8 the points are the same.
		Vec3 origin = inHull.Point(i), direction = i.Int(0, 7) == 0? Vec3::sZero() : inHull.Point(i) - origin;
		float before = i.Range(0, 2), length = i.Range(0, 3);
		RayCast ray { origin - before * direction, length * direction };
		SubShapeIDCreator id = sID(i);

		RayCastResult hit;
		hit.mFraction = sRecord(i, [](In &raw) { return raw.Int(0, 3) == 0? 0.25f : 1.0f + FLT_EPSILON; });
		bool is_hit = shape.CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeConvex = i.Int(0, 2) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
		settings.mTreatConvexAsSolid = i.Int(0, 1) != 0;
		AllHitCollisionCollector<CastRayCollector> all;
		shape.CastRay(ray, settings, id, all, Filter());
		o(uint32(all.mHits.size()));
		for (const RayCastResult &h : all.mHits)
			o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());

		// The front hit lowers the early out fraction before the test of the back
		ClosestHitCollisionCollector<CastRayCollector> closest;
		shape.CastRay(ray, settings, id, closest);
		o(closest.HadHit(), closest.mHit.mFraction);

		AllHitCollisionCollector<CollidePointCollector> points;
		shape.CollidePoint(origin, id, points, Filter());
		o(uint32(points.mHits.size()));
	}
}

/// All triangles, in parts of inMaxTriangles. The vertices are combined to one number, except the first ones.
static void sTriangles(In &i, Out &o)
{
	HullAndScale h(i);
	Quat rotation = i.Rot();
	Vec3 position = i.V3(-10, 10);
	int max_triangles = i.Int(32, 40);
	Shape::GetTrianglesContext context;
	h.mShape->GetTrianglesStart(context, AABox::sBiggest(), position, rotation, h.mScale);
	uint32 hash = 0;
	for (;;)
	{
		Float3 vertices[120];
		const PhysicsMaterial *materials[40];
		int count = h.mShape->GetTrianglesNext(context, max_triangles, vertices, materials);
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

static void sSubmerged(In &i, Out &o)
{
	HullAndScale h(i);
	for (int n = 0; n < 6; ++n)
	{
		// A surface through a point near the hull
		Mat44 transform = i.Transform(2);
		Vec3 normal = i.Dir(), point = transform * (h.mScale * h.Point(i));
		Plane surface = Plane::sFromPointAndNormal(point, normal);
		float total, submerged;
		Vec3 center;
		h.mShape->GetSubmergedVolume(transform, h.mScale, surface, total, submerged, center JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
		o(total, submerged, center);
	}
}

static void sSoftBody(In &i, Out &o)
{
	// Half are boxes, whose normals have zeros
	HullAndScale h(i, i.Int(0, 1) == 0? Box : i.Int(0, NumKinds - 1));
	Mat44 transform = i.Transform(2);
	Vec3 position[8];
	float inv_mass[8], penetration[8];
	Plane plane[8];
	int index[8];
	for (int v = 0; v < 8; ++v)
	{
		Vec3 local = h.Point(i);
		position[v] = transform * (h.mScale * local);
		inv_mass[v] = float(i.Int(0, 3));
		penetration[v] = sRecord(i, [](In &raw) { return raw.Int(0, 2) == 0? raw.Range(-1, 1) : -FLT_MAX; });
		plane[v] = Plane(Vec3::sAxisX(), float(v));
		index[v] = -1;
	}
	CollideSoftBodyVertexIterator vertices { StridedPtr<const Vec3>(position), StridedPtr<const float>(inv_mass), StridedPtr<Plane>(plane), StridedPtr<float>(penetration), StridedPtr<int>(index) };
	h.mShape->CollideSoftBodyVertices(transform, h.mScale, vertices, 8, 7);
	for (int v = 0; v < 8; ++v)
		o(plane[v].GetNormal(), plane[v].GetConstant(), penetration[v], index[v]);
}

static void sHit(Out &o, const CollideShapeResult &inHit)
{
	o(inHit.mContactPointOn1, inHit.mContactPointOn2, inHit.mPenetrationAxis, inHit.mPenetrationDepth);
	sFace(o, inHit.mShape1Face);
	sFace(o, inHit.mShape2Face);
}

/// Two hulls: collide, then cast the first one along a line
static void sCollide(In &i, Out &o)
{
	HullAndScale h1(i), h2(i);
	Mat44 transform1 = i.Transform(10), relative = i.Transform(1.5f), transform2 = transform1 * relative;

	CollideShapeSettings settings;
	settings.mCollectFacesMode = ECollectFacesMode::CollectFaces;
	settings.mMaxSeparationDistance = sRecord(i, [](In &raw) { return raw.Int(0, 1) == 0? 0.0f : raw.Range(0, 1); });
	AllHitCollisionCollector<CollideShapeCollector> hits;
	CollisionDispatch::sCollideShapeVsShape(h1.mShape, h2.mShape, h1.mScale, h2.mScale, transform1, transform2, SubShapeIDCreator(), SubShapeIDCreator(), settings, hits);
	o(uint32(hits.mHits.size()));
	for (const CollideShapeResult &hit : hits.mHits)
		sHit(o, hit);

	ShapeCastSettings cast_settings;
	cast_settings.mCollectFacesMode = ECollectFacesMode::CollectFaces;
	cast_settings.mUseShrunkenShapeAndConvexRadius = i.Int(0, 1) != 0;
	cast_settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
	Vec3 direction = i.V3(-3, 3);
	Mat44 start = relative.PostTranslated(-direction);
	AllHitCollisionCollector<CastShapeCollector> casts;
	CollisionDispatch::sCastShapeVsShapeLocalSpace(ShapeCast(h1.mShape, h1.mScale, start, direction), cast_settings, h2.mShape, h2.mScale, ShapeFilter(), transform2, SubShapeIDCreator(), SubShapeIDCreator(), casts);
	o(uint32(casts.mHits.size()));
	for (const ShapeCastResult &hit : casts.mHits)
	{
		sHit(o, hit);
		o(hit.mFraction);
	}
}

static Register sHull("phys.hull", {
	{ "create", sCreate },
	{ "limits", sLimits },
	{ "restore", sRestore },
	{ "queries", sQueries },
	{ "rays", [](In &i, Out &o) { sRays(i, o, HullAndScale(i)); } },
	// Two faces: C++ tests the edges with a vertex of the other face
	{ "flat_rays", [](In &i, Out &o) { sRays(i, o, HullAndScale(i, ThreePoints)); } },
	{ "triangles", sTriangles },
	{ "submerged_volume", sSubmerged },
	{ "soft_body", sSoftBody },
	{ "collide", sCollide },
});
