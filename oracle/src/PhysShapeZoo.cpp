// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// Every ordered pair of shapes. A record has only the seed of its shapes and queries, and the hashes of the results.
// Both sides draw the same values in the same order. See `tests/golden/shape_zoo.rs`.

#include "Oracle.h"
#include <Jolt/Core/HashCombine.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>

namespace { // Other files have types and functions with these names

struct Draw
{
	uint32 Int(uint32 inCount) { return mRandom() % inCount; }
	float F(float inMin, float inMax) { return (inMax - inMin) * (float(mRandom()) / 4294967296.0f) + inMin; }
	Vec3 V(float inMin, float inMax) { float x = F(inMin, inMax), y = F(inMin, inMax), z = F(inMin, inMax); return Vec3(x, y, z); }

	Quat Rot()
	{
		if (Int(8) == 0)
			return Quat::sIdentity();
		if (Int(4) == 0)
		{
			uint32 axis = Int(3);
			float v = Int(2) == 0? -0.70710677f : 0.70710677f;
			return Quat(axis == 0? v : 0.0f, axis == 1? v : 0.0f, axis == 2? v : 0.0f, 0.70710677f);
		}
		for (;;)
		{
			float x = F(-1, 1), y = F(-1, 1), z = F(-1, 1), w = F(-1, 1);
			Quat q(x, y, z, w);
			if (q.LengthSq() > 0.01f)
				return q.Normalized();
		}
	}

	Mat44 Transform(float inRange) { Quat q = Rot(); Vec3 p = V(-inRange, inRange); return Mat44::sRotationTranslation(q, p); }

	std::mt19937 mRandom;
};

RefConst<Shape> sHull(Draw &r)
{
	Array<Vec3> points;
	for (int n = 0; n < 8; ++n)
	{
		Vec3 point = Vec3::sZero();
		point.SetComponent(n % 6 / 2, n & 1? 1.0f : -1.0f);
		point += r.V(-0.4f, 0.4f);
		points.push_back(Vec3(point.GetX(), point.GetY(), point.GetZ())); // SetComponent does not set W
	}
	return ConvexHullShapeSettings(points).Create().Get();
}

/// 8 triangles
RefConst<Shape> sMesh(Draw &r)
{
	VertexList vertices;
	IndexedTriangleList triangles;
	for (int v = 0; v < 9; ++v)
		vertices.push_back(Float3(1.5f * float(v % 3 - 1), r.F(-0.5f, 0.5f), 1.5f * float(v / 3 - 1)));
	for (uint32 v : { 0, 1, 3, 4 })
	{
		triangles.push_back(IndexedTriangle(v, v + 3, v + 4, 0));
		triangles.push_back(IndexedTriangle(v, v + 4, v + 1, 0));
	}
	return MeshShapeSettings(vertices, triangles).Create().Get();
}

RefConst<Shape> sCompound(Draw &r, const Shape *inChild)
{
	StaticCompoundShapeSettings settings;
	settings.SetEmbedded();
	Vec3 position1 = r.V(-1, 1);
	Quat rotation1 = r.Rot();
	settings.AddShape(position1, rotation1, inChild);
	Vec3 position2 = r.V(-1.5f, 1.5f);
	float radius = r.F(0.2f, 0.6f);
	settings.AddShape(position2, Quat::sIdentity(), new SphereShape(radius));
	return settings.Create().Get();
}

/// 8 x 8 heights with holes, from -2 to 2 in X and Z
RefConst<Shape> sHeightField(Draw &r)
{
	float samples[64];
	for (float &sample : samples)
		sample = r.Int(16) == 0? HeightFieldShapeConstants::cNoCollisionValue : r.F(-0.5f, 0.5f);
	return HeightFieldShapeSettings(samples, Vec3(-2, 0, -2), Vec3(4.0f / 7.0f, 1, 4.0f / 7.0f), 8).Create().Get();
}

RefConst<Shape> sMutableCompound(Draw &r)
{
	MutableCompoundShapeSettings settings;
	settings.SetEmbedded();
	Vec3 position1 = r.V(-1, 1);
	Quat rotation1 = r.Rot();
	Vec3 half_extent = r.V(0.2f, 1);
	settings.AddShape(position1, rotation1, new BoxShape(half_extent));
	Vec3 position2 = r.V(-1.5f, 1.5f);
	float radius = r.F(0.2f, 0.6f);
	settings.AddShape(position2, Quat::sIdentity(), new SphereShape(radius));
	return settings.Create().Get();
}

/// A kind of shape. Two shapes that are not convex (mStatic) have no functions against each other.
struct Kind
{
	const char *mName;
	bool mStatic;
	RefConst<Shape> (*mMake)(Draw &);
};

// One line for each kind, in the order of `KINDS` in Rust
const Kind cKinds[] = {
	{ "sphere", false, [](Draw &r) -> RefConst<Shape> { return new SphereShape(r.F(0.2f, 1.5f)); } },
	{ "box", false, [](Draw &r) -> RefConst<Shape> { return new BoxShape(r.V(0.2f, 1.5f)); } },
	{ "triangle", false, [](Draw &r) -> RefConst<Shape> { Vec3 a = r.V(-2, 2); Vec3 b = r.V(-2, 2); Vec3 c = r.V(-2, 2); return new TriangleShape(a, b, c, r.Int(2) == 0? 0.0f : 0.05f); } },
	{ "capsule", false, [](Draw &r) -> RefConst<Shape> { float h = r.F(0.2f, 1.5f); return new CapsuleShape(h, r.F(0.2f, 1)); } },
	{ "tapered_capsule", false, [](Draw &r) -> RefConst<Shape> { float h = r.F(0.5f, 1.5f); float top = r.F(0.2f, 0.8f); float bottom = r.F(0.2f, 0.8f); return TaperedCapsuleShapeSettings(h, top, bottom).Create().Get(); } },
	{ "cylinder", false, [](Draw &r) -> RefConst<Shape> { float h = r.F(0.2f, 1.5f); return new CylinderShape(h, r.F(0.2f, 1)); } },
	{ "tapered_cylinder", false, [](Draw &r) -> RefConst<Shape> { float h = r.F(0.2f, 1.5f); float top = r.F(0.2f, 1); float bottom = r.F(0.2f, 1); return TaperedCylinderShapeSettings(h, top, bottom).Create().Get(); } },
	{ "hull", false, sHull },
	{ "mesh", true, sMesh },
	{ "plane", true, [](Draw &r) -> RefConst<Shape> { Vec3 n = r.V(-1, 1); float c = r.F(-1, 1); float half_extent = r.F(1, 5); return new PlaneShape(Plane(n.NormalizedOr(Vec3::sAxisY()), c), nullptr, half_extent); } },
	{ "empty", false, [](Draw &r) -> RefConst<Shape> { return new EmptyShape(r.V(-2, 2)); } },
	{ "compound", false, [](Draw &r) -> RefConst<Shape> { Vec3 half_extent = r.V(0.2f, 1); return sCompound(r, new BoxShape(half_extent)); } },
	{ "mutable_compound", false, sMutableCompound },
	{ "height_field", true, sHeightField },
};

/// A scale that inShape can have
Vec3 sScale(Draw &r, const Shape &inShape)
{
	float x = r.Int(3) == 0? -1.0f : 1.0f;
	float y = r.Int(3) == 0? -1.0f : 1.0f;
	float z = r.Int(3) == 0? -1.0f : 1.0f;
	Vec3 scale = r.F(0.5f, 2) * Vec3(x, y, z);
	if (r.Int(2) == 0)
		scale *= r.V(0.5f, 2);
	scale = inShape.MakeScaleValid(scale);
	if (r.Int(4) == 0 || !inShape.IsValidScale(scale))
		scale = Vec3::sOne();
	return scale;
}

/// The shape of a kind, one in two in a decorator or a compound
RefConst<Shape> sShape(Draw &r, const Kind &inKind)
{
	RefConst<Shape> shape = inKind.mMake(r);
	switch (r.Int(8))
	{
	case 0:
		{
			Vec3 scale = sScale(r, *shape);
			return new ScaledShape(shape, scale);
		}
	case 1:
		{
			Vec3 position = r.V(-1, 1);
			Quat rotation = r.Rot();
			return new RotatedTranslatedShape(position, rotation, shape);
		}
	case 2:
		return new OffsetCenterOfMassShape(shape, r.V(-1, 1));
	case 3:
		return sCompound(r, shape);
	default:
		return shape;
	}
}

void sWrite(Out &o, const Shape::SupportingFace &inFace)
{
	o(uint32(inFace.size()));
	for (Vec3 v : inFace)
		o(v);
}

void sWrite(Out &o, const CollideShapeResult &h)
{
	o(h.mContactPointOn1, h.mContactPointOn2, h.mPenetrationAxis, h.mPenetrationDepth, h.mSubShapeID1.GetValue(), h.mSubShapeID2.GetValue());
	sWrite(o, h.mShape1Face);
	sWrite(o, h.mShape2Face);
}

void sWrite(Out &o, const ShapeCastResult &h)
{
	sWrite(o, static_cast<const CollideShapeResult &>(h));
	o(h.mFraction, h.mIsBackFaceHit);
}

/// Rejects about 1 in 8 of the shapes and pairs, by their types, paths and a salt; without a salt none
struct Filter final : public ShapeFilter
{
	static bool sAccept(uint32 inSalt, uint32 inValue) { return inSalt == 0 || (((inSalt ^ inValue) * 0x9e3779b1U) >> 29) != 0; }

	bool ShouldCollide(const Shape *inShape2, const SubShapeID &inID2) const override
	{
		return sAccept(mSalt, inID2.GetValue() + uint32(inShape2->GetSubType()));
	}

	bool ShouldCollide(const Shape *inShape1, const SubShapeID &inID1, const Shape *inShape2, const SubShapeID &inID2) const override
	{
		return sAccept(mSalt, inID1.GetValue() + uint32(inShape1->GetSubType()) + 3 * (inID2.GetValue() + uint32(inShape2->GetSubType())));
	}

	uint32 mSalt;
};

/// Runs a query with a collector of all hits, of the closest or of any hit, and writes the hits
template <class C, class F> void sQuery(Draw &r, Out &o, const F &inQuery)
{
	AllHitCollisionCollector<C> all;
	ClosestHitCollisionCollector<C> closest;
	AnyHitCollisionCollector<C> any;
	switch (r.Int(4))
	{
	case 0:
		inQuery(static_cast<C &>(closest));
		if (closest.HadHit())
			all.mHits.push_back(closest.mHit);
		break;
	case 1:
		inQuery(static_cast<C &>(any));
		if (any.HadHit())
			all.mHits.push_back(any.mHit);
		break;
	default:
		inQuery(static_cast<C &>(all));
		break;
	}
	o(uint32(all.mHits.size()));
	for (const auto &h : all.mHits)
		sWrite(o, h);
}

void sSettings(Draw &r, CollideSettingsBase &ioSettings)
{
	ioSettings.mActiveEdgeMode = r.Int(2) == 0? EActiveEdgeMode::CollideOnlyWithActive : EActiveEdgeMode::CollideWithAll;
	ioSettings.mCollectFacesMode = r.Int(2) == 0? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
	if (r.Int(2) == 0)
		ioSettings.mActiveEdgeMovementDirection = r.V(-1, 1);
	if (r.Int(4) == 0)
	{
		ioSettings.mCollisionTolerance = 1.0e-3f;
		ioSettings.mPenetrationTolerance = 1.0e-2f;
	}
}

EBackFaceMode sBackFaces(Draw &r) { return r.Int(2) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces; }

SubShapeIDCreator sID(Draw &r) { return SubShapeIDCreator().PushID(r.Int(16), 4); }

void sHash(Out &o, const Out &inData)
{
	o(HashBytes(inData.mWords.data(), uint(inData.mWords.size() * sizeof(uint32))));
}

/// Writes the hashes of: collide, cast, and rays and points against the second shape
void sPair(const Kind &inKind1, const Kind &inKind2, In &i, Out &o)
{
	Draw r { std::mt19937(i.Bits()) };
	RefConst<Shape> shape1 = sShape(r, inKind1);
	RefConst<Shape> shape2 = sShape(r, inKind2);
	Vec3 scale1 = sScale(r, *shape1);
	Vec3 scale2 = sScale(r, *shape2);
	Mat44 transform1 = r.Transform(1);
	Mat44 transform2 = r.Transform(1);
	bool supported = !inKind1.mStatic || !inKind2.mStatic;
	Filter filter;
	filter.mSalt = r.Int(3) == 0? r.mRandom() | 1 : 0;

	Out collide;
	{
		CollideShapeSettings settings;
		sSettings(r, settings);
		settings.mMaxSeparationDistance = r.Int(2) == 0? r.F(0, 0.5f) : 0.0f;
		settings.mBackFaceMode = sBackFaces(r);
		SubShapeIDCreator id1 = sID(r);
		SubShapeIDCreator id2 = sID(r);
		if (supported)
			sQuery<CollideShapeCollector>(r, collide, [&](CollideShapeCollector &ioCollector) {
				CollisionDispatch::sCollideShapeVsShape(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, ioCollector, filter); });
	}
	sHash(o, collide);

	Out cast;
	{
		ShapeCastSettings settings;
		sSettings(r, settings);
		settings.mBackFaceModeTriangles = sBackFaces(r);
		settings.mBackFaceModeConvex = sBackFaces(r);
		settings.mUseShrunkenShapeAndConvexRadius = r.Int(2) == 0;
		settings.mReturnDeepestPoint = r.Int(2) == 0;
		settings.mExtraConvexRadius = r.Int(4) == 0? r.F(0, 0.3f) : 0.0f;
		Quat rotation = r.Rot();
		Vec3 start = r.V(-4, 4);
		Vec3 direction = r.V(-1.5f, 1.5f) - 1.5f * start;
		SubShapeIDCreator id1 = sID(r);
		SubShapeIDCreator id2 = sID(r);
		if (supported)
		{
			ShapeCast shape_cast(shape1, scale1, Mat44::sRotationTranslation(rotation, start), direction);
			sQuery<CastShapeCollector>(r, cast, [&](CastShapeCollector &ioCollector) {
				CollisionDispatch::sCastShapeVsShapeLocalSpace(shape_cast, settings, shape2, scale2, filter, transform2, id1, id2, ioCollector); });
		}
	}
	sHash(o, cast);

	Out rays;
	for (int n = 0; n < 4; ++n)
	{
		Vec3 origin = r.V(-4, 4);
		RayCast ray { origin, r.V(-3, 3) - 1.5f * origin };
		SubShapeIDCreator id = sID(r);
		RayCastResult hit;
		hit.mFraction = r.F(0.5f, 1.5f);
		bool is_hit = shape2->CastRay(ray, id, hit);
		rays(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeTriangles = sBackFaces(r);
		settings.mBackFaceModeConvex = sBackFaces(r);
		settings.mTreatConvexAsSolid = r.Int(2) == 0;
		AllHitCollisionCollector<CastRayCollector> all;
		shape2->CastRay(ray, settings, id, all, filter);
		rays(uint32(all.mHits.size()));
		for (const RayCastResult &h : all.mHits)
			rays(h.mFraction, h.mSubShapeID2.GetValue());

		AllHitCollisionCollector<CollidePointCollector> points;
		Vec3 point = r.V(-1.5f, 1.5f);
		shape2->CollidePoint(point, id, points, filter);
		rays(uint32(points.mHits.size()));
		for (const CollidePointResult &h : points.mHits)
			rays(h.mSubShapeID2.GetValue());
	}
	sHash(o, rays);
}

struct RegisterZoo
{
	RegisterZoo()
	{
		for (const Kind &kind1 : cKinds)
			for (const Kind &kind2 : cKinds)
				GetModules()["phys.shape_zoo"].emplace_back(std::string(kind1.mName) + "_" + kind2.mName, [&kind1, &kind2](In &i, Out &o) { sPair(kind1, kind2, i, o); });
	}
} sRegisterZoo;

} // namespace
