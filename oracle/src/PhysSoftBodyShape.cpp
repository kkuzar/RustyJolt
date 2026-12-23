// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodyShape.h>

namespace {

class Layers final : public BroadPhaseLayerInterface
{
public:
	uint				GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer		GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *		GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

uint64 sHash(const Words &inWords)			{ return HashBytes(inWords.data(), uint(inWords.size() * sizeof(uint32))); }

/// Any point, or one with multiples of 0.5, so that shapes touch exactly
Vec3 sPoint(In &i)
{
	if (i.Int(0, 1) == 0)
		return i.V3(-1.5f, 1.5f);
	int x = i.Int(-2, 2), y = i.Int(-2, 2), z = i.Int(-2, 2);
	return 0.5f * Vec3(float(x), float(y), float(z));
}

/// None, uniform with any signs, or any one if inUniform is false
Vec3 sScale(In &i, bool inUniform)
{
	int type = i.Int(0, 2);
	if (type == 0)
		return Vec3::sOne();
	float x = i.Int(0, 1) == 0? 1.0f : -1.0f, y = i.Int(0, 1) == 0? 1.0f : -1.0f, z = i.Int(0, 1) == 0? 1.0f : -1.0f;
	if (type == 1 || inUniform)
		return i.Range(0.5f, 2) * Vec3(x, y, z);
	Vec3 size = i.V3(0.5f, 2);
	return size * Vec3(x, y, z);
}

Mat44 sTransform(In &i, float inRange)
{
	int type = i.Int(0, 2);
	if (type == 0)
		return Mat44::sIdentity();
	Quat q = type == 1? Quat::sIdentity() : i.Rot();
	Vec3 translation = i.V3(-inRange, inRange);
	return Mat44::sRotationTranslation(q, translation);
}

/// A soft body whose vertices can have moved since its creation
struct Soft
{
	explicit			Soft(In &i)
	{
		Ref<SoftBodySharedSettings> s = new SoftBodySharedSettings;
		int type = i.Int(0, 7); // 0, 1 or 2 faces, a closed surface, many faces, else a few
		bool closed = type == 3 || type == 4;
		int num_vertices = closed? 6 : i.Int(3, 8);
		for (int v = 0; v < num_vertices; ++v)
		{
			Vec3 p;
			if (closed) // An octahedron, not always a regular one
			{
				p = Vec3::sZero();
				p.SetComponent(v / 2, v % 2 == 0? 1.0f : -1.0f);
				if (i.Int(0, 2) == 0)
					p += i.V3(-0.3f, 0.3f);
			}
			else
				p = sPoint(i);
			Float3 position;
			p.StoreFloat3(&position);
			s->mVertices.push_back(SoftBodySharedSettings::Vertex(position, Float3(0, 0, 0), i.Int(0, 5) == 0? 0.0f : 1.0f));
		}
		int num_materials = i.Int(1, 3);
		s->mMaterials.clear();
		for (int m = 0; m < num_materials; ++m)
			s->mMaterials.push_back(m == 1? nullptr : new PhysicsMaterialSimple("", Color::sBlack));
		if (closed)
		{
			for (int f = 0; f < 8; ++f)
			{
				uint32 x = f & 1, y = 2 + ((f >> 1) & 1), z = 4 + ((f >> 2) & 1);
				if (((f ^ (f >> 1) ^ (f >> 2)) & 1) != 0)
					std::swap(y, z);
				s->mFaces.push_back(SoftBodySharedSettings::Face(x, y, z, uint32(i.Int(0, num_materials - 1))));
			}
		}
		else
		{
			int num_faces = type < 3? type : type == 5? i.Int(30, 70) : i.Int(3, 9);
			for (int f = 0; f < num_faces; ++f)
			{
				// Often two corners are the same vertex, or the vertices are on a line
				uint32 a = uint32(i.Int(0, num_vertices - 1)), b = uint32(i.Int(0, num_vertices - 1)), c = uint32(i.Int(0, num_vertices - 1));
				s->mFaces.push_back(SoftBodySharedSettings::Face(a, b, c, uint32(i.Int(0, num_materials - 1))));
			}
		}
		s->Optimize();
		mSettings = s;

		SoftBodyCreationSettings creation(s, RVec3::sZero(), Quat::sIdentity(), 0);
		creation.mFacesDoubleSided = i.Int(0, 2) == 0;
		mManager.Init(1, 1, mLayers);
		mBody = mManager.AllocateSoftBody(creation);

		SoftBodyMotionProperties *mp = static_cast<SoftBodyMotionProperties *>(mBody->GetMotionProperties());
		for (int n = i.Int(0, 2); n > 0; --n)
		{
			int v = i.Int(0, num_vertices - 1);
			mp->GetVertex(uint(v)).mPosition = sPoint(i);
		}
	}

						~Soft()														{ mManager.FreeBody(mBody); }

	const SoftBodyShape *Get() const												{ return static_cast<const SoftBodyShape *>(mBody->GetShape()); }

	uint				NumFaces() const											{ return uint(mSettings->mFaces.size()); }

	/// -1 for the default. C++ returns a null pointer for a material that is not set, Rust the default.
	int					GetMaterial(const PhysicsMaterial *inMaterial) const
	{
		for (size_t m = 0; m < mSettings->mMaterials.size(); ++m)
			if (inMaterial != nullptr && mSettings->mMaterials[m] == inMaterial)
				return int(m);
		return -1;
	}

	Layers				mLayers;
	BodyManager			mManager;
	Ref<SoftBodySharedSettings> mSettings;
	Body *				mBody;
};

/// The path to the shape: up to 16 bits
SubShapeIDCreator sID(In &i)
{
	int bits = i.Int(0, 16);
	uint32 value = i.Bits() & ((1U << bits) - 1);
	return SubShapeIDCreator().PushID(value, uint(bits));
}

/// Rejects the whole shape, one face or nothing
struct Filter final : public ShapeFilter
{
	bool				ShouldCollide(const Shape *, const SubShapeID &inID) const override { return inID.GetValue() != mReject; }
	uint32				mReject = 0;
};

uint32 sReject(In &i, const SubShapeIDCreator &inID, uint inBits)
{
	int type = i.Int(0, 7);
	return type == 0? inID.GetID().GetValue() : type == 1 && inBits < 16? inID.PushID(0, inBits).GetID().GetValue() : 0x12345678;
}

/// Stops after a number of hits
template <class Base>
struct StopCollector final : public Base
{
	void				AddHit(const typename Base::ResultType &inResult) override
	{
		mHits.push_back(inResult);
		if (int(mHits.size()) == mMax)
			this->ForceEarlyOut();
	}
	Array<typename Base::ResultType> mHits;
	int					mMax = 1;
};

void sHit(Words &w, const RayCastResult &inHit)
{
	sPush(w, inHit.mBodyID.GetIndexAndSequenceNumber());
	sPush(w, inHit.mFraction);
	sPush(w, inHit.mSubShapeID2.GetValue());
}

void sHit(Words &w, const CollidePointResult &inHit)
{
	sPush(w, inHit.mBodyID.GetIndexAndSequenceNumber());
	sPush(w, inHit.mSubShapeID2.GetValue());
}

void sHit(Words &w, const CollideShapeResult &inHit)
{
	sPush(w, inHit.mContactPointOn1);
	sPush(w, inHit.mContactPointOn2);
	sPush(w, inHit.mPenetrationAxis);
	sPush(w, inHit.mPenetrationDepth);
	sPush(w, inHit.mSubShapeID1.GetValue());
	sPush(w, inHit.mSubShapeID2.GetValue());
	for (const CollideShapeResult::Face *face : { &inHit.mShape1Face, &inHit.mShape2Face })
	{
		sPush(w, uint32(face->size()));
		for (Vec3 v : *face)
			sPush(w, v);
	}
}

void sHit(Words &w, const ShapeCastResult &inHit)
{
	sHit(w, static_cast<const CollideShapeResult &>(inHit));
	sPush(w, inHit.mFraction);
	sPush(w, inHit.mIsBackFaceHit);
}

/// All hits, then those of a collector that stops, then the closest one
template <class Collector, class F>
void sCollect(In &i, Out &o, const F &inFunction)
{
	TransformedShape context;
	context.mBodyID = BodyID(uint32(i.Int(0, 100)));

	auto put = [&o](const auto &inHits) {
		Words words;
		for (const auto &hit : inHits)
			sHit(words, hit);
		o(uint32(inHits.size()), sHash(words));
	};

	AllHitCollisionCollector<Collector> all;
	all.SetContext(&context);
	inFunction(all);
	put(all.mHits);

	StopCollector<Collector> stop;
	stop.SetContext(&context);
	stop.mMax = i.Int(1, 3);
	inFunction(stop);
	put(stop.mHits);

	ClosestHitCollisionCollector<Collector> closest;
	closest.SetContext(&context);
	inFunction(closest);
	o(closest.HadHit());
	if (closest.HadHit())
	{
		Words words;
		sHit(words, closest.mHit);
		o(sHash(words));
	}
}

EBackFaceMode sBackFaceMode(In &i)
{
	return i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
}

/// The soft body, sometimes in a decorator
RefConst<Shape> sDecorate(In &i, const Shape *inShape, Vec3 &ioScale)
{
	int type = i.Int(0, 5);
	if (type == 0)
		return new ScaledShape(inShape, sScale(i, false));
	if (type == 1)
	{
		Vec3 position = i.V3(-1, 1);
		Quat rotation = i.Rot();
		ioScale = Vec3::sOne(); // A scale of a rotated shape would shear it
		return new RotatedTranslatedShape(position, rotation, inShape);
	}
	return inShape;
}

void sQueries(In &i, Out &o)
{
	Soft soft(i);
	const SoftBodyShape *shape = soft.Get();
	uint bits = shape->GetSubShapeIDBits();
	AABox local = shape->GetLocalBounds();
	o(bits, shape->GetSubShapeIDBitsRecursive(), local.mMin, local.mMax, shape->GetVolume(), shape->GetStats().mNumTriangles, shape->GetInnerRadius(), shape->MustBeStatic(), shape->GetCenterOfMass(), shape->GetMassProperties().mMass);

	float total, submerged;
	Vec3 buoyancy;
	shape->GetSubmergedVolume(Mat44::sIdentity(), Vec3::sOne(), Plane(Vec3::sAxisY(), 0), total, submerged, buoyancy JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
	o(total, submerged, buoyancy);

	Mat44 transform = sTransform(i, 2);
	Vec3 scale = sScale(i, false), direction = i.V3(-1, 1);
	Words faces;
	for (uint f = 0; f < soft.NumFaces(); ++f)
	{
		SubShapeID id = SubShapeIDCreator().PushID(f, bits).GetID();
		sPush(faces, shape->GetFaceIndex(id));
		sPush(faces, shape->GetSurfaceNormal(id, direction));
		sPush(faces, soft.GetMaterial(shape->GetMaterial(id)));
		Shape::SupportingFace face;
		shape->GetSupportingFace(id, direction, scale, transform, face);
		for (Vec3 v : face)
			sPush(faces, v);
	}
	o(sHash(faces));

	Vec3 position = i.V3(-1, 1);
	Quat rotation = i.Rot();
	Shape::GetTrianglesContext context;
	shape->GetTrianglesStart(context, AABox(-Vec3::sOne(), Vec3::sOne()), position, rotation, scale);
	int max_triangles = i.Int(Shape::cGetTrianglesMinTrianglesRequested, 40);
	bool with_materials = i.Int(0, 3) != 0;
	for (int count = -1; count != 0;)
	{
		Float3 vertices[3 * 40];
		const PhysicsMaterial *materials[40];
		count = shape->GetTrianglesNext(context, max_triangles, vertices, with_materials? materials : nullptr);
		Words words;
		for (int v = 0; v < 3 * count; ++v)
			sPush(words, Vec3(vertices[v]));
		if (with_materials)
			for (int m = 0; m < count; ++m)
				sPush(words, soft.GetMaterial(materials[m]));
		o(count, sHash(words));
	}

	Vec3 no_scale = Vec3::sOne();
	RefConst<Shape> outer = sDecorate(i, shape, no_scale);
	for (int n = 0; n < 6; ++n)
	{
		Vec3 origin = sPoint(i), target = sPoint(i);
		if (i.Int(0, 1) == 0) // Into the middle
			target = 0.25f * target;
		RayCast ray { origin, (i.Int(0, 1) == 0? 1.0f : 2.0f) * (target - origin) };
		SubShapeIDCreator id = sID(i);

		RayCastResult hit;
		static const float cFractions[] = { 1.0f + FLT_EPSILON, 1.0f + FLT_EPSILON, 1.0f + FLT_EPSILON, 0.5f, 0.25f, 0.0f };
		hit.mFraction = cFractions[i.Int(0, 5)];
		bool is_hit = outer->CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mBackFaceModeTriangles = sBackFaceMode(i);
		settings.mBackFaceModeConvex = sBackFaceMode(i);
		Filter filter;
		filter.mReject = sReject(i, id, bits);
		sCollect<CastRayCollector>(i, o, [&](CastRayCollector &ioCollector) { outer->CastRay(ray, settings, id, ioCollector, filter); });

		Vec3 point = i.Int(0, 1) == 0? origin : 0.5f * target;
		sCollect<CollidePointCollector>(i, o, [&](CollidePointCollector &ioCollector) { outer->CollidePoint(point, id, ioCollector, filter); });
	}
}

/// A sphere or another convex shape, and its scale
Ref<Shape> sConvex(In &i, Vec3 &outScale)
{
	int type = i.Int(0, 6);
	outScale = sScale(i, type <= 2 || type >= 5);
	if (type <= 1)
		return new SphereShape(i.Range(0.1f, 1));
	if (type == 2)
	{
		float half_height = i.Range(0.1f, 0.6f), radius = i.Range(0.1f, 0.6f);
		return new CapsuleShape(half_height, radius);
	}
	if (type == 3)
		return new BoxShape(i.V3(0.1f, 0.8f), 0.05f);
	if (type == 4)
	{
		Array<Vec3> points;
		for (int p = 0; p < 6; ++p)
			points.push_back(i.V3(-0.7f, 0.7f));
		return ConvexHullShapeSettings(points).Create().Get();
	}
	Vec3 v1 = sPoint(i), v2 = sPoint(i), v3 = sPoint(i);
	return new TriangleShape(v1, v2, v3);
}

void sBaseSettings(In &i, CollideSettingsBase &o)
{
	o.mActiveEdgeMode = i.Int(0, 3) != 0? EActiveEdgeMode::CollideOnlyWithActive : EActiveEdgeMode::CollideWithAll;
	o.mCollectFacesMode = i.Int(0, 1) == 0? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
	o.mActiveEdgeMovementDirection = i.V3(-1, 1);
}

void sCollide(In &i, Out &o)
{
	Soft soft(i);
	Vec3 scale1, scale2 = sScale(i, false);
	RefConst<Shape> shape1 = sConvex(i, scale1).GetPtr(), shape2 = sDecorate(i, soft.Get(), scale2);
	for (int n = 0; n < 8; ++n)
	{
		Mat44 transform2 = sTransform(i, 5);
		Quat rotation = i.Rot();
		Vec3 translation = scale2 * sPoint(i);
		Mat44 transform1 = transform2 * Mat44::sRotationTranslation(rotation, translation);
		CollideShapeSettings settings;
		sBaseSettings(i, settings);
		settings.mBackFaceMode = sBackFaceMode(i);
		static const float cDistances[] = { 0.0f, 0.02f, 0.5f };
		settings.mMaxSeparationDistance = cDistances[i.Int(0, 2)];
		SubShapeIDCreator id1 = sID(i), id2 = sID(i);
		bool swap = i.Int(0, 2) == 0;
		sCollect<CollideShapeCollector>(i, o, [&](CollideShapeCollector &ioCollector) {
			if (swap)
				CollisionDispatch::sCollideShapeVsShape(shape2, shape1, scale2, scale1, transform2, transform1, id2, id1, settings, ioCollector);
			else
				CollisionDispatch::sCollideShapeVsShape(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, ioCollector); });
	}
}

void sCast(In &i, Out &o)
{
	Soft soft(i);
	Vec3 scale1, scale2 = sScale(i, false);
	RefConst<Shape> shape1 = sConvex(i, scale1).GetPtr(), shape2 = sDecorate(i, soft.Get(), scale2);
	for (int n = 0; n < 8; ++n)
	{
		Mat44 transform2 = sTransform(i, 5);
		Mat44 start = sTransform(i, 0.5f);
		Vec3 target = scale2 * sPoint(i), direction = 2.0f * sPoint(i);
		start.SetTranslation(i.Int(0, 3) == 0? target : target - direction);
		ShapeCastSettings settings;
		sBaseSettings(i, settings);
		settings.mBackFaceModeTriangles = sBackFaceMode(i);
		settings.mBackFaceModeConvex = sBackFaceMode(i);
		settings.mUseShrunkenShapeAndConvexRadius = i.Int(0, 1) != 0;
		settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
		settings.mExtraConvexRadius = i.Int(0, 3) == 0? 0.1f : 0.0f;
		SubShapeIDCreator id1 = sID(i), id2 = sID(i);
		bool swap = i.Int(0, 3) == 0; // The soft body moves
		ShapeCast cast(swap? shape2.GetPtr() : shape1.GetPtr(), swap? scale2 : scale1, start, direction);
		sCollect<CastShapeCollector>(i, o, [&](CastShapeCollector &ioCollector) {
			CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, settings, swap? shape1.GetPtr() : shape2.GetPtr(), swap? scale1 : scale2, ShapeFilter(), transform2, swap? id2 : id1, swap? id1 : id2, ioCollector); });
	}
}

Register sRegister("phys.soft_body_shape", { { "queries", sQueries }, { "collide", sCollide }, { "cast", sCast } });

} // namespace
