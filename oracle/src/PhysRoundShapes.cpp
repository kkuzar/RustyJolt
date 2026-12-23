// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/UnorderedMap.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSoftBodyVertexIterator.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <sstream>

namespace { // Other files have types and functions with these names

/// Records only the value that inDraw returns
template <class D>
auto sRecord(In &i, const D &inDraw)
{
	In raw(i.Bits());
	auto v = inDraw(raw);
	sPush(i.mWords, v);
	return v;
}

/// Half height, top radius, bottom radius and convex radius: any size, multiples of 0.5, or with a special value
Vec4 sSizes(In &i, bool inInvalid)
{
	return sRecord(i, [inInvalid](In &raw) {
		Vec4 v;
		int type = raw.Int(-1, 3);
		for (int c = 0; c < 4; ++c)
			v[c] = type <= 0? raw.Range(0.2f, 2) : 0.5f * float(raw.Int(1, 3));
		v[3] = type <= 0? raw.Range(0, 0.3f) : 0.125f * float(raw.Int(0, 4));
		if (type == 3)
		{
			static const float cSpecial[] = { 0, 0, 1.0e-3f, 5.0e-4f, 2.0e-3f };
			v[raw.Int(0, 2)] = cSpecial[raw.Int(0, 4)];
		}
		if (raw.Int(0, 7) == 0)
			v[2] = v[1];
		if (inInvalid && raw.Int(0, 1) == 0)
			for (int c = raw.Int(1, 2); c > 0; --c)
				v[raw.Int(0, 3)] *= -float(raw.Int(0, 1));
		return v; });
}

Ref<ConvexShapeSettings> sSettings(In &i, int inType, Vec4Arg inSizes)
{
	Vec4 v = inSizes;
	Ref<ConvexShapeSettings> settings;
	switch (inType)
	{
	case 0:		settings = new CapsuleShapeSettings(v[0], v[1]); break;
	case 1:		settings = new TaperedCapsuleShapeSettings(v[0], v[1], v[2]); break;
	case 2:		settings = new CylinderShapeSettings(v[0], v[1], v[3]); break;
	case 3:		settings = new TaperedCylinderShapeSettings(v[0], v[1], v[2], v[3]); break;
	case 4:		settings = new SphereShapeSettings(v[1]); break;
	default:	settings = new BoxShapeSettings(Vec3(v[0], v[1], v[2]), v[3]); break;
	}
	settings->SetDensity(i.Range(500, 2000));
	settings->mUserData = i.Bits();
	return settings;
}

/// Draws until the shape is valid and has no decorator
RefConst<Shape> sShape(In &i, int inType)
{
	for (;;)
	{
		size_t size = i.mWords.size();
		ShapeSettings::ShapeResult result = sSettings(i, inType, sSizes(i, false))->Create();
		if (result.IsValid() && result.Get()->GetType() == EShapeType::Convex)
			return result.Get();
		i.mWords.resize(size);
	}
}

/// None, or any one that the shape can have
Vec3 sScale(In &i, const Shape &inShape)
{
	return sRecord(i, [&inShape](In &raw) {
		if (raw.Int(0, 2) == 0)
			return Vec3::sOne();
		auto sign = [&raw]() { return raw.Int(0, 1) == 0? 1.0f : -1.0f; };
		float x = sign(), y = sign(), z = sign();
		return inShape.MakeScaleValid(raw.V3(0.5f, 2) * Vec3(x, y, z)); });
}

/// None, a translation by multiples of 0.5, or any one
Mat44 sTransform(In &i, float inRange)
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

/// A point near the shape: any one, exactly on or in the middle of its parts, on its axis, or a multiple of 0.5
Vec3 sDrawPoint(In &raw, const Shape &inShape)
{
	AABox bounds = inShape.GetLocalBounds();
	Vec3 any = raw.V3(-1.5f, 1.5f);
	int type = raw.Int(0, 5);
	if (type < 2)
		return bounds.GetCenter() + any * bounds.GetExtent();
	int x = raw.Int(-3, 3), y = raw.Int(-3, 3), z = raw.Int(-3, 3);
	Vec3 grid = Vec3(float(x), float(y), float(z));
	if (type == 2)
		grid = Vec3(0, grid.GetY(), 0);
	if (type == 3)
		grid.SetZ(0);
	if (type < 5)
		return 0.5f * grid - inShape.GetCenterOfMass();
	return Vec3(0.5f * grid.GetX() * bounds.mMax.GetX(), grid.GetY() > 0? bounds.mMax.GetY() : bounds.mMin.GetY(), 0);
}

Vec3 sPoint(In &i, const Shape &inShape)
{
	return sRecord(i, [&inShape](In &raw) { return sDrawPoint(raw, inShape); });
}

/// Any direction, one with small integers (also 0), almost vertical, or almost opposite to a normal of the shape
Vec3 sDirection(In &i, const Shape &inShape)
{
	return sRecord(i, [&inShape](In &raw) {
		int type = raw.Int(0, 4);
		Vec3 v = raw.V3(-1, 1);
		if (type == 0)
			return v;
		if (type == 1)
		{
			int x = raw.Int(-1, 1), y = raw.Int(-1, 1), z = raw.Int(-1, 1);
			return Vec3(float(x), float(y), float(z));
		}
		if (type == 2)
			return v * Vec3(0.1f, 1, 0.1f);
		return 0.03f * v - raw.Range(0.5f, 2) * inShape.GetSurfaceNormal(SubShapeID(), sDrawPoint(raw, inShape)); });
}

SubShapeIDCreator sID(In &i)
{
	return SubShapeIDCreator().PushID(uint32(i.Int(0, 15)), 4);
}

/// Writes the ID, and rejects one in six shapes
struct Filter final : public ShapeFilter
{
						Filter(In &i, Out &ioOut) : mOut(ioOut), mAccept(i.Int(0, 5) != 0) { }

	bool				ShouldCollide(const Shape *inShape2, const SubShapeID &inID2) const override
	{
		mOut(uint32(inShape2->GetSubType()), inID2.GetValue());
		return mAccept;
	}

	Out &				mOut;
	bool				mAccept;
};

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

/// The error of the settings, or the bytes of the shape with its children
void sWrite(Out &o, const ShapeSettings::ShapeResult &inResult)
{
	std::string text = inResult.HasError()? std::string(inResult.GetError().c_str()) : std::string();
	if (inResult.IsValid())
	{
		std::ostringstream stream;
		StreamOutWrapper wrapper(stream);
		Shape::ShapeToIDMap shapes;
		Shape::MaterialToIDMap materials;
		inResult.Get()->SaveWithChildren(wrapper, shapes, materials);
		text = stream.str();
	}
	o(inResult.IsValid(), uint32(text.size()));
	text.resize((text.size() + 3) / 4 * 4);
	for (size_t c = 0; c < text.size(); c += 4)
	{
		uint32 word;
		memcpy(&word, text.data() + c, 4);
		o(word);
	}
}

void sCreate(In &i, Out &o)
{
	for (int type = 0; type < 4; ++type)
		sWrite(o, sSettings(i, type, sSizes(i, true))->Create());
}

void sQueries(In &i, Out &o)
{
	for (int type = 0; type < 4; ++type)
	{
		RefConst<Shape> shape = sShape(i, type);
		AABox local = shape->GetLocalBounds();
		MassProperties mass = shape->GetMassProperties();
		o(uint32(shape->GetSubType()), shape->GetCenterOfMass(), local.mMin, local.mMax, shape->GetInnerRadius(), shape->GetVolume(), mass.mMass, mass.mInertia.GetDiagonal3(), shape->GetSubShapeIDBitsRecursive(), shape->GetStats().mNumTriangles, shape->GetUserData());

		Vec3 scale = sScale(i, *shape), any_scale = i.V3(-2, 2);
		Mat44 transform = sTransform(i, 2);
		AABox world = shape->GetWorldSpaceBounds(transform, scale);
		o(world.mMin, world.mMax, shape->IsValidScale(scale), shape->IsValidScale(any_scale), shape->MakeScaleValid(any_scale), shape->IsValidScale(Vec3(0, 1, 0)));

		for (int n = 0; n < 3; ++n)
			o(shape->GetSurfaceNormal(SubShapeID(), sPoint(i, *shape)));
		for (int n = 0; n < 2; ++n)
		{
			Shape::SupportingFace face;
			shape->GetSupportingFace(SubShapeID(), sDirection(i, *shape), scale, transform, face);
			sWrite(o, face);
		}
		for (int n = 0; n < 3; ++n)
		{
			ConvexShape::SupportBuffer buffer;
			const ConvexShape::Support *support = static_cast<const ConvexShape *>(shape.GetPtr())->GetSupportFunction(ConvexShape::ESupportMode(n), buffer, scale);
			o(support->GetConvexRadius(), support->GetSupport(sDirection(i, *shape)), support->GetSupport(sDirection(i, *shape)));
		}
	}
}

void sRays(In &i, Out &o)
{
	TransformedShape context;
	context.mBodyID = BodyID(7);
	for (int type = 0; type < 4; ++type)
	{
		RefConst<Shape> shape = sShape(i, type);
		for (int n = 0; n < 2; ++n)
		{
			Vec3 origin = sPoint(i, *shape), target = sPoint(i, *shape);
			RayCast ray { origin, 2.0f * (target - origin) };
			SubShapeIDCreator id = sID(i);
			RayCastResult hit;
			hit.mFraction = i.Range(0.2f, 2);
			bool is_hit = shape->CastRay(ray, id, hit);
			o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

			RayCastSettings settings;
			settings.mBackFaceModeConvex = EBackFaceMode::CollideWithBackFaces;
			settings.mTreatConvexAsSolid = i.Int(0, 1) != 0;
			AllHitCollisionCollector<CastRayCollector> all;
			all.SetContext(&context);
			shape->CastRay(ray, settings, id, all, Filter(i, o));
			o(uint32(all.mHits.size()));
			for (const RayCastResult &h : all.mHits)
				o(h.mBodyID.GetIndexAndSequenceNumber(), h.mFraction, h.mSubShapeID2.GetValue());

			for (int p = 0; p < 2; ++p)
			{
				AllHitCollisionCollector<CollidePointCollector> points;
				points.SetContext(&context);
				Vec3 point = sPoint(i, *shape);
				shape->CollidePoint(point, id, points, Filter(i, o));
				o(uint32(points.mHits.size()));
				for (const CollidePointResult &h : points.mHits)
					o(h.mBodyID.GetIndexAndSequenceNumber(), h.mSubShapeID2.GetValue());
			}
		}
	}
}

void sVolumes(In &i, Out &o)
{
	constexpr int cNumVertices = 6;
	for (int type = 0; type < 4; ++type)
	{
		RefConst<Shape> shape = sShape(i, type);
		Vec3 scale = sScale(i, *shape);
		Mat44 transform = sTransform(i, 2);
		Vec3 position[cNumVertices];
		float inv_mass[cNumVertices], penetration[cNumVertices];
		Plane plane[cNumVertices];
		int index[cNumVertices];
		for (int v = 0; v < cNumVertices; ++v)
		{
			position[v] = sRecord(i, [&](In &raw) { return transform * (scale * sDrawPoint(raw, *shape)); });
			inv_mass[v] = float(i.Int(0, 9));
			penetration[v] = i.Int(0, 3) == 0? 0.0f : -10.0f;
			plane[v] = Plane(Vec3::sAxisX(), float(v));
			index[v] = -1;
		}
		CollideSoftBodyVertexIterator vertices { StridedPtr<const Vec3>(position), StridedPtr<const float>(inv_mass), StridedPtr<Plane>(plane), StridedPtr<float>(penetration), StridedPtr<int>(index) };
		shape->CollideSoftBodyVertices(transform, scale, vertices, cNumVertices, 7);
		for (int v = 0; v < cNumVertices; ++v)
			o(plane[v].GetNormal(), plane[v].GetConstant(), penetration[v], index[v]);

		Vec3 normal = i.Dir();
		Plane surface(normal, i.Range(-2, 2));
		float total, submerged;
		Vec3 center;
		shape->GetSubmergedVolume(transform, scale, surface, total, submerged, center JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
		o(total, submerged, center);
	}
}

/// For each call the number, the first vertex and a hash of all
void sTriangles(In &i, Out &o)
{
	for (int type = 0; type < 4; ++type)
	{
		RefConst<Shape> shape = sShape(i, type);
		Vec3 scale = sScale(i, *shape);
		Mat44 transform = sTransform(i, 2);
		int max_triangles = i.Int(32, 70);
		Shape::GetTrianglesContext context;
		shape->GetTrianglesStart(context, AABox::sBiggest(), transform.GetTranslation(), transform.GetQuaternion(), scale);
		Float3 vertices[3 * 70];
		while (int count = shape->GetTrianglesNext(context, max_triangles, vertices))
		{
			uint32 hash = 0;
			for (int v = 0; v < 3 * count; ++v)
				for (int c = 0; c < 3; ++c)
					hash = hash * 31 + BitCast<uint32>(vertices[v][c]);
			o(count, Vec3(vertices[0]), hash);
		}
		o(0);
	}
}

/// Directions and positions for which two parts of the shape are equally close. Random ones seldom are. There is one record
/// per case, the others are empty.
void sEdges(In &i, Out &o)
{
	auto bits = [](uint32 inX, uint32 inY, uint32 inZ) { return Vec3(BitCast<float>(inX), BitCast<float>(inY), BitCast<float>(inZ)); };
	struct Case
	{
		int				mType;
		Vec4			mSizes;
		Vec3			mPosition = Vec3::sZero();
	};
	static const Case cCases[] = {
		{ 0, Vec4(0.625f, 1, 0, 0) },
		{ 0, Vec4(0.005f, 1, 0, 0) },
		// The side has the direction (3, 4) or (3, -4)
		{ 1, Vec4(0.625f, 1, 0.25f, 0) },
		{ 1, Vec4(0.625f, 0.25f, 1, 0) },
		// The sine of the side is 1 by round off
		{ 1, Vec4(0.54138297f, 1.6389498f, 0.556184f, 0) },
		{ 2, Vec4(1, 1, 0, 0.125f) },
		{ 3, Vec4(1, 0.5f, 1, 0.125f) },
		{ 3, Vec4(1, 1, 0, 0.125f) },
		{ 3, Vec4(1, 1.0e-3f, 0.5f, 0) },
		{ 3, Vec4(1, 0.5f, 1.0e-3f, 0) },
		// The position is on a line between two regions, and round off makes the results of both different
		{ 3, Vec4(0.0625f, 1.625f, 0.5f, 0), bits(0x3f79999a, 0x3d2d5dfa, 0x3fa66667) },
		{ 3, Vec4(1.0625f, 0.875f, 0.1875f, 0), bits(0x3e3b6a03, 0xbfbb7b56, 0x3d26d9cc) },
		{ 3, Vec4(0.0625f, 1.9375f, 0.6875f, 0), bits(0x3f94cccd, 0x3d3470fa, 0x3fc66667) },
		{ 3, Vec4(0.125f, 1.25f, 0.6875f, 0), bits(0x3ed33334, 0xbe1818e0, 0x3f0ccccd) },
	};
	static size_t sNext = 0;
	if (sNext == std::size(cCases))
	{
		sPush(i.mWords, false);
		return;
	}
	const Case &c = cCases[sNext++];
	sPush(i.mWords, true);
	sPush(i.mWords, c.mType);
	sPush(i.mWords, 0);
	sPush(i.mWords, c.mSizes);
	ShapeSettings::ShapeResult result = sSettings(i, c.mType, c.mSizes)->Create();
	sWrite(o, result);
	const ConvexShape *shape = static_cast<const ConvexShape *>(result.Get().GetPtr());

	for (Vec3 scale : { Vec3(1, 1.00005f, 1), Vec3::sZero() })
	{
		sPush(i.mWords, scale);
		o(shape->IsValidScale(scale), shape->MakeScaleValid(scale));
		if (shape->IsValidScale(scale))
		{
			AABox bounds = shape->GetWorldSpaceBounds(Mat44::sIdentity(), scale);
			o(bounds.mMin, bounds.mMax);
		}
	}

	for (Vec3 direction : { Vec3::sZero(), Vec3(0, 1, 0), Vec3(0, -1, 0), Vec3(4, 3, 0), Vec3(4, -3, 0), Vec3(0.8f, 0.6f, 0), Vec3(0.8f, -0.6f, 0), Vec3(1, 1, 0), Vec3(1, -1, 0), Vec3(2, -1, 0) })
	{
		sPush(i.mWords, direction);
		Shape::SupportingFace face;
		shape->GetSupportingFace(SubShapeID(), direction, Vec3::sOne(), Mat44::sIdentity(), face);
		o(uint32(face.size()), face.empty()? Vec3::sZero() : face[0]);
		for (int mode = 0; mode < 2; ++mode)
		{
			ConvexShape::SupportBuffer buffer;
			o(shape->GetSupportFunction(ConvexShape::ESupportMode(mode), buffer, Vec3::sOne())->GetSupport(direction));
		}
	}

	// The top and the bottom begin 1e-5 inside
	float top = shape->GetLocalBounds().mMax.GetY(), bottom = shape->GetLocalBounds().mMin.GetY();
	for (Vec3 position : { c.mPosition, Vec3(0, 1, 0), Vec3(0, 0.25f, 0), Vec3(0, -0.25f, 0), Vec3(0, -1, 0), Vec3(1, 0.5f, 0), Vec3(1, -0.5f, 0), Vec3(0.5f, 0, 0), Vec3(0.3f, top - 0.9e-5f, 0), Vec3(0.3f, top - 1.1e-5f, 0), Vec3(0.3f, bottom + 0.9e-5f, 0), Vec3(0.3f, bottom + 1.1e-5f, 0) })
	{
		sPush(i.mWords, position);
		float inv_mass = 1, penetration = -10;
		Plane plane(Vec3::sAxisX(), 0);
		int index = -1;
		CollideSoftBodyVertexIterator vertices { StridedPtr<const Vec3>(&position), StridedPtr<const float>(&inv_mass), StridedPtr<Plane>(&plane), StridedPtr<float>(&penetration), StridedPtr<int>(&index) };
		shape->CollideSoftBodyVertices(Mat44::sIdentity(), Vec3::sOne(), vertices, 1, 7);
		o(plane.GetNormal(), plane.GetConstant(), penetration, shape->GetSurfaceNormal(SubShapeID(), position));
	}

	Shape::GetTrianglesContext context;
	shape->GetTrianglesStart(context, AABox::sBiggest(), Vec3::sZero(), Quat::sIdentity(), Vec3::sOne());
	Float3 triangles[3 * 32];
	o(shape->GetTrianglesNext(context, 32, triangles));
}

/// Two shapes, one of them is round
void sPair(In &i, RefConst<Shape> &outShape1, RefConst<Shape> &outShape2)
{
	int type1 = i.Int(0, 5), type2 = i.Int(0, type1 < 4? 5 : 3);
	outShape1 = sShape(i, type1);
	outShape2 = sShape(i, type2);
}

void sCollide(In &i, Out &o)
{
	TransformedShape context;
	context.mBodyID = BodyID(7);
	RefConst<Shape> shape1, shape2;
	sPair(i, shape1, shape2);
	Vec3 scale1 = sScale(i, *shape1), scale2 = sScale(i, *shape2);
	Mat44 transform1 = sTransform(i, 1), transform2 = sTransform(i, 1);
	CollideShapeSettings settings;
	settings.mCollectFacesMode = ECollectFacesMode::CollectFaces;
	settings.mMaxSeparationDistance = i.Range(0, 1);
	SubShapeIDCreator id1 = sID(i), id2 = sID(i);
	AllHitCollisionCollector<CollideShapeCollector> all;
	all.SetContext(&context);
	CollisionDispatch::sCollideShapeVsShape(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, all);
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
	Mat44 transform2 = sTransform(i, 1), start = sTransform(i, 4);
	// About to the middle of shape 2
	Vec3 direction = i.V3(-1, 1) - 1.5f * start.GetTranslation();
	ShapeCastSettings settings;
	settings.mCollectFacesMode = ECollectFacesMode::CollectFaces;
	settings.mBackFaceModeConvex = EBackFaceMode::CollideWithBackFaces;
	settings.mUseShrunkenShapeAndConvexRadius = i.Int(0, 1) != 0;
	settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
	SubShapeIDCreator id1 = sID(i), id2 = sID(i);
	AllHitCollisionCollector<CastShapeCollector> all;
	all.SetContext(&context);
	ShapeCast cast(shape1, scale1, start, direction);
	CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, settings, shape2, scale2, ShapeFilter(), transform2, id1, id2, all);
	o(uint32(all.mHits.size()));
	for (const ShapeCastResult &hit : all.mHits)
	{
		sWrite(o, static_cast<const CollideShapeResult &>(hit));
		o(hit.mFraction, hit.mIsBackFaceHit);
	}
}
}

static Register sRoundShapes("phys.round_shapes", {
	{ "create", sCreate },
	{ "queries", sQueries },
	{ "rays", sRays },
	{ "volumes", sVolumes },
	{ "triangles", sTriangles },
	{ "edges", sEdges },
	{ "collide", sCollide },
	{ "cast", sCast },
});
