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
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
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

/// Any rotation, the identity or 90 degrees around an axis; only the result is recorded after one word
Quat sRotation(In &i)
{
	In raw(i.Bits());
	Quat q = raw.Rot();
	if (raw.Int(0, 2) == 0)
	{
		Vec3 axis = Vec3::sZero();
		axis.SetComponent(uint(raw.Int(0, 2)), 1.0f);
		q = Quat(Vec4(sqrt(0.5f) * axis, sqrt(0.5f)));
	}
	sPush(i.mWords, q);
	return q;
}

/// Often on a grid, so that distances are equal; only the result is recorded after one word
Vec3 sPosition(In &i)
{
	In raw(i.Bits());
	Vec3 position = raw.V3(-3, 3);
	if (raw.Int(0, 2) == 0)
		position = Vec3(round(position.GetX()), round(position.GetY()), 0);
	sPush(i.mWords, position);
	return position;
}

/// A shape without children, or a compound when inDepth > 0. One in two is in a decorator.
RefConst<Shape> sShape(In &i, int inDepth)
{
	RefConst<Shape> shape;
	switch (i.Int(0, inDepth > 0? 5 : 3))
	{
	case 0:
		shape = new BoxShape(i.V3(0.2f, 1.5f));
		break;
	case 1:
		shape = new SphereShape(i.Range(0.2f, 1.5f));
		break;
	case 2:
	case 3:
		{
			Array<Vec3> points;
			for (int n = 0; n < 6; ++n)
			{
				Vec3 point = Vec3::sZero();
				point.SetComponent(n / 2, n & 1? 1.0f : -1.0f);
				point += i.V3(-0.3f, 0.3f);
				points.push_back(Vec3(point.GetX(), point.GetY(), point.GetZ())); // SetComponent does not set W, which is saved
			}
			shape = ConvexHullShapeSettings(points).Create().Get();
		}
		break;
	default:
		{
			Ref<CompoundShapeSettings> settings;
			if (i.Int(0, 1) == 0)
				settings = new StaticCompoundShapeSettings;
			else
				settings = new MutableCompoundShapeSettings;
			int count = i.Int(2, 6);
			for (int n = 0; n < count; ++n)
			{
				Vec3 position = sPosition(i);
				Quat rotation = sRotation(i);
				settings->AddShape(position, rotation, sShape(i, inDepth - 1), uint32(n));
			}
			shape = settings->Create().Get();
		}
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

/// The values of the shape and a hash of its saved bytes, which have the bounds of the blocks
void sState(In &i, Out &o, const MutableCompoundShape &inShape)
{
	AABox local = inShape.GetLocalBounds();
	o(inShape.GetCenterOfMass(), local.mMin, local.mMax, inShape.GetInnerRadius(), inShape.GetSubShapeIDBitsRecursive(), inShape.GetNumSubShapes());

	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	Shape::ShapeToIDMap shapes;
	Shape::MaterialToIDMap materials;
	inShape.SaveWithChildren(wrapper, shapes, materials);
	std::string text = stream.str();
	o(uint32(text.size()), HashBytes(text.data(), uint(text.size())));

	// The restored shape has the same bytes
	std::istringstream in(text);
	StreamInWrapper in_wrapper(in);
	Shape::IDToShapeMap id_to_shape;
	Shape::IDToMaterialMap id_to_material;
	Shape::ShapeResult restored = Shape::sRestoreWithChildren(in_wrapper, id_to_shape, id_to_material);
	std::ostringstream again;
	StreamOutWrapper again_wrapper(again);
	Shape::ShapeToIDMap shapes2;
	Shape::MaterialToIDMap materials2;
	restored.Get()->SaveWithChildren(again_wrapper, shapes2, materials2);
	o(again.str() == text);

	Mat44 transform = i.Transform(10);
	AABox world = inShape.GetWorldSpaceBounds(transform, sScale(i, inShape));
	o(world.mMin, world.mMax);
}

/// 0 to 6 or about 12 children and up to 12 edits. Writes the state after each step when inStates.
Ref<MutableCompoundShape> sEdited(In &i, Out &o, bool inStates)
{
	MutableCompoundShapeSettings settings;
	settings.SetEmbedded();
	int count = i.Int(0, 6);
	if (i.Int(0, 5) == 0)
		count += 7;
	for (int n = 0; n < count; ++n)
	{
		Vec3 position = sPosition(i);
		Quat rotation = sRotation(i);
		RefConst<Shape> child = sShape(i, 1);
		settings.AddShape(position, rotation, child, i.Bits());
	}
	settings.mUserData = i.Bits();
	Ref<MutableCompoundShape> shape = static_cast<MutableCompoundShape *>(settings.Create().Get().GetPtr());
	if (inStates)
		sState(i, o, *shape);

	for (int edit = i.Int(0, 12); edit > 0; --edit)
	{
		int n = int(shape->GetNumSubShapes());
		switch (n == 0? 0 : i.Int(0, 8))
		{
		case 0:
		case 1:
			{
				Vec3 position = sPosition(i);
				Quat rotation = sRotation(i);
				RefConst<Shape> child = sShape(i, 1);
				uint32 user_data = i.Bits();
				o(shape->AddShape(position, rotation, child, user_data, uint(i.Int(0, n + 1))));
			}
			break;
		case 2:
			shape->RemoveShape(uint(i.Int(0, n - 1)));
			break;
		case 3:
			{
				uint index = uint(i.Int(0, n - 1));
				Vec3 position = sPosition(i);
				Quat rotation = sRotation(i);
				if (i.Int(0, 1) == 0)
					shape->ModifyShape(index, position, rotation);
				else
					shape->ModifyShape(index, position, rotation, sShape(i, 1));
			}
			break;
		case 4:
			{
				int start = i.Int(0, n - 1), number = i.Int(0, n - start);
				bool with_shapes = i.Int(0, 1) == 0;
				Array<Vec3> positions(number + 1);
				Array<Quat> rotations(number + 1);
				Array<RefConst<Shape>> children(number + 1);
				Array<const Shape *> pointers(number + 1);
				for (int c = 0; c < number; ++c)
				{
					positions[c] = sPosition(i);
					rotations[c] = sRotation(i);
					if (with_shapes)
					{
						children[c] = sShape(i, 1);
						pointers[c] = children[c];
					}
				}
				if (with_shapes)
					shape->ModifyShapes(uint(start), uint(number), positions.data(), rotations.data(), pointers.data());
				else
					shape->ModifyShapes(uint(start), uint(number), positions.data(), rotations.data());
			}
			break;
		case 5:
		case 6:
			shape->AdjustCenterOfMass();
			break;
		case 7:
			{
				uint index = uint(i.Int(0, n - 1));
				shape->SetCompoundUserData(index, i.Bits());
			}
			break;
		default:
			shape = shape->Clone();
			break;
		}
		if (inStates)
			sState(i, o, *shape);
	}
	return shape;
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

/// Keeps all hits, but asks to stop at each one
template <class C> struct Stop : public AllHitCollisionCollector<C>
{
	void				AddHit(const typename C::ResultType &inResult) override
	{
		AllHitCollisionCollector<C>::AddHit(inResult);
		this->ForceEarlyOut();
	}
};

/// All hits, the closest one or all hits with a wish to stop
template <class C> struct Collectors
{
	C &					Get(In &i)
	{
		switch (i.Int(0, 2))
		{
		case 0:		return mAll;
		case 1:		return mOne;
		default:	return mStop;
		}
	}

	const Array<typename C::ResultType> &Hits()
	{
		if (mOne.HadHit())
			mAll.mHits.push_back(mOne.mHit);
		for (const typename C::ResultType &h : mStop.mHits)
			mAll.mHits.push_back(h);
		return mAll.mHits;
	}

	AllHitCollisionCollector<C> mAll;
	ClosestHitCollisionCollector<C> mOne;
	Stop<C>				mStop;
};

void sWrite(Out &o, const TransformedShape &inShape)
{
	o(uint32(inShape.mShape->GetSubType()), inShape.mShapePositionCOM, inShape.mShapeRotation, inShape.GetShapeScale(), inShape.mSubShapeIDCreator.GetID().GetValue());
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

void sQueries(In &i, Out &o)
{
	Ref<MutableCompoundShape> compound = sEdited(i, o, false);
	RefConst<Shape> shape = compound.GetPtr();
	MassProperties mass = shape->GetMassProperties();
	Vec3 any_scale = i.V3(-2, 2);
	o(mass.mMass, mass.mInertia, shape->GetVolume(), shape->IsValidScale(any_scale), shape->MakeScaleValid(any_scale));

	uint indices[64];
	Vec3 center = i.V3(-3, 3), extent = i.V3(0, 4);
	int max_indices = i.Int(1, 16);
	auto write = [&](int inCount) {
		// C++ does not stop at the end of the buffer
		int count = min(inCount, max_indices);
		o(count);
		for (int n = 0; n < count; ++n)
			o(uint32(indices[n])); };
	write(compound->GetIntersectingSubShapes(AABox(center - extent, center + extent), indices, max_indices));
	Mat44 orientation = i.Transform(3);
	write(compound->GetIntersectingSubShapes(OrientedBox(orientation, extent), indices, max_indices));

	Vec3 scale = sScale(i, *shape);
	Mat44 transform = i.Transform(5);
	AllHitCollisionCollector<TransformedShapeCollector> leaves;
	AABox world_box(transform.GetTranslation() + center - extent, transform.GetTranslation() + center + extent);
	shape->CollectTransformedShapes(world_box, transform.GetTranslation(), transform.GetQuaternion(), scale, sID(i), leaves, Filter(o));
	o(uint32(leaves.mHits.size()));
	for (const TransformedShape &ts : leaves.mHits)
		sWrite(o, ts);

	AllHitCollisionCollector<TransformedShapeCollector> all_leaves;
	shape->CollectTransformedShapes(AABox::sBiggest(), Vec3::sZero(), Quat::sIdentity(), Vec3::sOne(), SubShapeIDCreator(), all_leaves, { });
	for (int n = 0; n < 2 && !all_leaves.mHits.empty(); ++n)
	{
		SubShapeID id = all_leaves.mHits[i.Bits() % all_leaves.mHits.size()].mSubShapeIDCreator.GetID(), remainder;
		uint32 index = compound->GetSubShapeIndexFromID(id, remainder);
		o(index, remainder.GetValue(), compound->GetCompoundUserData(index), compound->GetSubShapeIDFromIndex(int(index), SubShapeIDCreator().PushID(5, 3)).GetID().GetValue());
		const Shape *leaf = shape->GetLeafShape(id, remainder);
		o(uint32(leaf->GetSubType()), remainder.GetValue(), shape->GetSubShapeUserData(id));
		o(shape->GetSurfaceNormal(id, i.V3(-2, 2)));
		Shape::SupportingFace face;
		shape->GetSupportingFace(id, i.V3(-1, 1), scale, transform, face);
		sWrite(o, face);
		sWrite(o, shape->GetSubShapeTransformedShape(id, transform.GetTranslation(), transform.GetQuaternion(), scale, remainder));
	}

	for (int n = 0; n < 3; ++n)
	{
		Vec3 origin = i.V3(-6, 6);
		RayCast ray { origin, i.V3(-6, 6) - 1.5f * origin };
		SubShapeIDCreator id = sID(i);
		RayCastResult hit;
		hit.mFraction = i.Range(0.2f, 1);
		bool is_hit = shape->CastRay(ray, id, hit);
		o(is_hit, hit.mFraction, hit.mSubShapeID2.GetValue());

		RayCastSettings settings;
		settings.mTreatConvexAsSolid = i.Int(0, 1) != 0;
		Collectors<CastRayCollector> rays;
		CastRayCollector &ray_collector = rays.Get(i);
		if (i.Int(0, 3) == 0)
			ray_collector.ResetEarlyOutFraction(0.0f);
		shape->CastRay(ray, settings, id, ray_collector, Filter(o));
		o(uint32(rays.Hits().size()));
		for (const RayCastResult &h : rays.mAll.mHits)
			o(h.mFraction, h.mSubShapeID2.GetValue());

		Collectors<CollidePointCollector> points;
		CollidePointCollector &point_collector = points.Get(i);
		shape->CollidePoint(i.V3(-2, 2), id, point_collector, Filter(o));
		o(uint32(points.Hits().size()));
		for (const CollidePointResult &h : points.mAll.mHits)
			o(h.mSubShapeID2.GetValue());
	}

	// Both orders, against a shape or another mutable compound
	for (int order = 0; order < 2; ++order)
	{
		RefConst<Shape> other = sShape(i, 1);
		const Shape *shape1 = order == 0? shape.GetPtr() : other.GetPtr();
		const Shape *shape2 = order == 0? other.GetPtr() : shape.GetPtr();
		Vec3 scale1 = sScale(i, *shape1), scale2 = sScale(i, *shape2);
		Mat44 transform1 = i.Transform(2), transform2 = i.Transform(2);
		CollideShapeSettings settings;
		settings.mCollectFacesMode = i.Int(0, 2) == 0? ECollectFacesMode::NoFaces : ECollectFacesMode::CollectFaces;
		settings.mMaxSeparationDistance = i.Range(0, 2);
		SubShapeIDCreator id1 = sID(i), id2 = sID(i);
		Collectors<CollideShapeCollector> collisions;
		CollisionDispatch::sCollideShapeVsShape(shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, collisions.Get(i), Filter(o));
		o(uint32(collisions.Hits().size()));
		for (const CollideShapeResult &hit : collisions.mAll.mHits)
			sWrite(o, hit);

		Mat44 start = i.Transform(4);
		Vec3 direction = i.V3(-2, 2) - 1.5f * start.GetTranslation();
		ShapeCastSettings cast_settings;
		cast_settings.mBackFaceModeConvex = i.Int(0, 1) == 0? EBackFaceMode::IgnoreBackFaces : EBackFaceMode::CollideWithBackFaces;
		cast_settings.mReturnDeepestPoint = i.Int(0, 1) != 0;
		cast_settings.mExtraConvexRadius = 0.1f * float(i.Int(0, 1));
		Collectors<CastShapeCollector> casts;
		ShapeCast cast(shape1, scale1, start, direction);
		CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, cast_settings, shape2, scale2, Filter(o), transform2, id1, id2, casts.Get(i));
		o(uint32(casts.Hits().size()));
		for (const ShapeCastResult &hit : casts.mAll.mHits)
		{
			sWrite(o, static_cast<const CollideShapeResult &>(hit));
			o(hit.mFraction, hit.mIsBackFaceHit);
		}
	}
}

void sEdits(In &i, Out &o)
{
	sEdited(i, o, true);
}
}

static Register sMutableCompound("phys.mutable_compound", {
	{ "edits", sEdits },
	{ "queries", sQueries },
});
