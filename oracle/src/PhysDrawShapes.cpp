// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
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
#include <Jolt/Renderer/DebugRendererRecorder.h>
#include <sstream>

namespace { // Other files have types and functions with these names

/// The minimum and maximum of NEON order -0 before 0, those of SSE do not
void sNoNegativeZero(AABox &ioBox)
{
	ioBox.mMin += Vec3::sZero();
	ioBox.mMax += Vec3::sZero();
}

/// A recorder, and beside its bytes what it does not record: the bounds and the LOD scale of a geometry
class Logger : public DebugRenderer
{
public:
	Logger()												{ Initialize(); Take(); mExtra.clear(); }

	virtual void	DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) override { mRecorder.DrawLine(inFrom, inTo, inColor); }
	virtual void	DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow) override { mRecorder.DrawTriangle(inV1, inV2, inV3, inColor, inCastShadow); }
	virtual Batch	CreateTriangleBatch(const Triangle *inTriangles, int inTriangleCount) override { return Base().CreateTriangleBatch(inTriangles, inTriangleCount); }
	virtual Batch	CreateTriangleBatch(const Vertex *inVertices, int inVertexCount, const uint32 *inIndices, int inIndexCount) override { return Base().CreateTriangleBatch(inVertices, inVertexCount, inIndices, inIndexCount); }
	virtual void	DrawText3D(RVec3Arg inPosition, const string_view &inString, ColorArg inColor, float inHeight) override { mRecorder.DrawText3D(inPosition, inString, inColor, inHeight); }

	virtual void	DrawGeometry(RMat44Arg inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode) override
	{
		sNoNegativeZero(const_cast<Geometry *>(inGeometry.GetPtr())->mBounds);
		AABox world = inWorldSpaceBounds;
		sNoNegativeZero(world);
		sPush(mExtra, world.mMin);
		sPush(mExtra, world.mMax);
		sPush(mExtra, inLODScaleSq);
		mRecorder.DrawGeometry(inModelMatrix, inWorldSpaceBounds, inLODScaleSq, inModelColor, inGeometry, inCullMode, inCastShadow, inDrawMode);
	}

	std::string		Take()									{ std::string bytes = mData.str(); mData.str({}); return bytes; }

	/// The end of a frame and what was drawn since the last call
	void			Result(Out &o)
	{
		mRecorder.EndFrame();
		std::string bytes = Take();
		o(uint32(bytes.size()), uint64(HashBytes(bytes.data(), uint(bytes.size()))), uint64(HashBytes(mExtra.data(), uint(4 * mExtra.size()))));
		mExtra.clear();
	}

private:
	DebugRenderer &	Base()									{ return mRecorder; }

	std::ostringstream		mData;
	StreamOutWrapper		mStream { mData };
	DebugRendererRecorder	mRecorder { mStream };
	Words					mExtra;
};

Ref<PhysicsMaterial> sMaterial(In &i)
{
	return new PhysicsMaterialSimple("Material", Color(i.Bits()));
}

Ref<Shape> sMesh(In &i)
{
	int size = i.Int(2, 5);
	VertexList vertices;
	for (int z = 0; z < size; ++z)
		for (int x = 0; x < size; ++x)
			vertices.push_back(Float3(float(x), i.Range(-0.5f, 0.5f), float(z)));
	PhysicsMaterialList materials;
	if (i.Int(0, 2) != 0)
	{
		materials.push_back(sMaterial(i));
		materials.push_back(sMaterial(i));
	}
	IndexedTriangleList triangles;
	for (int z = 0; z < size - 1; ++z)
		for (int x = 0; x < size - 1; ++x)
		{
			uint32 v = z * size + x;
			int m1 = materials.empty()? 0 : i.Int(0, 1);
			triangles.push_back(IndexedTriangle(v, v + size, v + 1, m1));
			int m2 = materials.empty()? 0 : i.Int(0, 1);
			triangles.push_back(IndexedTriangle(v + 1, v + size, v + size + 1, m2));
		}
	return MeshShapeSettings(vertices, triangles, materials).Create().Get();
}

/// Sometimes a field with more than one batch of triangles
Ref<Shape> sHeightField(In &i)
{
	bool big = i.Int(0, 15) == 0;
	int block = i.Int(2, 4);
	int n = big? 66 : block * i.Int(2, 3);
	Array<float> samples;
	for (int y = 0; y < n; ++y)
		for (int x = 0; x < n; ++x)
			if (big)
				samples.push_back((x * 5 + y * 3) % 17 == 0? HeightFieldShapeConstants::cNoCollisionValue : float((x * 7 + y * 13) % 11) * 0.1f);
			else if (i.Int(0, 7) == 0)
				samples.push_back(HeightFieldShapeConstants::cNoCollisionValue);
			else
				samples.push_back(i.Range(-1, 1));
	PhysicsMaterialList materials;
	Array<uint8> indices;
	if (i.Int(0, 2) != 0)
	{
		materials.push_back(sMaterial(i));
		materials.push_back(sMaterial(i));
		for (int y = 0; y < n - 1; ++y)
			for (int x = 0; x < n - 1; ++x)
				indices.push_back(uint8(big? (x + y) % 2 : i.Int(0, 1)));
	}
	HeightFieldShapeSettings settings(samples.data(), Vec3(-1, 0, -1), Vec3(0.5f, 1, 0.5f), uint32(n), indices.data(), materials);
	settings.mBlockSize = uint32(big? 2 : block);
	return settings.Create().Get();
}

Ref<Shape> sLeaf(In &i)
{
	switch (i.Int(0, 11))
	{
	case 0:		{ float r = i.Range(0.5f, 2); return new SphereShape(r, sMaterial(i)); }
	case 1:		{ Vec3 e = i.V3(0.5f, 2); return new BoxShape(e, 0.05f, sMaterial(i)); }
	case 2:		{ float h = i.Range(0.5f, 2), r = i.Range(0.2f, 1); return new CapsuleShape(h, r, sMaterial(i)); }
	case 3:		{ float h = i.Range(1, 2), t = i.Range(0.3f, 0.6f), b = i.Range(0.7f, 1); return TaperedCapsuleShapeSettings(h, t, b, sMaterial(i)).Create().Get(); }
	case 4:		{ float h = i.Range(0.5f, 2), r = i.Range(0.5f, 2); return new CylinderShape(h, r, 0.05f, sMaterial(i)); }
	case 5:		{ float h = i.Range(0.5f, 2), t = i.Range(0.3f, 1), b = i.Range(0.3f, 1); return TaperedCylinderShapeSettings(h, t, b, 0.05f, sMaterial(i)).Create().Get(); }
	case 6:
		{
			Vec3 v1 = i.V3(-2, 2), v2 = i.V3(-2, 2), v3 = i.V3(-2, 2);
			float r = i.Int(0, 1) == 0? 0.0f : 0.05f;
			return new TriangleShape(v1, v2, v3, r, sMaterial(i));
		}
	case 7:
		{
			Array<Vec3> points;
			for (int n = i.Int(4, 12); n > 0; --n)
				points.push_back(i.V3(-2, 2));
			float r = i.Int(0, 1) == 0? 0.0f : i.Range(0.01f, 0.1f);
			return ConvexHullShapeSettings(points.data(), int(points.size()), r, sMaterial(i)).Create().Get();
		}
	case 8:		return sMesh(i);
	case 9:		return sHeightField(i);
	case 10:
		{
			Vec3 normal = i.Dir();
			float constant = i.Range(-1, 1);
			Ref<PhysicsMaterial> material = sMaterial(i);
			return new PlaneShape(Plane(normal, constant), material, i.Range(1, 5));
		}
	default:	return new EmptyShape(i.V3(-2, 2));
	}
}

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

Ref<Shape> sShape(In &i, int inDepth)
{
	if (inDepth == 0)
		return sLeaf(i);
	int type = i.Int(0, 4);
	if (type < 3)
	{
		Ref<Shape> inner = sShape(i, inDepth - 1);
		if (type == 0)
		{
			Vec3 scale = sScale(i, *inner);
			return new ScaledShape(inner, scale);
		}
		Vec3 position = i.V3(-2, 2);
		if (type == 1)
		{
			Quat rotation = i.Rot();
			return new RotatedTranslatedShape(position, rotation, inner);
		}
		return new OffsetCenterOfMassShape(inner, position);
	}
	StaticCompoundShapeSettings fixed;
	MutableCompoundShapeSettings changing;
	CompoundShapeSettings &settings = type == 3? static_cast<CompoundShapeSettings &>(fixed) : changing;
	for (int n = 2; n > 0; --n)
	{
		Ref<Shape> child = sShape(i, inDepth - 1);
		Vec3 position = i.V3(-3, 3);
		Quat rotation = i.Rot();
		settings.AddShape(position, rotation, child);
	}
	return settings.Create().Get();
}

Ref<Shape> sShape(In &i)
{
	return sShape(i, i.Int(0, 2));
}

RMat44 sMatrix(In &i)
{
	Quat q = i.Rot();
	double x = i.RangeD(-10, 10), y = i.RangeD(-10, 10), z = i.RangeD(-10, 10);
	return RMat44::sRotationTranslation(q, RVec3(Real(x), Real(y), Real(z)));
}

void sSwitches(uint32 inBits)
{
	ConvexHullShape::sDrawFaceOutlines = (inBits & 1) != 0;
	MeshShape::sDrawTriangleGroups = (inBits & 2) != 0;
	MeshShape::sDrawTriangleOutlines = (inBits & 4) != 0;
	HeightFieldShape::sDrawTriangleOutlines = (inBits & 8) != 0;
}

void sDrawOnce(In &i, const Shape &inShape, RMat44Arg inMatrix, Vec3Arg inScale, Logger &ioRenderer)
{
	uint32 switches = uint32(i.Int(0, 15));
	Color color(i.Bits());
	bool materials = i.Int(0, 1) != 0, wireframe = i.Int(0, 1) != 0;
	sSwitches(switches);
	inShape.Draw(&ioRenderer, inMatrix, inScale, color, materials, wireframe);
	sSwitches(0);
}

/// Three draws of one shape with a renderer, so that what a shape keeps is used and made again
void sDraw(In &i, Out &o)
{
	Ref<Shape> shape = sShape(i);
	Vec3 scale = sScale(i, *shape);
	RMat44 matrix = sMatrix(i);
	Logger renderer;
	for (int n = 0; n < 3; ++n)
		sDrawOnce(i, *shape, matrix, scale, renderer);
	renderer.Result(o);

	// New heights are drawn
	if (shape->GetSubType() == EShapeSubType::HeightField)
	{
		HeightFieldShape &field = static_cast<HeightFieldShape &>(*shape);
		uint block = field.GetBlockSize();
		Array<float> heights;
		for (uint n = 0; n < block * block; ++n)
			heights.push_back(i.Range(-0.2f, 0.2f));
		TempAllocatorMalloc allocator;
		field.SetHeights(0, 0, block, block, heights.data(), block, allocator);
		sDrawOnce(i, *shape, matrix, scale, renderer);
		renderer.Result(o);
	}
}

/// The shapes that handle a mirrored scale themselves
void sMirrored(In &i, Out &o)
{
	Ref<Shape> shape;
	if (i.Int(0, 1) == 0)
	{
		float h = i.Range(0.5f, 2), r = i.Range(0.2f, 1);
		shape = new CapsuleShape(h, r);
	}
	else
	{
		float h = i.Range(1, 2), t = i.Range(0.3f, 0.6f), b = i.Range(0.7f, 1);
		shape = TaperedCapsuleShapeSettings(h, t, b).Create().Get();
	}
	// Only the scale is recorded, after one word
	In raw(i.Bits());
	float s = raw.Range(0.5f, 2);
	float x = raw.Int(0, 1) == 0? -s : s, y = raw.Int(0, 1) == 0? -s : s, z = raw.Int(0, 1) == 0? -s : s;
	Vec3 scale(x, y, z);
	sPush(i.mWords, scale);
	RMat44 matrix = sMatrix(i);
	Logger renderer;
	sDrawOnce(i, *shape, matrix, scale, renderer);
	renderer.Result(o);
}

void sSupport(In &i, Out &o)
{
	Ref<Shape> shape = sShape(i);
	Vec3 scale = sScale(i, *shape);
	RMat44 matrix = sMatrix(i);
	Color color(i.Bits());
	bool direction = i.Int(0, 3) == 0;
	Logger renderer;
	shape->DrawGetSupportFunction(&renderer, matrix, scale, color, direction);
	renderer.Result(o);
	shape->DrawGetSupportingFace(&renderer, matrix, scale);
	renderer.Result(o);
}

void sShrunk(In &i, Out &o)
{
	Array<Vec3> points;
	for (int n = i.Int(4, 12); n > 0; --n)
		points.push_back(i.V3(-2, 2));
	float radius = i.Int(0, 3) == 0? 0.0f : i.Range(0.01f, 0.2f);
	Ref<Shape> shape = ConvexHullShapeSettings(points.data(), int(points.size()), radius).Create().Get();
	Vec3 scale = sScale(i, *shape);
	RMat44 matrix = sMatrix(i);
	Logger renderer;
	static_cast<const ConvexHullShape &>(*shape).DrawShrunkShape(&renderer, matrix, scale);
	renderer.Result(o);
}

Register sRegister("phys.draw_shapes", {
	{ "draw", sDraw },
	{ "mirrored", sMirrored },
	{ "support", sSupport },
	{ "shrunk", sShrunk },
});

} // namespace
