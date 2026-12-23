// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The library is built without the debug renderer, so its source is compiled here. Only DebugRenderer.cpp is affected
// by this definition.
#define JPH_DEBUG_RENDERER
#include "Oracle.h"
#include <Jolt/Core/RTTI.h>
#include <Jolt/Geometry/OrientedBox.h>
#include <Jolt/Renderer/DebugRenderer.cpp>

namespace {

/// The data of a batch is only its number
struct NumberedBatch : public RefTargetVirtual
{
	explicit		NumberedBatch(uint32 inNumber)			: mNumber(inNumber) { }
	virtual void	AddRef() override						{ ++mRefCount; }
	virtual void	Release() override						{ if (--mRefCount == 0) delete this; }

	uint32			mNumber;
	atomic<uint32>	mRefCount = 0;
};

/// Writes every call into a list of words
class Recorder : public DebugRenderer
{
public:
	Recorder()												{ Initialize(); }

	virtual void	DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) override
	{
		Call(1); sPush(mLog, inFrom); sPush(mLog, inTo); sPush(mLog, inColor.mU32);
	}

	virtual void	DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow) override
	{
		Call(2); sPush(mLog, inV1); sPush(mLog, inV2); sPush(mLog, inV3); sPush(mLog, inColor.mU32); sPush(mLog, int(inCastShadow));
	}

	static void		sVertex(Words &ioWords, const Vertex &inV)
	{
		for (float f : { inV.mPosition.x, inV.mPosition.y, inV.mPosition.z, inV.mNormal.x, inV.mNormal.y, inV.mNormal.z, inV.mUV.x, inV.mUV.y })
			sPush(ioWords, f);
		sPush(ioWords, inV.mColor.mU32);
	}

	Batch			Number(uint32 inKind, uint32 inNumVertices, uint32 inNumIndices, const Words &inData)
	{
		Call(inKind); sPush(mLog, inNumVertices); sPush(mLog, inNumIndices);
		sPush(mLog, uint64(HashBytes(inData.data(), uint(4 * inData.size()))));
		return new NumberedBatch(++mNumBatches);
	}

	virtual Batch	CreateTriangleBatch(const Triangle *inTriangles, int inTriangleCount) override
	{
		Words data;
		for (int i = 0; i < inTriangleCount; ++i)
			for (const Vertex &v : inTriangles[i].mV)
				sVertex(data, v);
		return Number(3, inTriangleCount, 0, data);
	}

	virtual Batch	CreateTriangleBatch(const Vertex *inVertices, int inVertexCount, const uint32 *inIndices, int inIndexCount) override
	{
		Words data;
		for (int i = 0; i < inVertexCount; ++i)
			sVertex(data, inVertices[i]);
		data.insert(data.end(), inIndices, inIndices + inIndexCount);
		return Number(4, inVertexCount, inIndexCount, data);
	}

	/// Without the sign of zeros: the minimum and maximum of NEON order -0 before 0, those of SSE do not
	void			Box(const AABox &inBox)
	{
		for (Vec3 v : { inBox.mMin, inBox.mMax })
			for (int i = 0; i < 3; ++i)
				sPush(mLog, v[i] + 0.0f);
	}

	void			LODs(const GeometryRef &inGeometry)
	{
		Box(inGeometry->mBounds);
		sPush(mLog, uint32(inGeometry->mLODs.size()));
		for (const LOD &lod : inGeometry->mLODs)
		{
			sPush(mLog, static_cast<const NumberedBatch *>(lod.mTriangleBatch.GetPtr())->mNumber);
			sPush(mLog, lod.mDistance);
		}
	}

	virtual void	DrawGeometry(RMat44Arg inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode) override
	{
		Call(5); sPush(mLog, inModelMatrix); Box(inWorldSpaceBounds); sPush(mLog, inLODScaleSq); sPush(mLog, inModelColor.mU32); LODs(inGeometry);
		sPush(mLog, int(inCullMode)); sPush(mLog, int(inCastShadow)); sPush(mLog, int(inDrawMode));
	}

	virtual void	DrawText3D(RVec3Arg, const string_view &, ColorArg, float) override { }

	/// Forget the calls of the constructor
	void			Clear()									{ mLog.clear(); mNumCalls = 0; }

	void			Result(Out &o)							{ o(mNumCalls, uint64(HashBytes(mLog.data(), uint(4 * mLog.size())))); }

	Words			mLog;

private:
	void			Call(uint32 inKind)						{ ++mNumCalls; sPush(mLog, inKind); }

	uint32			mNumCalls = 0;
	uint32			mNumBatches = 0;
};

/// A renderer whose log starts after its constructor
struct Fresh : public Recorder
{
	Fresh()													{ Clear(); }
};

RVec3 sPoint(In &i)
{
	double x = i.RangeD(-100, 100), y = i.RangeD(-100, 100), z = i.RangeD(-100, 100);
	return RVec3(Real(x), Real(y), Real(z));
}

/// A rotation, a scale and a translation
RMat44 sMatrix(In &i)
{
	Quat q = i.Rot();
	Vec3 scale = i.V3(-3, 3);
	return RMat44::sRotationTranslation(q, sPoint(i)).PreScaled(scale);
}

Color sColor(In &i)
{
	return Color(i.Bits());
}

Vec3 sVec(In &i)
{
	return i.V3(-10, 10);
}

AABox sBox(In &i)
{
	Vec3 a = sVec(i), b = sVec(i);
	if (i.Int(0, 3) == 0) // A box without thickness
		b.SetY(a.GetY());
	return AABox(Vec3::sMin(a, b), Vec3::sMax(a, b));
}

float sSize(In &i)
{
	int special = i.Int(0, 7);
	float value = i.Range(0, 5);
	return special == 0? 0.0f : (special == 1? -0.0f : (special == 2? -value : value));
}

DebugRenderer::ECastShadow sShadow(In &i)					{ return DebugRenderer::ECastShadow(i.Int(0, 1)); }
DebugRenderer::EDrawMode sMode(In &i)						{ return DebugRenderer::EDrawMode(i.Int(0, 1)); }

/// An angle out of a small set, so that the caches are hit
float sAngle(In &i)
{
	static const float cAngles[] = { 0.0f, -0.0f, 0.5f, 1.0f, 0.5f * JPH_PI, JPH_PI };
	int choice = i.Int(0, 8);
	float other = i.Range(0, JPH_PI);
	return choice < 6? cAngles[choice] : other;
}

void sInitialize(In &, Out &o)
{
	Recorder r;
	r.Result(o);
}

void sWireBox(In &i, Out &o)
{
	Fresh r;
	AABox box = sBox(i);
	r.DrawWireBox(box, sColor(i));
	RMat44 m = sMatrix(i);
	r.DrawWireBox(m, box, sColor(i));
	Quat q = i.Rot();
	Vec3 t = sVec(i);
	r.DrawWireBox(OrientedBox(Mat44::sRotationTranslation(q, t), box.GetExtent()), sColor(i));
	r.Result(o);
}

void sLines(In &i, Out &o)
{
	Fresh r;
	RVec3 a = sPoint(i), b = sPoint(i), c = sPoint(i);
	Color color = sColor(i);
	float size = sSize(i);
	r.DrawMarker(a, color, size);
	r.DrawArrow(a, b, color, size);
	r.DrawArrow(a, a, color, size);
	r.DrawWireTriangle(a, b, c, color);
	RMat44 m = sMatrix(i);
	r.DrawCoordinateSystem(m, size);
	Vec3 normal = i.Int(0, 4) == 0? Vec3(0, 1, 0) : i.Dir();
	r.DrawPlane(b, normal, color, size);
	Array<Vec3> polygon;
	for (int n = i.Int(0, 5); n > 0; --n)
		polygon.push_back(sVec(i));
	r.DrawWirePolygon(m, polygon, color, size);
	r.Result(o);
}

void sWireSphere(In &i, Out &o)
{
	Fresh r;
	RVec3 center = sPoint(i);
	float radius = sSize(i);
	Color color = sColor(i);
	int level = i.Int(0, 3);
	r.DrawWireSphere(center, radius, color, level);
	RMat44 matrix = sMatrix(i);
	level = i.Int(0, 2);
	r.DrawWireUnitSphere(matrix, color, level);
	r.Result(o);
}

void sShapes(In &i, Out &o)
{
	Fresh r;
	AABox box = sBox(i);
	RMat44 m = sMatrix(i);
	Color color = sColor(i);
	DebugRenderer::ECastShadow shadow = sShadow(i);
	DebugRenderer::EDrawMode mode = sMode(i);
	r.DrawBox(box, color, shadow, mode);
	r.DrawBox(m, box, color, shadow, mode);
	RVec3 center = sPoint(i);
	float radius = sSize(i), half_height = sSize(i);
	r.DrawSphere(center, radius, color, shadow, mode);
	r.DrawUnitSphere(m, color, shadow, mode);
	r.DrawCapsule(m, half_height, radius, color, shadow, mode);
	r.DrawCylinder(m, half_height, radius, color, shadow, mode);
	r.Result(o);
}

void sOpenCone(In &i, Out &o)
{
	Fresh r;
	RVec3 top = sPoint(i);
	Vec3 axis = i.Dir();
	float half_angle = i.Int(0, 4) == 0? 0.0f : i.Range(-1.5f, 1.5f);
	float length = sSize(i);
	// The order of the random numbers of one argument list is not fixed in C++
	Color color = sColor(i);
	DebugRenderer::ECastShadow shadow = sShadow(i);
	DebugRenderer::EDrawMode mode = sMode(i);
	r.DrawOpenCone(top, axis, axis.GetNormalizedPerpendicular(), half_angle, length, color, shadow, mode);
	r.Result(o);
}

/// Draws with cached geometry and ends frames in a random order
void sCaches(In &i, Out &o)
{
	Fresh r;
	for (int step = 0; step < 24; ++step)
	{
		int kind = i.Int(0, 4);
		RMat44 m = sMatrix(i);
		Color color = sColor(i);
		float edge = i.Range(0.1f, 3.0f);
		DebugRenderer::ECastShadow shadow = sShadow(i);
		DebugRenderer::EDrawMode mode = sMode(i);
		switch (kind)
		{
		case 0:
		{
			float y = sAngle(i), z = sAngle(i);
			r.DrawSwingConeLimits(m, y, z, edge, color, shadow, mode);
			break;
		}
		case 1:
		{
			float a = sAngle(i), b = sAngle(i), c = sAngle(i), d = sAngle(i);
			r.DrawSwingPyramidLimits(m, b < a? b : a, b < a? a : b, d < c? d : c, d < c? c : d, edge, color, shadow, mode);
			break;
		}
		case 2:
		{
			Vec3 axis = i.Dir();
			Vec3 normal = axis.GetNormalizedPerpendicular();
			float min = sAngle(i), delta = sAngle(i);
			if (i.Int(0, 2) == 0)
				delta = -delta;
			if (i.Int(0, 3) == 0)
				delta = 6.0f * delta; // More than a full circle
			RVec3 center = sPoint(i);
			r.DrawPie(center, edge, normal, axis, min, min + delta, color, shadow, mode);
			break;
		}
		case 3:
		{
			static const float cValues[] = { 0.0f, -0.0f, 0.5f, 1.0f, -1.0f, NAN };
			float top = cValues[i.Int(0, 5)], bottom = cValues[i.Int(0, 2)], top_radius = cValues[i.Int(0, 3)], bottom_radius = cValues[i.Int(0, 3)];
			r.DrawTaperedCylinder(m, top, bottom, top_radius, bottom_radius, color, shadow, mode);
			break;
		}
		default:
			r.NextFrame();
			break;
		}
		r.Result(o); // After each step, so that a difference names the step
	}
}

/// Draws two geometries of each cached kind over many frames, so that they are used again, kept and dropped
void sFrames(In &i, Out &o)
{
	Fresh r;
	RMat44 m = sMatrix(i);
	Vec3 axis = i.Dir();
	Vec3 normal = axis.GetNormalizedPerpendicular();
	RVec3 center = sPoint(i);
	for (int step = 0; step < 32; ++step)
	{
		int kind = i.Int(0, 5), key = i.Int(0, 1);
		float a = key == 0? 0.5f : 1.0f;
		switch (kind)
		{
		case 0:		r.DrawSwingConeLimits(m, a, 0.5f, 1.0f, Color::sRed); break;
		case 1:		r.DrawSwingPyramidLimits(m, -a, a, -0.5f, 0.5f, 1.0f, Color::sRed); break;
		case 2:		r.DrawPie(center, 1.0f, normal, axis, 0.0f, a, Color::sRed); break;
		case 3:		r.DrawTaperedCylinder(m, a, -1.0f, 0.5f, 1.0f, Color::sRed); break;
		default:	r.NextFrame(); break;
		}
		r.Result(o);
	}
}

void sGeometry(In &i, Out &o)
{
	Fresh r;
	Vec3 scale = i.V3(0.1f, 3.0f), offset = sVec(i);
	// The last term is largest between the axes, so that each level has other bounds
	auto support = [scale, offset](Vec3Arg d) { return offset + scale * d + 4.0f * Vec3(d.GetY() * d.GetZ(), d.GetZ() * d.GetX(), d.GetX() * d.GetY()); };
	int level = i.Int(0, 3);
	AABox bounds;
	DebugRenderer::Batch batch = r.CreateTriangleBatchForConvex(support, level, &bounds);
	r.Box(bounds);
	DebugRenderer::GeometryRef geometry = r.CreateTriangleGeometryForConvex(support);
	RMat44 m = sMatrix(i);
	Color color = sColor(i);
	DebugRenderer::ECullMode cull = DebugRenderer::ECullMode(i.Int(0, 2));
	DebugRenderer::ECastShadow shadow = sShadow(i);
	DebugRenderer::EDrawMode mode = sMode(i);
	r.DebugRenderer::DrawGeometry(m, color, geometry, cull, shadow, mode);
	Vec3 camera = i.V3(-100, 100);
	AABox world = sBox(i);
	float scale_sq = i.Range(0, 100);
	sPush(r.mLog, geometry->GetLOD(camera, world, scale_sq).mDistance);
	// Cameras exactly at the distances of the levels
	for (float d : { 5.0f, 10.0f, 40.0f, 41.0f })
		sPush(r.mLog, geometry->GetLOD(Vec3(d, 0, 0), AABox(Vec3::sZero(), Vec3::sZero()), 1.0f).mDistance);
	r.Result(o);
}

void sBatches(In &i, Out &o)
{
	Fresh r;
	Array<Float3> positions;
	for (int n = i.Int(3, 8); n > 0; --n)
		sVec(i).StoreFloat3(&positions.emplace_back());
	Array<IndexedTriangleNoMaterial> triangles;
	for (int n = i.Int(1, 8); n > 0; --n)
	{
		int last = int(positions.size()) - 1;
		uint32 a = i.Int(0, last), b = i.Int(0, last), c = i.Int(0, last);
		triangles.push_back(IndexedTriangleNoMaterial(a, b, c));
	}
	r.DebugRenderer::CreateTriangleBatch(positions.data(), int(positions.size()), triangles.data(), int(triangles.size()));

	Vec3 v1 = sVec(i), v2 = sVec(i), v3 = i.Int(0, 3) == 0? v1 : sVec(i);
	Color color = sColor(i);
	Vec3 origin = sVec(i), direction = i.Dir();
	DebugRenderer::Triangle t[] = { DebugRenderer::Triangle(v1, v2, v3, color), DebugRenderer::Triangle(v1, v2, v3, color, origin, direction) };
	r.CreateTriangleBatch(t, 2);
	r.Result(o);
}

Register sRegister("debug.renderer", {
	{ "initialize", sInitialize },
	{ "wire_box", sWireBox },
	{ "lines", sLines },
	{ "wire_sphere", sWireSphere },
	{ "shapes", sShapes },
	{ "open_cone", sOpenCone },
	{ "caches", sCaches },
	{ "frames", sFrames },
	{ "geometry", sGeometry },
	{ "batches", sBatches },
});

} // namespace
