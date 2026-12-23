// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The library is built without the debug renderer, so its sources are compiled here. DebugRenderer.cpp is compiled by
// the file of that name.
#define JPH_DEBUG_RENDERER
#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Renderer/DebugRendererPlayback.cpp>
#include <Jolt/Renderer/DebugRendererRecorder.cpp>
#include <Jolt/Renderer/DebugRendererSimple.cpp>
#include <sstream>

namespace {

/// A recorder into memory
struct Recording
{
	std::string				Take()								{ std::string bytes = mData.str(); mData.str({}); return bytes; }

	std::ostringstream		mData;
	StreamOutWrapper		mStream { mData };
	DebugRendererRecorder	mRenderer { mStream };
};

void sHash(Out &o, const std::string &inBytes)
{
	o(uint32(inBytes.size()), uint64(HashBytes(inBytes.data(), uint(inBytes.size()))));
}

/// Plays a file into a new recorder, without the predefined shapes of that one
void sPlayback(Out &o, const std::string &inBytes)
{
	Recording target;
	target.Take();

	DebugRendererPlayback playback(target.mRenderer);
	std::istringstream data(inBytes);
	StreamInWrapper stream(data);
	playback.Parse(stream);
	for (uint f = 0; f < playback.GetNumFrames(); ++f)
	{
		playback.DrawFrame(f);
		target.mRenderer.EndFrame();
	}
	sHash(o, target.Take());
}

Color sColor(In &i)
{
	return Color(i.Bits());
}

Vec3 sVec(In &i)
{
	return i.V3(-10, 10);
}

RVec3 sPoint(In &i)
{
	double x = i.RangeD(-100, 100), y = i.RangeD(-100, 100), z = i.RangeD(-100, 100);
	return RVec3(Real(x), Real(y), Real(z));
}

RMat44 sMatrix(In &i)
{
	Quat q = i.Rot();
	Vec3 scale = i.V3(-3, 3);
	return RMat44::sRotationTranslation(q, sPoint(i)).PreScaled(scale);
}

DebugRenderer::Vertex sVertex(In &i)
{
	DebugRenderer::Vertex v;
	sVec(i).StoreFloat3(&v.mPosition);
	sVec(i).StoreFloat3(&v.mNormal);
	v.mUV.x = i.Range(-1, 1);
	v.mUV.y = i.Range(-1, 1);
	v.mColor = sColor(i);
	return v;
}

DebugRenderer::Batch sTriangleBatch(In &i, DebugRenderer &inRenderer)
{
	DebugRenderer::Triangle triangles[2];
	int count = i.Int(1, 2);
	for (int t = 0; t < count; ++t)
		for (DebugRenderer::Vertex &v : triangles[t].mV)
			v = sVertex(i);
	return inRenderer.CreateTriangleBatch(triangles, count);
}

DebugRenderer::Batch sIndexedBatch(In &i, DebugRenderer &inRenderer)
{
	DebugRenderer::Vertex vertices[4];
	int num_vertices = i.Int(1, 4);
	for (int v = 0; v < num_vertices; ++v)
		vertices[v] = sVertex(i);
	uint32 indices[7];
	int num_indices = i.Int(1, 7);
	for (int n = 0; n < num_indices; ++n)
		indices[n] = i.Int(0, num_vertices - 1);
	return inRenderer.CreateTriangleBatch(vertices, num_vertices, indices, num_indices);
}

DebugRenderer::GeometryRef sGeometry(In &i, const Array<DebugRenderer::Batch> &inBatches)
{
	Vec3 a = sVec(i), b = sVec(i);
	DebugRenderer::GeometryRef geometry = new DebugRenderer::Geometry(AABox(Vec3::sMin(a, b), Vec3::sMax(a, b)));
	float distance = 0;
	for (int l = i.Int(1, 3); l > 0; --l)
	{
		int batch = i.Int(0, int(inBatches.size()) - 1);
		distance += i.Range(0, 100);
		geometry->mLODs.push_back({ inBatches[batch], distance });
	}
	return geometry;
}

void sDrawGeometry(In &i, DebugRenderer &inRenderer, const DebugRenderer::GeometryRef &inGeometry)
{
	RMat44 matrix = sMatrix(i);
	Color color = sColor(i);
	DebugRenderer::ECullMode cull = DebugRenderer::ECullMode(i.Int(0, 2));
	DebugRenderer::ECastShadow shadow = DebugRenderer::ECastShadow(i.Int(0, 1));
	DebugRenderer::EDrawMode mode = DebugRenderer::EDrawMode(i.Int(0, 1));
	inRenderer.DrawGeometry(matrix, color, inGeometry, cull, shadow, mode);
}

/// Random calls and frame ends
void sScenario(In &i, DebugRendererRecorder &inRecorder)
{
	DebugRenderer &r = inRecorder;
	Array<DebugRenderer::Batch> batches { sIndexedBatch(i, r) };
	Array<DebugRenderer::GeometryRef> geometries;
	for (int n = i.Int(1, 16); n > 0; --n)
		switch (i.Int(0, 7))
		{
		case 0:
			{
				RVec3 from = sPoint(i), to = sPoint(i);
				r.DrawLine(from, to, sColor(i));
				break;
			}
		case 1:
			{
				RVec3 v1 = sPoint(i), v2 = sPoint(i), v3 = sPoint(i);
				Color color = sColor(i);
				r.DrawTriangle(v1, v2, v3, color, DebugRenderer::ECastShadow(i.Int(0, 1)));
				break;
			}
		case 2:
			{
				RVec3 position = sPoint(i);
				String text;
				for (int c = i.Int(0, 8); c > 0; --c)
					text += char(i.Int(32, 126));
				Color color = sColor(i);
				r.DrawText3D(position, text, color, i.Range(0, 2));
				break;
			}
		case 3:
			batches.push_back(sTriangleBatch(i, r));
			break;
		case 4:
			batches.push_back(sIndexedBatch(i, r));
			break;
		case 5:
			geometries.push_back(sGeometry(i, batches));
			sDrawGeometry(i, r, geometries.back());
			break;
		case 6:
			if (!geometries.empty())
			{
				int g = i.Int(0, int(geometries.size()) - 1);
				sDrawGeometry(i, r, geometries[g]);
			}
			break;
		default:
			inRecorder.EndFrame();
			break;
		}
	inRecorder.EndFrame();
}

/// The bytes of the file and what C++ makes of them
void sFile(In &i, Out &o)
{
	Recording source;
	source.Take();
	sScenario(i, source.mRenderer);
	std::string bytes = source.Take();

	o(uint32(bytes.size()));
	for (size_t at = 0; at < bytes.size(); at += 4)
	{
		uint32 word = 0;
		memcpy(&word, bytes.data() + at, min<size_t>(4, bytes.size() - at));
		o(word);
	}
	sPlayback(o, bytes);
}

/// A file with the predefined shapes
void sShapes(In &i, Out &o)
{
	Recording source;
	DebugRenderer &r = source.mRenderer;
	for (int n = i.Int(1, 4); n > 0; --n)
	{
		RMat44 matrix = sMatrix(i);
		float a = i.Range(0.1f, 3), b = i.Range(0.1f, 3);
		Color color = sColor(i);
		DebugRenderer::ECastShadow shadow = DebugRenderer::ECastShadow(i.Int(0, 1));
		DebugRenderer::EDrawMode mode = DebugRenderer::EDrawMode(i.Int(0, 1));
		switch (i.Int(0, 3))
		{
		case 0:		r.DrawBox(AABox(Vec3::sReplicate(-a), Vec3::sReplicate(b)), color, shadow, mode); break;
		case 1:		r.DrawSphere(matrix.GetTranslation(), a, color, shadow, mode); break;
		case 2:		r.DrawCapsule(matrix, a, b, color, shadow, mode); break;
		default:	r.DrawCylinder(matrix, a, b, color, shadow, mode); break;
		}
	}
	source.mRenderer.EndFrame();
	std::string bytes = source.Take();
	sHash(o, bytes);
	sPlayback(o, bytes);
}

/// Logs what DebugRendererSimple draws
class Simple : public DebugRendererSimple
{
public:
	virtual void	DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) override
	{
		++mNumCalls;
		sPush(mLog, 1); sPush(mLog, inFrom); sPush(mLog, inTo); sPush(mLog, inColor.mU32);
	}

	virtual void	DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow) override
	{
		if (mLines)
			DebugRendererSimple::DrawTriangle(inV1, inV2, inV3, inColor, inCastShadow);
		else
		{
			++mNumCalls;
			sPush(mLog, 2); sPush(mLog, inV1); sPush(mLog, inV2); sPush(mLog, inV3); sPush(mLog, inColor.mU32); sPush(mLog, int(inCastShadow));
		}
	}

	virtual void	DrawText3D(RVec3Arg, const string_view &, ColorArg, float) override { }

	bool			mLines = false;
	Words			mLog;
	uint32			mNumCalls = 0;
};

void sSimple(In &i, Out &o)
{
	Simple simple;
	DebugRenderer &r = simple;
	simple.mLines = i.Int(0, 1) != 0;
	if (i.Int(0, 2) != 0)
		simple.SetCameraPos(sPoint(i));
	Array<DebugRenderer::Batch> batches { sIndexedBatch(i, r), sTriangleBatch(i, r), sIndexedBatch(i, r) };
	for (int n = i.Int(1, 3); n > 0; --n)
	{
		DebugRenderer::GeometryRef geometry = sGeometry(i, batches);
		sDrawGeometry(i, r, geometry);
	}
	o(simple.mNumCalls, uint64(HashBytes(simple.mLog.data(), uint(4 * simple.mLog.size()))));
}

Register sRegister("debug.jor", {
	{ "file", sFile },
	{ "shapes", sShapes },
	{ "simple", sSimple },
});

} // namespace
