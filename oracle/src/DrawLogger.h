// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// For the modules PhysDraw*.cpp

#pragma once

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Renderer/DebugRendererRecorder.h>
#include <sstream>

namespace { // Each file has its own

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
	/// A step of the simulation draws with `sInstance`
	Logger()												{ sInstance = this; Initialize(); Take(); mExtra.clear(); }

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

} // namespace
