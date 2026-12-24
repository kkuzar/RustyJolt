// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Renderer/DebugRendererRecorder.h>
#include <sstream>

/// A recorder, and beside its bytes what it does not record: the bounds and the LOD scale of a geometry, and the
/// texts. It is `DebugRenderer::sInstance` as long as it lives. `tests/golden/draw_logger.rs` is the same in Rust
class DrawLogger : public DebugRenderer
{
public:
	DrawLogger()											{ sInstance = this; Initialize(); Take(); mExtra.clear(); }

	virtual void	DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) override { mRecorder.DrawLine(sOneNaN(inFrom), sOneNaN(inTo), inColor); }
	virtual void	DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow) override { mRecorder.DrawTriangle(sOneNaN(inV1), sOneNaN(inV2), sOneNaN(inV3), inColor, inCastShadow); }
	virtual Batch	CreateTriangleBatch(const Triangle *inTriangles, int inTriangleCount) override { return Base().CreateTriangleBatch(inTriangles, inTriangleCount); }
	virtual Batch	CreateTriangleBatch(const Vertex *inVertices, int inVertexCount, const uint32 *inIndices, int inIndexCount) override { return Base().CreateTriangleBatch(inVertices, inVertexCount, inIndices, inIndexCount); }
	virtual void	DrawText3D(RVec3Arg inPosition, const string_view &inString, ColorArg inColor, float inHeight) override
	{
		sPush(mExtra, inPosition);
		sPush(mExtra, inColor.mU32);
		sPush(mExtra, inHeight);
		for (char c : inString)
			mExtra.push_back(uint32(uint8(c)));
	}

	virtual void	DrawGeometry(RMat44Arg inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode) override
	{
		// The minimum and maximum of NEON order -0 before 0, those of SSE do not
		AABox &bounds = const_cast<Geometry *>(inGeometry.GetPtr())->mBounds;
		bounds.mMin += Vec3::sZero();
		bounds.mMax += Vec3::sZero();
		sPush(mExtra, inWorldSpaceBounds.mMin + Vec3::sZero());
		sPush(mExtra, inWorldSpaceBounds.mMax + Vec3::sZero());
		sPush(mExtra, inLODScaleSq);
		RMat44 matrix = inModelMatrix;
		for (uint i = 0; i < 3; ++i)
			matrix.SetColumn3(i, sOneNaN(matrix.GetColumn3(i)));
		matrix.SetTranslation(sOneNaN(matrix.GetTranslation()));
		mRecorder.DrawGeometry(matrix, inWorldSpaceBounds, inLODScaleSq, inModelColor, inGeometry, inCullMode, inCastShadow, inDrawMode);
	}

	/// The end of a frame and what was drawn since the last call
	void			Result(Out &o)
	{
		mRecorder.EndFrame();
		std::string bytes = Take();
		o(uint32(bytes.size()), uint64(HashBytes(bytes.data(), uint(bytes.size()))), uint64(HashBytes(mExtra.data(), uint(4 * mExtra.size()))));
		mExtra.clear();
	}

private:
	/// The compiler and the CPU decide the sign of a NaN
	template <class Vector>
	static Vector	sOneNaN(Vector inV)
	{
		for (uint i = 0; i < 3; ++i)
			if (inV[i] != inV[i])
				inV.SetComponent(i, std::abs(inV[i]));
		return inV;
	}

	DebugRenderer &	Base()									{ return mRecorder; }
	std::string		Take()									{ std::string bytes = mData.str(); mData.str({}); return bytes; }

	std::ostringstream		mData;
	StreamOutWrapper		mStream { mData };
	DebugRendererRecorder	mRecorder { mStream };
	Words					mExtra;
};
