// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/AABBTree/AABBTreeToBuffer.h>
#include <Jolt/AABBTree/NodeCodec/NodeCodecQuadTreeHalfFloat.h>
#include <Jolt/AABBTree/TriangleCodec/TriangleCodecIndexed8BitPackSOA4Flags.h>
#include <Jolt/Core/HashCombine.h>
#include <Jolt/Geometry/AABox4.h>
#include <Jolt/Geometry/RayAABox.h>
#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/SortReverseAndStore.h>
#include <Jolt/Physics/PhysicsScene.h>
#include <Jolt/TriangleSplitter/TriangleSplitterBinning.h>
#include <Jolt/TriangleSplitter/TriangleSplitterMean.h>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

using TriangleCodec = TriangleCodecIndexed8BitPackSOA4Flags;
using NodeCodec = NodeCodecQuadTreeHalfFloat;
using Tree = AABBTreeToBuffer<TriangleCodec, NodeCodec>;

/// Finds the closest hit of a ray, as RayCast of MeshShape
struct RayVisitor
{
	JPH_INLINE bool	ShouldAbort() const					{ return mFraction <= 0.0f; }
	JPH_INLINE bool	ShouldVisitNode(int inTop) const	{ ++mNumTests; return mDistances[inTop] < mFraction; }
	JPH_INLINE int	VisitNodes(Vec4Arg inMinX, Vec4Arg inMinY, Vec4Arg inMinZ, Vec4Arg inMaxX, Vec4Arg inMaxY, Vec4Arg inMaxZ, UVec4 &ioProperties, int inTop)
	{
		return SortReverseAndStore(RayAABox4(mOrigin, mInvDirection, inMinX, inMinY, inMinZ, inMaxX, inMaxY, inMaxZ), mFraction, ioProperties, &mDistances[inTop]);
	}
	JPH_INLINE void	VisitTriangles(const TriangleCodec::DecodingContext &inContext, const void *inTriangles, int inNum, uint32 inBlock)
	{
		uint32 index;
		float fraction = inContext.TestRay(mOrigin, mDirection, inTriangles, inNum, mFraction, index);
		if (fraction < mFraction)
			mFraction = fraction, mBlock = inBlock, mIndex = index;
	}

	Vec3			mOrigin, mDirection;
	RayInvDirection	mInvDirection { mDirection };
	float			mFraction = 1.0f;
	uint32			mBlock = 0, mIndex = 0;
	mutable uint32	mNumTests = 0; ///< Shows the nodes with a distance that is equal to mFraction
	float			mDistances[NodeCodec::StackSize];
};

/// Collects the triangles near a box. Stops before there are more than mMax, as GetTrianglesNext of MeshShape
struct BoxVisitor
{
	JPH_INLINE bool	ShouldAbort() const					{ return mAbort; }
	JPH_INLINE bool	ShouldVisitNode(int) const			{ return true; }
	JPH_INLINE int	VisitNodes(Vec4Arg inMinX, Vec4Arg inMinY, Vec4Arg inMinZ, Vec4Arg inMaxX, Vec4Arg inMaxY, Vec4Arg inMaxZ, UVec4 &ioProperties, int)
	{
		Vec4 x1, y1, z1, x2, y2, z2;
		AABox4Scale(mScale, inMinX, inMinY, inMinZ, inMaxX, inMaxY, inMaxZ, x1, y1, z1, x2, y2, z2);
		return CountAndSortTrues(AABox4VsBox(mBox, x1, y1, z1, x2, y2, z2), ioProperties);
	}
	JPH_INLINE void	VisitTriangles(const TriangleCodec::DecodingContext &inContext, const void *inTriangles, int inNum, uint32 inBlock)
	{
		if (mNum + inNum > mMax)
		{
			mAbort = true;
			return;
		}
		mNum += inNum;
		Vec3 vertices[24];
		uint8 flags[8];
		inContext.Unpack(inTriangles, inNum, vertices, flags);
		sPush(mWords, inBlock);
		uint32 index;
		sPush(mWords, inContext.TestRay(mTarget + Vec3(1, 2, 3), Vec3(-2, -4, -6), inTriangles, inNum, 1.0f, index));
		sPush(mWords, index);
		for (int i = 0; i < inNum; ++i)
		{
			for (int j = 0; j < 3; ++j)
				sPush(mWords, vertices[3 * i + j]);
			sPush(mWords, uint32(flags[i]));
		}
	}

	AABox			mBox;
	Vec3			mScale;
	Vec3			mTarget; ///< A ray goes there in each leaf
	int				mMax;
	int				mNum = 0;
	bool			mAbort = false;
	Words			mWords;
};

static uint64 sHash(const void *inData, size_t inSize)	{ return HashBytes(inData, uint(inSize)); }

/// Draws the settings, builds the tree and records its size and hash, or the error
static bool sBuild(In &i, Out &o, const VertexList &inVertices, const IndexedTriangleList &inTriangles, Tree &outTree, bool &outUserData, int inSplitter = -1, int inLeaf = 0)
{
	int random = i.Int(0, 2);
	bool mean = (inSplitter < 0? random : inSplitter) == 0;
	i.mWords.back() = mean? 0 : 1;
	uint leaf = uint(inLeaf? i.Int(inLeaf, inLeaf) : i.Int(1, 8));
	outUserData = i.Int(0, 1) != 0;
	AABBTreeBuilderStats stats;
	const char *error = "";
	auto build = [&](TriangleSplitter &&inSplitter) {
		AABBTreeBuilder builder(inSplitter, leaf);
		const AABBTreeBuilder::Node *root = builder.Build(stats);
		return outTree.Convert(builder.GetTriangles(), builder.GetNodes(), inVertices, root, outUserData, error);
	};
	bool ok = mean? build(TriangleSplitterMean(inVertices, inTriangles)) : build(TriangleSplitterBinning(inVertices, inTriangles));
	const ByteBuffer &buffer = outTree.GetBuffer();
	o(ok, ok? sHash(buffer.data(), buffer.size()) : sHash(error, strlen(error)));
	if (ok)
		o(uint32(buffer.size()));
	return ok;
}

/// Walks through the tree with rays and boxes that are near the mesh
static void sWalk(In &i, Out &o, const Tree &inTree, const AABox &inBounds, bool inUserData, bool inHash, Vec3Arg inTarget)
{
	const uint8 *data = inTree.GetBuffer().data();
	const NodeCodec::Header *header = inTree.GetBuffer().Get<NodeCodec::Header>(0);
	const TriangleCodec::DecodingContext triangles(inTree.GetBuffer().Get<TriangleCodec::TriangleHeader>(NodeCodec::HeaderSize));
	auto record = [&](Vec3Arg inPoint) { sPush(i.mWords, inPoint); return inPoint; };
	auto point = [&]() {
		Vec3 f = i.V3(-0.1f, 1.1f);
		i.mWords.resize(i.mWords.size() - 3); // Record the point instead
		return record(inBounds.mMin + f * inBounds.GetSize());
	};
	for (int n = 0; n < 4; ++n)
	{
		Vec3 from = point();
		if (n == 3)
		{
			from.SetY(inBounds.mMax.GetY() + 0.5f);
			i.mWords.resize(i.mWords.size() - 3);
			sPush(i.mWords, from);
		}
		Vec3 to = n < 2? record(inTarget) : point();
		RayVisitor v { from, 1.5f * (to - from) };
		if (n == 3) // Ends exactly at the lowest triangles, which do not count
			v.mDirection = Vec3(0, -inBounds.GetSize().GetY() - 0.5f, 0), v.mInvDirection.Set(v.mDirection);
		NodeCodec::DecodingContext walk(header);
		walk.WalkTree(data, triangles, v);
		o(v.mFraction, v.mBlock, v.mIndex, v.mNumTests);
		if (v.mFraction < 1.0f)
		{
			const void *block = NodeCodec::DecodingContext::sGetTriangleBlockStart(data, v.mBlock);
			Vec3 v1, v2, v3;
			triangles.GetTriangle(block, v.mIndex, v1, v2, v3);
			o(v1, v2, v3, uint32(TriangleCodec::DecodingContext::sGetFlags(block, v.mIndex)), inUserData? triangles.GetUserData(block, v.mIndex) : 0U);
		}
	}
	for (int n = 0; n < 3; ++n)
	{
		// The last box finds everything, also the places in a node without a child
		Vec3 a = n == 2? Vec3::sReplicate(-1.0e5f) : point(), b = n == 2? Vec3::sReplicate(1.0e5f) : point();
		BoxVisitor v;
		v.mBox = AABox::sFromTwoPoints(a, b);
		v.mScale = n == 1? Vec3(-1, 1, 1) : Vec3::sOne();
		v.mMax = i.Int(8, 40);
		v.mTarget = inTarget;
		NodeCodec::DecodingContext walk(header);
		int parts = 0;
		for (; !walk.IsDoneWalking(); ++parts)
		{
			v.mNum = 0;
			v.mAbort = false;
			walk.WalkTree(data, triangles, v);
		}
		o(parts, uint32(v.mWords.size()), sHash(v.mWords.data(), v.mWords.size() * sizeof(uint32)));
		if (!inHash && n == 0)
			o.mWords.insert(o.mWords.end(), v.mWords.begin(), v.mWords.end());
	}
}

/// Small meshes of all kinds
static void sSmall(In &i, Out &o)
{
	static int record = 0;
	int kind = record++ % 13; // Each kind also in a small golden file
	int num_vertices = i.Int(3, 40), num_triangles = kind < 9 && kind != 4 && kind != 6? i.Int(1, 40) : 2 * i.Int(20, 40) + 1;
	int splitter = kind == 10 || kind == 6? 1 : kind > 10? 0 : -1;
	int leaf = kind == 4? 1 : kind == 6? 8 : 0;
	if (kind == 11)
		num_vertices = num_triangles;
	if (kind == 6)
		num_vertices = 4, num_triangles = 64; // Full leaves
	// Around 65504, the highest half float, and far above it; also smaller than the lowest one
	float size = kind == 0? 1.0e-7f : kind == 1? 1.0e5f : kind == 2? 1.0e15f : 10.0f;
	if (kind == 10)
		size = i.Range(2.0e-6f, 1.5e-5f); // Around the smallest size of an axis that the splitter uses
	if (kind == 12)
		size = 3.0e-22f; // The mean of the squares of the distances is almost zero
	float center = float(i.Int(1, 1000));
	VertexList vertices;
	for (int n = 0; n < num_vertices; ++n)
	{
		Vec3 v = i.V3(-size, size);
		if (kind == 3)
			v = i.V3(1000.0f, 1000.125f); // Far from the origin
		if (kind == 4)
			v.SetY(n % 4 == 0? 3.0f : 2.5f); // Two layers
		if (kind == 6 && n == 3)
			v = (Vec3(vertices[0]) + Vec3(vertices[1]) + Vec3(vertices[2])) / 3.0f; // At the center of the triangle
		if (kind == 5)
			v = Vec3(float(n), 0, 0); // A line
		if (kind == 11)
			v = Vec3(center + float(n - num_vertices / 2), 0, 0); // The one in the middle is at the mean, except for the rounding
		Float3 f;
		v.StoreFloat3(&f);
		vertices.push_back(f);
	}
	IndexedTriangleList triangles;
	for (int n = 0; n < num_triangles; ++n)
	{
		// Vertices that are equal make degenerate triangles, kind 6 has equal triangles
		uint32 a = uint32(kind == 6? 0 : i.Int(0, num_vertices - 1)), b = uint32(kind == 6? 1 : i.Int(0, num_vertices - 1)), c = uint32(kind == 6? 2 : i.Int(0, num_vertices - 1));
		if (kind == 11)
			a = b = c = uint32(n);
		if (kind == 6 && i.Int(0, 3) <= record % 2)
			a = b = c = 3; // No hit, but in the same leaves as the others
		triangles.push_back(IndexedTriangle(a, b, c, uint32(i.Int(0, kind == 7? 257 : 255)), i.Bits()));
	}

	// Record only the mesh, not how it was made
	i.mWords = { uint32(vertices.size()), uint32(triangles.size()) };
	for (const Float3 &v : vertices)
		sPush(i.mWords, Vec3(v));
	for (const IndexedTriangle &t : triangles)
		i.mWords.insert(i.mWords.end(), { t.mIdx[0], t.mIdx[1], t.mIdx[2], t.mMaterialIndex, t.mUserData });

	TriangleCodec::ValidationContext validation(triangles, vertices);
	uint32 degenerate = 0;
	for (const IndexedTriangle &t : triangles)
		degenerate = 3 * degenerate + validation.IsDegenerate(t);
	o(degenerate);

	Tree tree;
	bool user_data;
	if (!sBuild(i, o, vertices, triangles, tree, user_data, splitter, leaf))
		return;
	const ByteBuffer &buffer = tree.GetBuffer();
	for (size_t n = 0; n < buffer.size(); n += 4)
		o(*reinterpret_cast<const uint32 *>(&buffer[n]));
	AABox bounds;
	for (const IndexedTriangle &t : triangles)
		bounds.Encapsulate(vertices, t);
	sWalk(i, o, tree, bounds, user_data, false, triangles[0].GetCentroid(vertices)); // Kind 6 has only equal hits there
}

/// A mesh of terrain1.bof, and where its vertices and triangles are in the file
struct TerrainMesh
{
	const MeshShapeSettings *	mSettings;
	uint32						mVertices, mTriangles;
};

/// The large meshes in terrain1.bof, or parts of them
static void sTerrain(In &i, Out &o)
{
	static Ref<PhysicsScene> scene;
	static std::vector<TerrainMesh> meshes;
	if (meshes.empty())
	{
		std::ifstream file(std::filesystem::path(__FILE__).parent_path() / "../../third_party/JoltPhysics/Assets/terrain1.bof", std::ios::binary);
		std::string bytes((std::istreambuf_iterator<char>(file)), {});
		std::istringstream stream(bytes);
		if (!ObjectStreamIn::sReadObject(stream, scene))
			abort();
		for (const BodyCreationSettings &body : scene->GetBodies())
			if (const MeshShapeSettings *mesh = DynamicCast<MeshShapeSettings>(body.GetShapeSettings()); mesh != nullptr && mesh->mIndexedTriangles.size() > 200)
			{
				std::string words(reinterpret_cast<const char *>(mesh->mTriangleVertices.data()), mesh->mTriangleVertices.size() * sizeof(Float3));
				size_t vertices = bytes.find(words);
				words.clear();
				for (const IndexedTriangle &t : mesh->mIndexedTriangles)
				{
					uint32 triangle[] = { 3, t.mIdx[0], t.mIdx[1], t.mIdx[2], t.mMaterialIndex };
					words.append(reinterpret_cast<const char *>(triangle), sizeof(triangle));
				}
				size_t triangles = bytes.find(words, vertices);
				if (vertices == std::string::npos || triangles == std::string::npos)
					abort();
				meshes.push_back({ mesh, uint32(vertices), uint32(triangles) });
			}
		if (meshes.empty())
			abort();
	}
	// Every second record has the largest mesh, which needs the highest number of bins
	static int record = 0;
	size_t largest = 0;
	for (size_t n = 0; n < meshes.size(); ++n)
		if (meshes[n].mSettings->mIndexedTriangles.size() > meshes[largest].mSettings->mIndexedTriangles.size())
			largest = n;
	const TerrainMesh &mesh = meshes[record++ % 2? largest : size_t(i.Int(0, int(meshes.size()) - 1))];
	const VertexList &vertices = mesh.mSettings->mTriangleVertices;
	const IndexedTriangleList &all = mesh.mSettings->mIndexedTriangles;
	bool is_whole = i.Int(0, 15) == 0;
	int count = is_whole? int(all.size()) : i.Int(1, min(int(all.size()), 5000)), first = i.Int(0, int(all.size()) - count);
	i.mWords = { mesh.mVertices, uint32(vertices.size()), mesh.mTriangles + 20 * uint32(first), uint32(count) };
	IndexedTriangleList triangles(all.begin() + first, all.begin() + first + count);

	Tree tree;
	bool user_data;
	if (!sBuild(i, o, vertices, triangles, tree, user_data))
		return;
	AABox bounds;
	for (const IndexedTriangle &t : triangles)
		bounds.Encapsulate(vertices, t);
	sWalk(i, o, tree, bounds, user_data, true, triangles[0].GetCentroid(vertices));
}

static Register sTriangleTree("geom.triangle_tree", { { "small", sSmall }, { "terrain", sTerrain } });
