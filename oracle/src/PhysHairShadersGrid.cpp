// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The shaders of the grid and of the collision planes, run by ComputeSystemCPU with random buffers. All indices are in
// range and all conversions to integers are defined, so every system records the same bits.

#include "Oracle.h"
#include <atomic> // HLSLToCPP.h does not include it
#include <Jolt/Compute/CPU/ComputeSystemCPU.h>
#include <Jolt/Physics/Hair/HairSettings.h>
#include <Jolt/Shaders/HairWrapper.h>

namespace HairShadersGridOracle {

// A random number that is not recorded: the words of the buffers are recorded, in one piece
static uint32 sDraw(In &i) { uint32 r = i.Bits(); i.mWords.pop_back(); return r; }
static uint32 sBelow(In &i, uint32 inEnd) { return sDraw(i) % inEnd; }
static float sUnit(In &i) { return float(sDraw(i) >> 8) * 0x1p-24f; }
static float sRange(In &i, float inMin, float inMax) { return inMin + (inMax - inMin) * sUnit(i); }
template <class T, size_t N> static T sPick(In &i, const T (&inValues)[N]) { return inValues[sBelow(i, N)]; }
static Float3 sRange3(In &i, float inMin, float inMax) { float x = sRange(i, inMin, inMax), y = sRange(i, inMin, inMax), z = sRange(i, inMin, inMax); return Float3(x, y, z); }

// The words of a buffer; an empty one has one word too little to be created, so callers make at least one element
using Data = Words;
static void sAdd(Data &ioData, float inV) { ioData.push_back(BitCast<uint32>(inV)); }
static void sAdd(Data &ioData, const Float3 &inV) { sAdd(ioData, inV.x); sAdd(ioData, inV.y); sAdd(ioData, inV.z); }

// Records the words of a buffer and creates it
static Ref<ComputeBuffer> sBuffer(In &i, ComputeSystem *inSystem, ComputeBuffer::EType inType, uint inCount, uint inWords, const Data &inData)
{
	JPH_ASSERT(inData.size() == inCount * inWords);
	i.mWords.insert(i.mWords.end(), inData.begin(), inData.end());
	return inSystem->CreateComputeBuffer(inType, inCount, inWords * sizeof(uint32), inData.data()).Get();
}

static Ref<ComputeBuffer> sContext(In &i, ComputeSystem *inSystem, const JPH_HairUpdateContext &inContext)
{
	constexpr uint cWords = sizeof(JPH_HairUpdateContext) / sizeof(uint32);
	Data data(cWords);
	memcpy(data.data(), &inContext, sizeof(inContext));
	return sBuffer(i, inSystem, ComputeBuffer::EType::ConstantBuffer, 1, cWords, data);
}

struct Read { const char *mName; ComputeBuffer *mBuffer; };

static void sRun(ComputeSystem *inSystem, const char *inShader, uint inGroupSize, uint inGroups, ComputeBuffer *inContext, std::initializer_list<Read> inReads, const char *inRWName, ComputeBuffer *inRW)
{
	Ref<ComputeQueue> queue = inSystem->CreateComputeQueue().Get();
	queue->SetShader(inSystem->CreateComputeShader(inShader, inGroupSize, 1, 1).Get());
	queue->SetConstantBuffer("gContext", inContext);
	for (const Read &r : inReads)
		queue->SetBuffer(r.mName, r.mBuffer);
	queue->SetRWBuffer(inRWName, inRW);
	queue->Dispatch(inGroups);
	queue->ExecuteAndWait();
}

static Ref<ComputeSystem> sSystem()
{
	Ref<ComputeSystem> system = CreateComputeSystemCPU().Get();
	HairRegisterShaders(StaticCast<ComputeSystemCPU>(system.GetPtr()));
	return system;
}

// A word of the grid: often zero, one, or at a limit
static uint32 sFixedPoint(In &i)
{
	static const int cValues[] = { 0, 1, -1, 1024, -1024, 3, 0x7fffffff, int(0x80000000), 16777217 };
	switch (sBelow(i, 4))
	{
	case 0:		return uint32(sPick(i, cValues));
	case 1:		return sDraw(i);
	default:	return uint32(int(sBelow(i, 100000)) - 50000);
	}
}

static void sClearOrNormalize(In &i, Out &o, const char *inShader)
{
	Ref<ComputeSystem> system = sSystem();
	uint cells = 1 + sBelow(i, 24);
	uint groups = sBelow(i, 8) == 0? 0 : 1;
	JPH_HairUpdateContext context { };
	context.cNumGridPoints = sBelow(i, 4) == 0? sBelow(i, cells + 1) : cells;
	i.mWords.push_back(groups);
	i.mWords.push_back(cells);
	Ref<ComputeBuffer> cb = sContext(i, system, context);
	Data data;
	for (uint c = 0; c < 4 * cells; ++c)
		data.push_back(sFixedPoint(i));
	Ref<ComputeBuffer> grid = sBuffer(i, system, ComputeBuffer::EType::RWBuffer, cells, 4, data);
	sRun(system, inShader, cHairPerGridCellBatch, groups, cb, { }, "gVelocityAndDensity", grid);
	const uint32 *result = grid->Map<uint32>(ComputeBuffer::EMode::Read);
	for (uint c = 0; c < 4 * cells; ++c)
		o(result[c]);
	grid->Unmap();
}

static void sAccumulate(In &i, Out &o)
{
	Ref<ComputeSystem> system = sSystem();
	JPH_HairUpdateContext context { };
	uint size[3];
	for (uint &s : size)
		s = 2 + sBelow(i, 3);
	uint cells = size[0] * size[1] * size[2];
	uint vertices = 1 + sBelow(i, 12);
	if (sBelow(i, 16) == 0)
		vertices += 32; // A second word of bits
	uint groups = sBelow(i, 16) == 0? 0 : 1;
	context.cNumStrands = sBelow(i, 4);
	context.cNumVertices = sBelow(i, 4) == 0? sBelow(i, vertices + 1) : vertices;
	context.cNumGridPoints = cells;
	static const float cScales[] = { 0.0f, 0.5f, 1.0f, 2.0f };
	float offset[3], scale[3];
	for (int c = 0; c < 3; ++c)
	{
		context.cGridSizeMin2[c] = size[c] - 2;
		offset[c] = sBelow(i, 2) == 0? 0.0f : sRange(i, -1.0f, 1.0f);
		scale[c] = sBelow(i, 2) == 0? sPick(i, cScales) : sRange(i, 0.0f, 3.0f);
	}
	context.cGridSizeMin1 = Float3(float(size[0] - 1), float(size[1] - 1), float(size[2] - 1));
	context.cGridOffset = Float3(offset[0], offset[1], offset[2]);
	context.cGridScale = Float3(scale[0], scale[1], scale[2]);
	context.cGridStride[0] = sBelow(i, 4); // The shader adds 1 for x and does not read this
	context.cGridStride[1] = size[0];
	context.cGridStride[2] = size[0] * size[1];

	i.mWords.push_back(groups);
	i.mWords.push_back(vertices);
	i.mWords.push_back(cells);
	Ref<ComputeBuffer> cb = sContext(i, system, context);

	Data fixed_bits;
	for (uint w = 0; w < (vertices + 31) / 32; ++w)
	{
		uint32 a = sDraw(i), b = sDraw(i);
		fixed_bits.push_back(a & b);
	}
	Data positions, velocities;
	for (uint v = 0; v < vertices; ++v)
	{
		for (int c = 0; c < 3; ++c)
		{
			static const float cFar[] = { -1.0e30f, 1.0e30f, -1.0f, 100.0f };
			switch (sBelow(i, 8))
			{
			case 0:		sAdd(positions, sPick(i, cFar)); break;
			case 1:		sAdd(positions, offset[c] + 0.5f * float(sBelow(i, 9))); break; // On a border or in the middle of a cell
			default:	sAdd(positions, offset[c] + sRange(i, -0.5f, 3.5f)); break;
			}
		}
		for (int c = 0; c < 4; ++c)
			sAdd(positions, sRange(i, -1.0f, 1.0f)); // Rotation, not used
		for (int c = 0; c < 3; ++c)
			switch (sBelow(i, 8))
			{
			case 0:		sAdd(velocities, float(int(sBelow(i, 33)) - 16) * 0x1p-11f); break; // Half of a step of the fixed point
			case 1:		sAdd(velocities, sRange(i, -1.0e6f, 1.0e6f)); break;
			default:	sAdd(velocities, sRange(i, -10.0f, 10.0f)); break;
			}
		for (int c = 0; c < 3; ++c)
			sAdd(velocities, sRange(i, -1.0f, 1.0f)); // Angular velocity, not used
	}
	Data data;
	for (uint c = 0; c < 4 * cells; ++c)
		data.push_back(sFixedPoint(i));

	Ref<ComputeBuffer> fixed_buffer = sBuffer(i, system, ComputeBuffer::EType::UploadBuffer, (vertices + 31) / 32, 1, fixed_bits);
	Ref<ComputeBuffer> position_buffer = sBuffer(i, system, ComputeBuffer::EType::UploadBuffer, vertices, 7, positions);
	Ref<ComputeBuffer> velocity_buffer = sBuffer(i, system, ComputeBuffer::EType::UploadBuffer, vertices, 6, velocities);
	Ref<ComputeBuffer> grid = sBuffer(i, system, ComputeBuffer::EType::RWBuffer, cells, 4, data);
	sRun(system, "HairGridAccumulate", cHairPerVertexBatch, groups, cb,
		{ { "gVerticesFixed", fixed_buffer }, { "gPositions", position_buffer }, { "gVelocities", velocity_buffer } },
		"gVelocityAndDensity", grid);
	const uint32 *result = grid->Map<uint32>(ComputeBuffer::EMode::Read);
	for (uint c = 0; c < 4 * cells; ++c)
		o(result[c]);
	grid->Unmap();
}

// A coordinate on a lattice, so that distances are often equal
static float sLattice(In &i) { return 0.5f * float(int(sBelow(i, 5)) - 2); }

// The same, sometimes a little beside it, so that a vertex is very close to a face
static float sNearLattice(In &i) { float v = sLattice(i); return sBelow(i, 4) == 0? v + (sBelow(i, 2) == 0? 0x1p-12f : -0x1p-12f) : v; }

struct Hulls
{
	Data	mPlanes, mVertices;
	std::vector<std::vector<std::vector<uint32>>> mShapes; // Per shape per face the vertex indices

	bool	mFlat = false; // There is a face in the plane x = 0

	uint	NumVertices() const		{ return uint(mVertices.size() / 3); }

	void	Plane(const Float3 &inNormal, float inConstant)		{ sAdd(mPlanes, inNormal); sAdd(mPlanes, inConstant); }

	// A box with faces that are counter clockwise when seen from outside
	void	Box(In &i)
	{
		Float3 center = sRange3(i, -0.75f, 0.75f);
		float half = sBelow(i, 2) == 0? 0.5f : sRange(i, 0.1f, 0.8f);
		if (sBelow(i, 2) == 0)
			center = Float3(sLattice(i), sLattice(i), 0.0f);
		uint32 first = NumVertices();
		for (int v = 0; v < 8; ++v)
			sAdd(mVertices, Float3(center.x + ((v & 1) != 0? half : -half), center.y + ((v & 2) != 0? half : -half), center.z + ((v & 4) != 0? half : -half)));
		static const uint32 cFaces[6][4] = { { 0, 4, 6, 2 }, { 1, 3, 7, 5 }, { 0, 1, 5, 4 }, { 2, 6, 7, 3 }, { 0, 2, 3, 1 }, { 4, 5, 7, 6 } };
		const float c[3] = { center.x, center.y, center.z };
		mShapes.emplace_back();
		for (int f = 0; f < 6; ++f)
		{
			float n[3] = { 0, 0, 0 };
			float sign = (f & 1) != 0? 1.0f : -1.0f;
			n[f / 2] = sign;
			Plane(Float3(n[0], n[1], n[2]), -(sign * c[f / 2] + half));
			mShapes.back().push_back({ first + cFaces[f][0], first + cFaces[f][1], first + cFaces[f][2], first + cFaces[f][3] });
		}
	}

	// Any faces and planes
	void	Soup(In &i)
	{
		uint32 first = NumVertices();
		uint num_vertices = 3 + sBelow(i, 4);
		float far = sBelow(i, 8) == 0? 3.0e6f : 0.0f; // All edges are farther than the start value of the search
		for (uint v = 0; v < num_vertices; ++v)
		{
			Float3 vertex = sBelow(i, 2) == 0? Float3(sLattice(i), sLattice(i), sLattice(i)) : sRange3(i, -1.0f, 1.0f);
			sAdd(mVertices, Float3(vertex.x, vertex.y + far, vertex.z));
		}
		mShapes.emplace_back();
		uint num_faces = 1 + sBelow(i, 4);
		for (uint f = 0; f < num_faces; ++f)
		{
			Float3 normal(0, 0, 0);
			switch (sBelow(i, 4))
			{
			case 0:		normal = sRange3(i, -1.0f, 1.0f); break;
			case 1:		if (sBelow(i, 8) != 0) normal = Float3(0, sBelow(i, 2) == 0? -1.0f : 1.0f, 0); break;
			default:	normal = Float3(sBelow(i, 2) == 0? -1.0f : 1.0f, 0, 0); break;
			}
			static const float cConstants[] = { -1.0e6f, -2.0e6f, 1.0e6f, 0.0f, -0.0f };
			float constant = sBelow(i, 8) == 0? sPick(i, cConstants) : (sBelow(i, 2) == 0? sLattice(i) : sRange(i, -1.0f, 0.5f));
			// One face through the origin: a vertex can be exactly on it and still be outside of its edges
			if (num_faces == 1 && sBelow(i, 2) == 0)
			{
				normal = Float3(1, 0, 0);
				constant = 0.0f;
				mFlat = true;
			}
			Plane(normal, constant);
			std::vector<uint32> face(2 + sBelow(i, 4));
			for (uint32 &index : face)
				index = first + sBelow(i, num_vertices);
			mShapes.back().push_back(face);
		}
	}

	// The same shape again: everything is equal, only the index differs
	void	Again()
	{
		std::vector<std::vector<uint32>> shape = mShapes.back();
		size_t words = 4 * shape.size();
		Data planes(mPlanes.end() - words, mPlanes.end());
		mPlanes.insert(mPlanes.end(), planes.begin(), planes.end());
		mShapes.push_back(shape);
	}
};

static void sPlanes(In &i, Out &o)
{
	Ref<ComputeSystem> system = sSystem();
	Hulls hulls;
	uint num_shapes = sBelow(i, 4);
	for (uint s = 0; s < num_shapes; ++s)
		if (s > 0 && sBelow(i, 8) == 0)
			hulls.Again();
		else if (sBelow(i, 2) == 0)
			hulls.Box(i);
		else
			hulls.Soup(i);

	// The index list as Hair.cpp makes it
	uint num_header = 1;
	for (const auto &shape : hulls.mShapes)
		num_header += 1 + 2 * uint(shape.size());
	Data header, indices;
	for (const auto &shape : hulls.mShapes)
	{
		header.push_back(uint32(shape.size()));
		for (const auto &face : shape)
		{
			header.push_back(num_header + uint32(indices.size()));
			indices.insert(indices.end(), face.begin(), face.end());
			header.push_back(num_header + uint32(indices.size()));
		}
	}
	header.push_back(0);
	header.insert(header.end(), indices.begin(), indices.end());

	// Buffers cannot be empty
	Data planes = hulls.mPlanes, shape_vertices = hulls.mVertices;
	if (planes.empty())
		planes.resize(4);
	if (shape_vertices.empty())
		shape_vertices.resize(3);

	JPH_HairUpdateContext context { };
	uint vertices = 1 + sBelow(i, 8);
	uint groups = sBelow(i, 16) == 0? 0 : 1;
	context.cNumStrands = sBelow(i, 3);
	context.cNumVertices = sBelow(i, 4) == 0? sBelow(i, vertices + 1) : vertices;

	i.mWords.push_back(groups);
	i.mWords.push_back(vertices);
	i.mWords.push_back(uint32(planes.size() / 4));
	i.mWords.push_back(uint32(shape_vertices.size() / 3));
	i.mWords.push_back(uint32(header.size()));
	Ref<ComputeBuffer> cb = sContext(i, system, context);

	Data positions, output;
	for (uint v = 0; v < vertices; ++v)
	{
		// Some vertices are very close to a corner of a hull
		bool near_corner = hulls.NumVertices() > 0 && sBelow(i, 4) == 0;
		uint corner = near_corner? sBelow(i, hulls.NumVertices()) : 0;
		for (int c = 0; c < 3; ++c)
			if (c == 0 && hulls.mFlat && sBelow(i, 2) == 0)
				sAdd(positions, 0.0f);
			else if (near_corner)
				sAdd(positions, BitCast<float>(hulls.mVertices[3 * corner + c]) + 0x1p-12f * float(int(sBelow(i, 3)) - 1));
			else switch (sBelow(i, 32))
			{
			case 0:		sAdd(positions, std::numeric_limits<float>::quiet_NaN()); break;
			case 1:		sAdd(positions, sRange(i, -3.0e6f, 3.0e6f)); break;
			case 2:		case 3:		case 4:		case 5:		case 6:		case 7:		case 8:		case 9:
				sAdd(positions, sNearLattice(i)); break; // On or next to faces, edges and corners
			default:	sAdd(positions, sRange(i, -1.5f, 1.5f)); break;
			}
		for (int c = 0; c < 4; ++c)
			sAdd(positions, sRange(i, -1.0f, 1.0f)); // Rotation, not used
		for (int c = 0; c < 4; ++c)
			sAdd(output, sRange(i, -1.0f, 1.0f));
		output.push_back(sDraw(i));
	}

	Ref<ComputeBuffer> position_buffer = sBuffer(i, system, ComputeBuffer::EType::UploadBuffer, vertices, 7, positions);
	Ref<ComputeBuffer> plane_buffer = sBuffer(i, system, ComputeBuffer::EType::UploadBuffer, uint(planes.size() / 4), 4, planes);
	Ref<ComputeBuffer> vertex_buffer = sBuffer(i, system, ComputeBuffer::EType::UploadBuffer, uint(shape_vertices.size() / 3), 3, shape_vertices);
	Ref<ComputeBuffer> index_buffer = sBuffer(i, system, ComputeBuffer::EType::UploadBuffer, uint(header.size()), 1, header);
	Ref<ComputeBuffer> output_buffer = sBuffer(i, system, ComputeBuffer::EType::RWBuffer, vertices, 5, output);
	sRun(system, "HairCalculateCollisionPlanes", cHairPerVertexBatch, groups, cb,
		{ { "gPositions", position_buffer }, { "gShapePlanes", plane_buffer }, { "gShapeVertices", vertex_buffer }, { "gShapeIndices", index_buffer } },
		"gCollisionPlanes", output_buffer);
	const JPH_HairCollisionPlane *result = output_buffer->Map<JPH_HairCollisionPlane>(ComputeBuffer::EMode::Read);
	for (uint v = 0; v < vertices; ++v)
		o(result[v].mPlane.x, result[v].mPlane.y, result[v].mPlane.z, result[v].mPlane.w, result[v].mShapeIndex);
	output_buffer->Unmap();
}

static Register sHairShadersGrid("phys.hair_shaders_grid", {
	{ "grid_clear", [](In &i, Out &o) { sClearOrNormalize(i, o, "HairGridClear"); } },
	{ "grid_accumulate", sAccumulate },
	{ "grid_normalize", [](In &i, Out &o) { sClearOrNormalize(i, o, "HairGridNormalize"); } },
	{ "collision_planes", sPlanes },
});

} // HairShadersGridOracle
