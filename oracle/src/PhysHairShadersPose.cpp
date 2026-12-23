// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The shaders that move the hair with the head, run by ComputeSystemCPU. A record has the words of all buffers in the
// order of the bindings, and then all words of the RW buffers. These are all floats. The shaders call only sqrt of the C
// library, which is exact.

#include "Oracle.h"
#include <atomic> // HLSLToCPP.h does not include it
#include <Jolt/Compute/CPU/ComputeSystemCPU.h>
#include <Jolt/Compute/CPU/ComputeBufferCPU.h>
#include <Jolt/Shaders/HairWrapper.h>

JPH_NAMESPACE_BEGIN
#include <Jolt/Shaders/HairStructs.h>
JPH_NAMESPACE_END

namespace {

constexpr uint32 cStrands = 3, cVertices = 12, cMaterials = 2, cScalpVertices = 4, cScalpTriangles = 2, cWeights = 2, cJoints = 3, cRenderVertices = 4;

struct Buffer
{
	const char *			mName;
	ComputeBuffer::EType	mType;
	Words					mWords;
};

void sRun(In &i, Out &o, const char *inName, uint32 inGroupSize, const std::vector<Buffer> &inBuffers)
{
	static Ref<ComputeSystem> system = []() {
		Ref<ComputeSystem> s = CreateComputeSystemCPU().Get();
		HairRegisterShaders(static_cast<ComputeSystemCPU *>(s.GetPtr()));
		return s;
	}();
	Ref<ComputeShader> shader = system->CreateComputeShader(inName, inGroupSize).Get();
	Ref<ComputeQueue> queue = system->CreateComputeQueue().Get();
	std::vector<Ref<ComputeBuffer>> buffers;
	i.mWords.clear(); // The drawn words are not the inputs
	queue->SetShader(shader);
	for (const Buffer &b : inBuffers)
	{
		i.mWords.insert(i.mWords.end(), b.mWords.begin(), b.mWords.end());
		Ref<ComputeBuffer> buffer = system->CreateComputeBuffer(b.mType, 1, uint(b.mWords.size() * sizeof(uint32)), b.mWords.data()).Get();
		buffers.push_back(buffer);
		if (b.mType == ComputeBuffer::EType::ConstantBuffer)
			queue->SetConstantBuffer(b.mName, buffer);
		else if (b.mType == ComputeBuffer::EType::Buffer)
			queue->SetBuffer(b.mName, buffer);
		else
			queue->SetRWBuffer(b.mName, buffer);
	}
	queue->Dispatch(1);
	queue->ExecuteAndWait();
	for (size_t b = 0; b < inBuffers.size(); ++b)
		if (inBuffers[b].mType == ComputeBuffer::EType::RWBuffer)
		{
			const float *data = static_cast<ComputeBufferCPU *>(buffers[b].GetPtr())->Map<float>(ComputeBuffer::EMode::Read);
			for (size_t w = 0; w < inBuffers[b].mWords.size(); ++w)
				o(data[w]);
		}
}

// The word of a float. Mostly in [-1, 1]; one in 32 is a zero, a limit, a NaN or an infinity
uint32 F(In &i)
{
	static const float cSpecial[] = { 0.0f, -0.0f, 1.0f, -1.0f, 0.5f, FLT_MIN, 1.0e-45f, 1.0e20f, -1.0e20f, FLT_MAX, INFINITY, -INFINITY, std::numeric_limits<float>::quiet_NaN() };
	uint32 r = i.Bits();
	Words w;
	sPush(w, (r & 31) == 0? cSpecial[(r >> 5) % std::size(cSpecial)] : float(r >> 8) * 0x1p-23f - 1.0f);
	return w[0];
}

// A barycentric coordinate, half of them with all bits of a float, so that the order of the subtractions shows
uint32 sCoordinate(In &i)
{
	uint32 r = i.Bits();
	if ((r & 1) != 0)
		return F(i);
	Words w;
	sPush(w, float(r >> 1) * 0x1p-32f);
	return w[0];
}

Words sFloats(In &i, uint32 inCount)
{
	Words w;
	for (uint32 n = 0; n < inCount; ++n)
		w.push_back(F(i));
	return w;
}

uint32 sBelow(In &i, uint32 inEnd) { return i.Bits() % inEnd; }

Words sBits(In &i, uint32 inCount)
{
	Words w;
	for (uint32 n = 0; n < inCount; ++n)
		w.push_back(i.Bits());
	return w;
}

// 4 bytes, each below inEnd
uint32 sBytes(In &i, uint32 inEnd)
{
	uint32 word = 0;
	for (int b = 0; b < 4; ++b)
		word |= sBelow(i, inEnd) << (8 * b);
	return word;
}

// The constants: floats in all members that the shader does not get a valid count from
Buffer sContext(In &i)
{
	Words w = sFloats(i, 64);
	w[0] = 1 + sBelow(i, cStrands);						// NumStrands
	w[1] = cVertices - sBelow(i, 4);					// NumVertices
	w[3] = 1 + sBelow(i, cRenderVertices);				// NumRenderVertices
	w[23] = 1 + sBelow(i, cScalpVertices);				// NumSkinVertices
	w[27] = 1 + sBelow(i, cWeights);					// NumSkinWeightsPerVertex
	return { "gContext", ComputeBuffer::EType::ConstantBuffer, w };
}

Buffer sRead(const char *inName, const Words &inWords)	{ return { inName, ComputeBuffer::EType::Buffer, inWords }; }
Buffer sWrite(const char *inName, const Words &inWords)	{ return { inName, ComputeBuffer::EType::RWBuffer, inWords }; }

Words sFixed(In &i)										{ return { i.Bits() & i.Bits() }; }
Words sMaterialIndex(In &i)								{ return { sBytes(i, cMaterials) }; }

Words sMaterials(In &i)									{ return sFloats(i, cMaterials * sizeof(JPH_HairMaterial) / sizeof(uint32)); }

static Register sHairShadersPose("phys.hair_shaders_pose", {
	{ "HairTeleport", [](In &i, Out &o)
		{
			Buffer context = sContext(i);
			Words positions = sFloats(i, 3 * cVertices), bishops = sBits(i, cVertices), out_positions = sFloats(i, 7 * cVertices), velocities = sFloats(i, 6 * cVertices);
			sRun(i, o, "HairTeleport", cHairPerVertexBatch, { context, sRead("gInitialPositions", positions), sRead("gInitialBishops", bishops), sWrite("gPositions", out_positions), sWrite("gVelocities", velocities) });
		} },
	{ "HairApplyDeltaTransform", [](In &i, Out &o)
		{
			Buffer context = sContext(i);
			Words fixed = sFixed(i), fractions = sBits(i, 3), material_index = sMaterialIndex(i), materials = sMaterials(i), positions = sFloats(i, 7 * cVertices), velocities = sFloats(i, 6 * cVertices);
			sRun(i, o, "HairApplyDeltaTransform", cHairPerVertexBatch, { context, sRead("gVerticesFixed", fixed), sRead("gStrandFractions", fractions), sRead("gStrandMaterialIndex", material_index), sRead("gMaterials", materials), sWrite("gPositions", positions), sWrite("gVelocities", velocities) });
		} },
	{ "HairSkinVertices", [](In &i, Out &o)
		{
			Buffer context = sContext(i);
			Words vertices = sFloats(i, 3 * cScalpVertices), weights;
			for (uint32 n = 0; n < cScalpVertices * cWeights; ++n)
			{
				weights.push_back(sBelow(i, cJoints));
				uint32 zero = i.Bits(), weight = F(i); // One in four is 0 or -0: then not even a NaN may be added
				weights.push_back((zero & 3) == 0? zero & 0x80000000U : weight);
			}
			Words matrices = sFloats(i, 16 * cJoints), out = sFloats(i, 3 * cScalpVertices);
			sRun(i, o, "HairSkinVertices", cHairPerVertexBatch, { context, sRead("gScalpVertices", vertices), sRead("gScalpSkinWeights", weights), sRead("gScalpJointMatrices", matrices), sWrite("gScalpVerticesOut", out) });
		} },
	{ "HairSkinRoots", [](In &i, Out &o)
		{
			Buffer context = sContext(i);
			Words skin_points;
			for (uint32 n = 0; n < cStrands; ++n)
			{
				skin_points.push_back(sBelow(i, cScalpTriangles));
				for (int k = 0; k < 2; ++k)
					skin_points.push_back(sCoordinate(i));
				skin_points.push_back(i.Bits());
			}
			Words vertices = sFloats(i, 3 * cScalpVertices), triangles;
			for (uint32 n = 0; n < 3 * cScalpTriangles; ++n)
				triangles.push_back(sBelow(i, cScalpVertices));
			Words initial_positions = sFloats(i, 3 * cStrands), bishops = sBits(i, cStrands), positions = sFloats(i, 7 * cStrands), transforms = sFloats(i, 7 * cStrands);
			sRun(i, o, "HairSkinRoots", cHairPerStrandBatch, { context, sRead("gSkinPoints", skin_points), sRead("gScalpVertices", vertices), sRead("gScalpTriangles", triangles), sRead("gInitialPositions", initial_positions), sRead("gInitialBishops", bishops), sWrite("gPositions", positions), sWrite("gGlobalPoseTransforms", transforms) });
		} },
	{ "HairApplyGlobalPose", [](In &i, Out &o)
		{
			Buffer context = sContext(i);
			Words fixed = sFixed(i), fractions = sBits(i, 3), initial_positions = sFloats(i, 3 * cVertices), bishops = sBits(i, cVertices), material_index = sMaterialIndex(i), materials = sMaterials(i), transforms = sFloats(i, 7 * cStrands), positions = sFloats(i, 7 * cVertices);
			sRun(i, o, "HairApplyGlobalPose", cHairPerVertexBatch, { context, sRead("gVerticesFixed", fixed), sRead("gStrandFractions", fractions), sRead("gInitialPositions", initial_positions), sRead("gInitialBishops", bishops), sRead("gStrandMaterialIndex", material_index), sRead("gMaterials", materials), sRead("gGlobalPoseTransforms", transforms), sWrite("gPositions", positions) });
		} },
	{ "HairUpdateRoots", [](In &i, Out &o)
		{
			Buffer context = sContext(i);
			Buffer iteration = { "gIterationContext", ComputeBuffer::EType::ConstantBuffer, sFloats(i, 2) };
			Words target_positions = sFloats(i, 7 * cStrands), target_transforms = sFloats(i, 7 * cStrands), positions = sFloats(i, 7 * cStrands), transforms = sFloats(i, 7 * cStrands);
			sRun(i, o, "HairUpdateRoots", cHairPerStrandBatch, { context, iteration, sRead("gTargetPositions", target_positions), sRead("gTargetGlobalPoseTransforms", target_transforms), sWrite("gPositions", positions), sWrite("gGlobalPoseTransforms", transforms) });
		} },
	{ "HairCalculateRenderPositions", [](In &i, Out &o)
		{
			Buffer context = sContext(i);
			Words influences;
			for (uint32 n = 0; n < cRenderVertices * cHairNumSVertexInfluences; ++n)
			{
				influences.push_back(sBelow(i, cVertices));
				for (int k = 0; k < 4; ++k)
					influences.push_back(F(i));
			}
			Words positions = sFloats(i, 7 * cVertices), out = sFloats(i, 3 * cRenderVertices);
			sRun(i, o, "HairCalculateRenderPositions", cHairPerRenderVertexBatch, { context, sRead("gSVertexInfluences", influences), sRead("gPositions", positions), sWrite("gRenderPositions", out) });
		} },
});

} // namespace
