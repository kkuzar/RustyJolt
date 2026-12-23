// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Hair/HairSettings.h>

namespace {

using SVertex = HairSettings::SVertex;
using SStrand = HairSettings::SStrand;

/// std::shuffle gives another order with another standard library, and these files are also made on Linux. With one strand
/// per material there is nothing to shuffle.
constexpr int cMaxStrandsPerMaterial = 1;

void sStrand(Out &o, const SStrand &s)
{
	o(s.mStartVtx, s.mEndVtx, s.mMaterialIndex);
}

void sVertex(Out &o, const SVertex &v)
{
	o(v.mPosition.x, v.mPosition.y, v.mPosition.z, v.mInvMass);
}

/// Strands with their vertices. Vertices between the strands belong to no strand. A strand can be at the same place as
/// the one before it, so that two of them are equally close.
void sGroom(In &i, Array<SVertex> &outVertices, Array<SStrand> &outStrands, int inNumStrands)
{
	for (int s = 0; s < inNumStrands; ++s)
	{
		for (int skip = i.Int(0, 3); skip == 0; skip = i.Int(0, 3))
			outVertices.push_back(SVertex(Float3(0, 0, 0), 1.0f));
		uint32 start = uint32(outVertices.size());
		int n = i.Int(1, 6);
		for (int v = 0; v < n; ++v)
		{
			// Few different values, so that there are equal distances and segments without length. The first segment of
			// a strand has a length.
			Float3 position(float(i.Int(-4, 4)) * 0.25f, float(i.Int(-4, 4)) * 0.25f, float(i.Int(-4, 4)) * 0.25f);
			if (i.Int(0, 3) == 0)
				position = Float3(i.Range(-2, 2), i.Range(-2, 2), i.Range(-2, 2));
			if (v == 1 && position == outVertices.back().mPosition)
				position.x += 0.125f;
			SVertex vertex(position, 0.25f * float(i.Int(0, 4)));
			vertex.mLength = i.Range(0, 1);
			vertex.mStrandFraction = i.Range(0, 1);
			outVertices.push_back(vertex);
		}
		outStrands.push_back(SStrand(start, uint32(outVertices.size()), uint32(s)));
		// sResample reads the vertex after the first one, also when the strand has only one
		if (n == 1)
		{
			Float3 next = outVertices.back().mPosition;
			next.x += 0.125f;
			outVertices.push_back(SVertex(next, 1.0f));
		}
	}
}

} // namespace

static Register sHairStrands("phys.hair_strands", {
	{ "resample", [](In &i, Out &o) {
		Array<SVertex> vertices;
		Array<SStrand> strands;
		int num_strands = i.Int(0, 3);
		sGroom(i, vertices, strands, num_strands);
		uint32 n = i.Int(0, 15) == 0? uint32(i.Int(256, 300)) : uint32(i.Int(2, 12));
		HairSettings::sResample(vertices, strands, n);
		o(uint32(vertices.size()));
		for (const SVertex &v : vertices)
		{
			sVertex(o, v);
			o(v.mLength, v.mStrandFraction);
		}
		for (const SStrand &s : strands)
			sStrand(o, s); } },
	{ "init", [](In &i, Out &o) {
		int num_materials = i.Int(1, 4);
		Ref<HairSettings> settings = new HairSettings;
		settings->mMaterials.resize(num_materials);
		for (HairSettings::Material &m : settings->mMaterials)
		{
			const float fractions[] = { 0.0f, 0.1f, 0.5f, 1.0f, -0.0f, -0.5f };
			m.mSimulationStrandsFraction = fractions[i.Int(0, 5)];
			// A negative fraction is only defined while it rounds up to 0, which it does for one strand
			if (cMaxStrandsPerMaterial > 1)
				m.mSimulationStrandsFraction = abs(m.mSimulationStrandsFraction);
		}
		Array<SVertex> vertices;
		Array<SStrand> strands;
		sGroom(i, vertices, strands, i.Int(1, num_materials * cMaxStrandsPerMaterial));
		// Another order of the materials
		for (uint s = 0; s < uint(strands.size()); ++s)
			strands[s].mMaterialIndex = cMaxStrandsPerMaterial == 1? uint32(num_materials - 1 - int(s)) : uint32(i.Int(0, num_materials - 1));
		settings->InitRenderAndSimulationStrands(vertices, strands);
		o(uint32(settings->mRenderVertices.size()));
		for (const HairSettings::RVertex &v : settings->mRenderVertices)
		{
			o(v.mPosition.x, v.mPosition.y, v.mPosition.z);
			for (const HairSettings::SVertexInfluence &influence : v.mInfluences)
				o(influence.mVertexIndex, influence.mRelativePosition.x, influence.mWeight);
		}
		for (const HairSettings::RStrand &s : settings->mRenderStrands)
			o(s.mStartVtx, s.mEndVtx);
		o(uint32(settings->mSimVertices.size()));
		for (const SVertex &v : settings->mSimVertices)
		{
			sVertex(o, v);
			o(v.mLength, v.mStrandFraction);
		}
		o(uint32(settings->mSimStrands.size()));
		for (const SStrand &s : settings->mSimStrands)
			sStrand(o, s); } },
});
