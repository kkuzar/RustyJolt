// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

// To read the update groups and to make a stale cache of the closest kinematic vertices
#define private public
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#undef private

using Settings = SoftBodySharedSettings;

// The builders of the settings are the same as in `soft_body/optimize_tests.rs`: both draw from one seed in the same
// order.
struct Random
{
	uint32		operator () (uint32 inCount)		{ return uint32(mRandom()) % inCount; }

	std::mt19937 mRandom;
};

static float sValue(Random &ioRandom, uint32 inRange)
{
	uint32 kind = ioRandom(16);
	if (kind < 2)
		return kind == 0? -0.0f : 0.0f;
	return (float(ioRandom(inRange)) - float(inRange / 2)) * 0.5f;
}

static void sRandomSettings(Settings &ioSettings, Random &ioRandom)
{
	static constexpr uint32 cSizes[] = { 0, 1, 2, 3, 40, 127, 128, 129, 200, 256, 257, 300, 600, 1200 };
	uint32 n = cSizes[ioRandom(14)];
	uint32 shape = ioRandom(7), width = 1 + ioRandom(shape == 4? 10 : 40), axis = ioRandom(3);
	static constexpr uint32 cKinematic[] = { 0, 1, 4, 50 };
	uint32 kinematic = cKinematic[ioRandom(4)];
	for (uint32 i = 0; i < n; ++i)
	{
		float p[3] = { 0, 0, 0 };
		switch (shape)
		{
		case 0:		for (float &v : p) v = sValue(ioRandom, 40); break;
		case 1:		p[axis] = float(i % width); p[(axis + 1) % 3] = float(i / width); break;
		case 2:		p[axis] = float(i); break;
		case 3:		for (float &v : p) v = 1.0f; break;
		case 4:		p[0] = float(i % width); p[1] = float(i / width % width); p[2] = float(i / (width * width)); break;
		case 5:		for (float &v : p) v = sValue(ioRandom, 2); break;
		default:
			{
				static constexpr float cHuge[] = { -3.0e38f, -1.0e30f, 0.0f, 1.0f, 1.0e30f, 3.0e38f };
				for (float &v : p) v = cHuge[ioRandom(6)];
				break;
			}
		}
		float inv_mass = kinematic != 0 && ioRandom(kinematic) == 0? 0.0f : 1.0f;
		ioSettings.mVertices.emplace_back(Float3(p[0], p[1], p[2]), Float3(0, 0, 0), inv_mass);
	}
	if (n == 0)
		return;

	uint32 mask = ioRandom(4) == 0? 127 : (ioRandom(3) == 0? 1 << ioRandom(7) : ioRandom(128));
	uint32 local = ioRandom(3), window = 1 + ioRandom(8), multiplier = 1 + ioRandom(3);
	auto count = [&](uint32 inKind) { return mask & (1 << inKind)? ioRandom(multiplier * n + 1) : 0; };
	auto near = [&](uint32 inBase, uint32 inSize) { return local == 0? ioRandom(inSize) : (inBase + ioRandom(window + 1)) % inSize; };

	for (uint32 i = 0, c = count(0); i < c; ++i)
	{
		uint32 a = ioRandom(n), b = near(a, n);
		Settings::Edge e(a, b);
		e.mRestLength = float(i);
		ioSettings.mEdgeConstraints.push_back(e);
	}
	for (uint32 i = 0, c = count(1); i < c; ++i)
	{
		uint32 a = ioRandom(n), b = near(a, n);
		static const float cMax[] = { 0.0f, -0.0f, 0.5f, 1.0f, 2.0f, INFINITY, NAN, -1.0f };
		ioSettings.mLRAConstraints.emplace_back(a, b, cMax[ioRandom(8)]);
	}
	for (uint32 i = 0, c = count(2); i < c; ++i)
	{
		uint32 a = ioRandom(n), b = near(a, n);
		ioSettings.mRodStretchShearConstraints.emplace_back(a, b, float(i));
	}
	uint32 rods = uint32(ioSettings.mRodStretchShearConstraints.size());
	for (uint32 i = 0, c = rods == 0? 0 : count(3); i < c; ++i)
	{
		uint32 a = ioRandom(rods), b = near(a, rods);
		ioSettings.mRodBendTwistConstraints.emplace_back(a, b, float(i));
	}
	for (uint32 i = 0, c = count(4); i < c; ++i)
	{
		uint32 a = ioRandom(n), b = near(a, n), d = near(a, n), e = near(a, n);
		ioSettings.mDihedralBendConstraints.emplace_back(a, b, d, e, float(i));
	}
	for (uint32 i = 0, c = count(5); i < c; ++i)
	{
		uint32 a = ioRandom(n), b = near(a, n), d = near(a, n), e = near(a, n);
		ioSettings.mVolumeConstraints.emplace_back(a, b, d, e, float(i));
	}
	for (uint32 i = 0, c = count(6); i < c; ++i)
		ioSettings.mSkinnedConstraints.emplace_back(ioRandom(n), float(i), 0.0f, 0.0f);
}

/// Many chains of nearly equal size, so that there are more than 32 parallel groups and many are of equal size
static void sChains(Settings &ioSettings, Random &ioRandom)
{
	uint32 chains = 30 + ioRandom(30);
	for (uint32 c = 0; c < chains; ++c)
	{
		static constexpr uint32 cLengths[] = { 64, 129, 130, 135 };
		uint32 length = ioRandom(3) == 0? cLengths[ioRandom(4)] : 129;
		uint32 start = uint32(ioSettings.mVertices.size()), extra = ioRandom(3);
		for (uint32 j = 0; j < length; ++j)
		{
			float inv_mass = j == 0 && ioRandom(2) == 0? 0.0f : 1.0f;
			ioSettings.mVertices.emplace_back(Float3(10.0f * float(c), 0.5f * float(j), 0), Float3(0, 0, 0), inv_mass);
		}
		for (uint32 j = 0; j + 1 < length; ++j)
		{
			Settings::Edge e(start + j + 1, start + j);
			e.mRestLength = float(start + j);
			ioSettings.mEdgeConstraints.push_back(e);
		}
		for (uint32 j = 0; j < extra; ++j)
			ioSettings.mSkinnedConstraints.emplace_back(start + j, float(start + j), 0.0f, 0.0f);
	}
}

/// A large grid with one kind of constraint, so that each connection decides where a group ends
static void sStrips(Settings &ioSettings, Random &ioRandom)
{
	uint32 kind = ioRandom(3), n = 260 + ioRandom(700), width = 2 + ioRandom(30);
	// At one point all distances are equal, so that the order of the connections decides
	float scale = ioRandom(3) == 0? 0.0f : 1.0f;
	for (uint32 i = 0; i < n; ++i)
		ioSettings.mVertices.emplace_back(Float3(scale * float(i % width), scale * float(i / width), 0), Float3(0, 0, 0), 1.0f);
	if (kind == 0)
	{
		uint32 rods = n / 2, step = 2 + ioRandom(20);
		for (uint32 i = 0; i < rods; ++i)
		{
			uint32 flip = ioRandom(2);
			ioSettings.mRodStretchShearConstraints.emplace_back(2 * i + flip, 2 * i + 1 - flip, float(i));
		}
		for (uint32 i = 0; i + 1 < rods; ++i)
		{
			ioSettings.mRodBendTwistConstraints.emplace_back(i, i + 1, float(i));
			if (i + step < rods && ioRandom(2) == 0)
				ioSettings.mRodBendTwistConstraints.emplace_back(i + step, i, float(i));
		}
		return;
	}
	for (uint32 i = 0; i + width + 1 < n; ++i)
		if (ioRandom(4) != 0)
		{
			uint32 v[] = { i, i + 1, i + width, i + width + 1 }, r = ioRandom(4);
			if (kind == 1)
				ioSettings.mDihedralBendConstraints.emplace_back(v[r], v[(r + 1) % 4], v[(r + 2) % 4], v[(r + 3) % 4], float(i));
			else
				ioSettings.mVolumeConstraints.emplace_back(v[r], v[(r + 1) % 4], v[(r + 2) % 4], v[(r + 3) % 4], float(i));
		}
}

template <class T, class F> static void sHashList(Out &o, const T &inList, F inFields)
{
	uint64 hash = 0;
	for (const auto &element : inList)
		for (uint32 word : inFields(element))
			HashCombine(hash, word);
	o(uint32(inList.size()), hash);
}

static void sPut(const Settings &inSettings, const Settings::OptimizationResults &inResults, Out &o);

static void sOptimize(Settings &ioSettings, Random &ioRandom, Out &o)
{
	if (ioRandom(8) == 0)
	{
		ioSettings.CalculateClosestKinematic();
		for (Settings::Vertex &v : ioSettings.mVertices)
			if (ioRandom(5) == 0)
				v.mInvMass = v.mInvMass == 0.0f? 1.0f : 0.0f;
	}

	Settings::OptimizationResults results;
	ioSettings.Optimize(results);
	if (ioRandom(4) == 0)
	{
		results = Settings::OptimizationResults();
		ioSettings.Optimize(results);
	}
	sPut(ioSettings, results, o);
}

static void sPut(const Settings &inSettings, const Settings::OptimizationResults &inResults, Out &o)
{
	auto index = [](uint32 inV) { return std::array<uint32, 1> { inV }; };
	for (const Array<uint> *remap : { &inResults.mEdgeRemap, &inResults.mLRARemap, &inResults.mRodStretchShearConstraintRemap, &inResults.mRodBendTwistConstraintRemap, &inResults.mDihedralBendRemap, &inResults.mVolumeRemap, &inResults.mSkinnedRemap })
		sHashList(o, *remap, index);

	auto bits = [](float inV) { return BitCast<uint32>(inV); };
	sHashList(o, inSettings.mEdgeConstraints, [&](const Settings::Edge &c) { return std::array<uint32, 3> { c.mVertex[0], c.mVertex[1], bits(c.mRestLength) }; });
	sHashList(o, inSettings.mLRAConstraints, [&](const Settings::LRA &c) { return std::array<uint32, 3> { c.mVertex[0], c.mVertex[1], bits(c.mMaxDistance) }; });
	sHashList(o, inSettings.mRodStretchShearConstraints, [&](const Settings::RodStretchShear &c) { return std::array<uint32, 3> { c.mVertex[0], c.mVertex[1], bits(c.mCompliance) }; });
	sHashList(o, inSettings.mRodBendTwistConstraints, [&](const Settings::RodBendTwist &c) { return std::array<uint32, 3> { c.mRod[0], c.mRod[1], bits(c.mCompliance) }; });
	sHashList(o, inSettings.mDihedralBendConstraints, [&](const Settings::DihedralBend &c) { return std::array<uint32, 5> { c.mVertex[0], c.mVertex[1], c.mVertex[2], c.mVertex[3], bits(c.mCompliance) }; });
	sHashList(o, inSettings.mVolumeConstraints, [&](const Settings::Volume &c) { return std::array<uint32, 5> { c.mVertex[0], c.mVertex[1], c.mVertex[2], c.mVertex[3], bits(c.mCompliance) }; });
	sHashList(o, inSettings.mSkinnedConstraints, [&](const Settings::Skinned &c) { return std::array<uint32, 2> { c.mVertex, bits(c.mMaxDistance) }; });

	o(uint32(inSettings.mUpdateGroups.size()));
	for (const Settings::UpdateGroup &g : inSettings.mUpdateGroups)
		o(g.mEdgeEndIndex, g.mLRAEndIndex, g.mRodStretchShearEndIndex, g.mRodBendTwistEndIndex, g.mDihedralBendEndIndex, g.mVolumeEndIndex, g.mSkinnedEndIndex);
}

static void sRandom(In &i, Out &o)
{
	Random random { std::mt19937(i.Bits()) };
	Ref<Settings> settings = new Settings;
	sRandomSettings(*settings, random);
	sOptimize(*settings, random, o);
}

static void sManyGroups(In &i, Out &o)
{
	Random random { std::mt19937(i.Bits()) };
	Ref<Settings> settings = new Settings;
	sChains(*settings, random);
	sOptimize(*settings, random, o);
}

static void sStripsRecord(In &i, Out &o)
{
	Random random { std::mt19937(i.Bits()) };
	Ref<Settings> settings = new Settings;
	sStrips(*settings, random);
	sOptimize(*settings, random, o);
}

/// sCreateCube, which optimizes, and then a second Optimize
static void sCube(In &i, Out &o)
{
	Random random { std::mt19937(i.Bits()) };
	uint32 size = 2 + random(5);
	float spacing = 0.25f * float(1 + random(8));
	Ref<Settings> settings = Settings::sCreateCube(size, spacing);
	for (const Settings::Vertex &v : settings->mVertices)
		o(v.mPosition.x, v.mPosition.y, v.mPosition.z);
	sHashList(o, settings->mFaces, [](const Settings::Face &f) { return std::array<uint32, 3> { f.mVertex[0], f.mVertex[1], f.mVertex[2] }; });
	sHashList(o, settings->mVolumeConstraints, [](const Settings::Volume &c) { return std::array<uint32, 1> { BitCast<uint32>(c.mSixRestVolume) }; });
	Settings::OptimizationResults results;
	sPut(*settings, results, o);
	settings->Optimize(results);
	sPut(*settings, results, o);
}

static Register sRegister("phys.soft_body_optimize", { { "random", sRandom }, { "many_groups", sManyGroups }, { "cube", sCube }, { "strips", sStripsRecord } });
