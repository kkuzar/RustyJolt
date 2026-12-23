// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// HairSettings::Init, InitCompute and the skinning of the scalp of Jolt. The inputs of a record are the settings, not the
// random numbers that made them.

#include "Oracle.h"
#include <Jolt/Compute/CPU/ComputeSystemCPU.h>
#include <Jolt/Physics/Hair/HairSettings.h>

namespace HairInitOracle {

static uint32 Draw(In &i, uint32 inEnd)		{ return i.Bits() % inEnd; }
static float Unit(In &i)					{ return float(i.Bits() >> 8) * 0x1p-24f; }
static float Range(In &i, float inMin, float inMax)	{ return inMin + (inMax - inMin) * Unit(i); }
static Float3 Range3(In &i, float inMin, float inMax)	{ float x = Range(i, inMin, inMax), y = Range(i, inMin, inMax), z = Range(i, inMin, inMax); return Float3(x, y, z); }

// A point of a lattice, so that distances to several triangles can be equal
static Float3 Lattice(In &i)
{
	float x = 0.25f * float(Draw(i, 5)), y = 0.25f * float(Draw(i, 2)), z = 0.25f * float(Draw(i, 5));
	return Float3(x, y, z);
}

static float Pick(In &i, std::initializer_list<float> inValues)	{ return *(inValues.begin() + Draw(i, uint32(inValues.size()))); }

static HairSettings::Gradient Gradient(In &i)
{
	float min = Pick(i, { 0.0f, 0.1f, 1.0f, 0.7f }), max = Pick(i, { 0.0f, 0.2f, 1.0f, 0.5f });
	float min_fraction = Pick(i, { 0.0f, 0.2f }), max_fraction = Pick(i, { 0.8f, 1.0f, 0.2f });
	return HairSettings::Gradient(min, max, min_fraction, max_fraction);
}

static Mat44 Joint(In &i)
{
	Vec3 axis(Range(i, -1, 1), Range(i, -1, 1), 1.5f);
	float angle = Range(i, -3, 3);
	Float3 t = Range3(i, -1, 1);
	Mat44 m = Mat44::sRotationTranslation(Quat::sRotation(axis.Normalized(), angle), Vec3(t));
	return Draw(i, 4) == 0? Mat44::sScale(Range(i, 0.5f, 2.0f)) * m : m;
}

static void Put(Words &w, const Float3 &v)	{ sPush(w, v.x); sPush(w, v.y); sPush(w, v.z); }
static void Put(Words &w, const Float4 &v)	{ sPush(w, v.x); sPush(w, v.y); sPush(w, v.z); sPush(w, v.w); }
static void Put(Words &w, Vec3Arg v)		{ sPush(w, v); }

// The words of a buffer
static const uint32 *Data(ComputeBuffer *inBuffer)	{ return inBuffer->Map<uint32>(ComputeBuffer::EMode::Read); }

static void Buffer(Out &o, const Ref<ComputeBuffer> &inBuffer)
{
	o(inBuffer != nullptr);
	if (inBuffer == nullptr)
		return;
	uint32 words = uint32(inBuffer->GetSize() * inBuffer->GetStride() / 4);
	o(words);
	const uint32 *data = Data(inBuffer);
	for (uint32 w = 0; w < words; ++w)
		o(data[w]);
	inBuffer->Unmap();
}

static Ref<HairSettings> Settings(In &i)
{
	Ref<HairSettings> s = new HairSettings;

	bool big = Draw(i, 16) == 0, long_strands = !big && Draw(i, 32) == 0;
	uint32 num_materials = 1 + Draw(i, 3);
	s->mMaterials.resize(num_materials);
	for (HairSettings::Material &m : s->mMaterials)
	{
		m.mGravityFactor = Gradient(i);
		m.mBendCompliance = Pick(i, { 0.0f, 1.0e-7f, 1.0e-4f, 0.01f, 1.0f });
		float a = Pick(i, { 1.0f, 100.0f }), b = Range(i, 0.0f, 100.0f), c = Range(i, 0.0f, 100.0f), d = Pick(i, { 0.0f, 1.0f, 7.0f });
		m.mBendComplianceMultiplier = Float4(a, b, c, d);
		m.mStretchCompliance = Pick(i, { 0.0f, 1.0e-8f, 1.0e-4f, 0.01f });
		m.mGravityPreloadFactor = Pick(i, { 0.0f, 0.0f, 0.5f, 1.0f, -1.0f });
	}

	// The scalp: triangles between points of a lattice, some twice
	uint32 num_triangles = Draw(i, 6) == 0? 0 : 1 + Draw(i, big? 200 : 16);
	uint32 num_scalp_vertices = num_triangles == 0? 0 : 3 + Draw(i, big? 60 : 12);
	bool lattice = Draw(i, 3) != 0;
	for (uint32 v = 0; v < num_scalp_vertices; ++v)
		s->mScalpVertices.push_back(lattice? Lattice(i) : Range3(i, 0, 1));
	while (s->mScalpTriangles.size() < num_triangles)
	{
		uint32 a = Draw(i, num_scalp_vertices), b = Draw(i, num_scalp_vertices), c = Draw(i, num_scalp_vertices);
		if (!s->mScalpTriangles.empty() && Draw(i, 8) == 0)
		{
			IndexedTriangleNoMaterial copy = s->mScalpTriangles[Draw(i, uint32(s->mScalpTriangles.size()))];
			s->mScalpTriangles.push_back(copy);
			continue;
		}
		Vec3 v0(s->mScalpVertices[a]), v1(s->mScalpVertices[b]), v2(s->mScalpVertices[c]);
		// Sometimes without an area, which is only good when no root is on it
		if ((v1 - v0).Cross(v2 - v0).LengthSq() > 1.0e-6f || Draw(i, 6) == 0)
			s->mScalpTriangles.push_back(IndexedTriangleNoMaterial(a, b, c));
		else if (s->mScalpTriangles.empty())
		{
			// All vertices can be on one line: move one of them
			Float3 moved = Range3(i, 0, 1);
			s->mScalpVertices[a] = moved;
		}
	}

	// Triangles of millimetres, for which the closest point takes another path
	bool small = Draw(i, 3) == 0;
	if (small)
		for (Float3 &v : s->mScalpVertices)
			v = Float3(0.003f * v.x, 0.003f * v.y, 0.003f * v.z);

	// Rods that are so short that their directions lose precision
	bool tiny = num_triangles == 0 && Draw(i, 2) == 0;

	// Some vertices are in no strand
	uint32 num_strands = 1 + Draw(i, big? 50 : (long_strands? 2 : 5));
	for (uint32 strand = 0; strand < num_strands; ++strand)
	{
		if (Draw(i, 8) == 0)
			s->mSimVertices.push_back(HairSettings::SVertex(Range3(i, -0.5f, 1.5f), 1.0f));
		uint32 start = uint32(s->mSimVertices.size());
		uint32 count = long_strands? 100 + Draw(i, 156) : (Draw(i, 4) == 0? 2 : 3 + Draw(i, 6));
		// The root is above a point of the lattice or anywhere
		Float3 p = Draw(i, 2) == 0? Lattice(i) : Range3(i, 0, 1);
		if (Draw(i, 2) == 0)
			p.y += 0.5f;
		if (small)
			p = Float3(0.003f * p.x, 0.003f * p.y, 0.003f * p.z);
		float segment = long_strands? 0.01f : Range(i, 0.01f, 0.3f);
		if (tiny)
		{
			p = Float3(0, 0, 0);
			segment = Pick(i, { 1.0e-10f, 1.0e-19f, 1.0e-20f, 1.0e-21f });
		}
		for (uint32 v = 0; v < count; ++v)
		{
			s->mSimVertices.push_back(HairSettings::SVertex(p, Pick(i, { 0.0f, 1.0f, 1.0f, 2.5f, 0.001f })));
			// Sometimes straight
			Float3 d = Draw(i, 6) == 0? Float3(0, segment, 0) : Float3(Range(i, -segment, segment), Range(i, 0.1f * segment, segment), Range(i, -segment, segment));
			p = Float3(p.x + d.x, p.y + d.y, p.z + d.z);
		}
		s->mSimStrands.push_back(HairSettings::SStrand(start, uint32(s->mSimVertices.size()), Draw(i, num_materials)));
	}

	uint32 grid_x = 2 + Draw(i, 4), grid_y = 2 + Draw(i, 4), grid_z = 2 + Draw(i, 4);
	s->mGridSize = UVec4(grid_x, grid_y, grid_z, 0);
	// Not 0: bounds of no size give 0 * infinity in the grid, for which min differs between NEON and SSE4.1
	float padding_x = Pick(i, { 0.01f, 0.1f }), padding_y = Pick(i, { 0.01f, 0.1f }), padding_z = Pick(i, { 0.1f, 0.5f });
	s->mSimulationBoundsPadding = Vec3(padding_x, padding_y, padding_z);
	Float3 gravity = Draw(i, 2) == 0? Float3(0, -9.81f, 0) : Range3(i, -10, 10);
	s->mInitialGravity = Vec3(gravity);

	// Skinning
	if (num_triangles != 0 && Draw(i, 2) == 0)
	{
		uint32 num_joints = 1 + Draw(i, 4);
		for (uint32 j = 0; j < num_joints; ++j)
			s->mScalpInverseBindPose.push_back(Joint(i));
		s->mScalpNumSkinWeightsPerVertex = 1 + Draw(i, 3);
		for (uint32 w = 0; w < s->mScalpNumSkinWeightsPerVertex * num_scalp_vertices; ++w)
		{
			HairSettings::SkinWeight weight;
			weight.mJointIdx = Draw(i, num_joints);
			weight.mWeight = Draw(i, 4) == 0? Pick(i, { 0.0f, -0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN() }) : Unit(i);
			s->mScalpSkinWeights.push_back(weight);
		}
	}

	// Render vertices, attached to vertices of strands
	uint32 num_render = Draw(i, 8) == 0? 0 : 1 + Draw(i, big? 30 : 8);
	for (uint32 r = 0; r < num_render; ++r)
	{
		HairSettings::RVertex v;
		v.mPosition = Range3(i, -0.5f, 1.5f);
		for (HairSettings::SVertexInfluence &inf : v.mInfluences)
		{
			Float3 relative = Range3(i, -1, 1);
			inf.mRelativePosition = relative;
			inf.mWeight = Unit(i);
			if (Draw(i, 3) == 0)
				continue;
			const HairSettings::SStrand &strand = s->mSimStrands[Draw(i, num_strands)];
			inf.mVertexIndex = strand.mStartVtx + Draw(i, strand.VertexCount());
			// Sometimes exactly at the simulated vertex, or twice the same vertex, so that weights are equal
			if (Draw(i, 8) == 0)
				v.mPosition = s->mSimVertices[inf.mVertexIndex].mPosition;
		}
		if (Draw(i, 4) == 0)
			v.mInfluences[2] = v.mInfluences[0];
		s->mRenderVertices.push_back(v);
	}
	// What Init keeps, or adds to
	for (HairSettings::SVertex &v : s->mSimVertices)
		if (Draw(i, 4) == 0)
		{
			v.mLength = Unit(i);
			v.mOmega0 = Float4(Unit(i), 0, 0, 1);
		}
	if (Draw(i, 4) == 0)
		for (uint32 d = 1 + Draw(i, 100); d > 0; --d)
			s->mNeutralDensity.push_back(Unit(i));
	return s;
}

static void Record(Words &w, const HairSettings &s)
{
	auto count = [&w](size_t n) { w.push_back(uint32(n)); };
	count(s.mMaterials.size());
	for (const HairSettings::Material &m : s.mMaterials)
	{
		sPush(w, m.mGravityFactor.mMin); sPush(w, m.mGravityFactor.mMax); sPush(w, m.mGravityFactor.mMinFraction); sPush(w, m.mGravityFactor.mMaxFraction);
		sPush(w, m.mBendCompliance);
		Put(w, m.mBendComplianceMultiplier);
		sPush(w, m.mStretchCompliance);
		sPush(w, m.mGravityPreloadFactor);
	}
	count(s.mSimVertices.size());
	for (const HairSettings::SVertex &v : s.mSimVertices)
	{
		Put(w, v.mPosition);
		sPush(w, v.mInvMass);
		sPush(w, v.mLength);
		Put(w, v.mOmega0);
	}
	count(s.mSimStrands.size());
	for (const HairSettings::SStrand &strand : s.mSimStrands)
	{
		w.push_back(strand.mStartVtx); w.push_back(strand.mEndVtx); w.push_back(strand.mMaterialIndex);
	}
	count(s.mScalpVertices.size());
	for (const Float3 &v : s.mScalpVertices)
		Put(w, v);
	count(s.mScalpTriangles.size());
	for (const IndexedTriangleNoMaterial &t : s.mScalpTriangles)
		for (uint32 idx : t.mIdx)
			w.push_back(idx);
	for (int c = 0; c < 3; ++c)
		w.push_back(s.mGridSize[c]);
	Put(w, s.mSimulationBoundsPadding);
	Put(w, s.mInitialGravity);
	count(s.mScalpInverseBindPose.size());
	for (const Mat44 &m : s.mScalpInverseBindPose)
		sPush(w, m);
	count(s.mScalpNumSkinWeightsPerVertex);
	count(s.mScalpSkinWeights.size());
	for (const HairSettings::SkinWeight &weight : s.mScalpSkinWeights)
	{
		w.push_back(weight.mJointIdx);
		sPush(w, weight.mWeight);
	}
	count(s.mNeutralDensity.size());
	for (float density : s.mNeutralDensity)
		sPush(w, density);
	count(s.mRenderVertices.size());
	for (const HairSettings::RVertex &v : s.mRenderVertices)
	{
		Put(w, v.mPosition);
		for (const HairSettings::SVertexInfluence &inf : v.mInfluences)
		{
			w.push_back(inf.mVertexIndex);
			Put(w, inf.mRelativePosition);
			sPush(w, inf.mWeight);
		}
	}
}

static void Run(In &i, Out &o)
{
	static Ref<ComputeSystem> sSystem = CreateComputeSystemCPU().Get();

	// Settings for which C++ has no defined result are drawn again
	Ref<HairSettings> s;
	Words input;
	float max_dist_sq = 0.0f;
	uint32 num_inits = 1;
	for (bool ok = false; !ok;)
	{
		s = Settings(i);
		input.clear();
		Record(input, *s);
		ok = true;
		for (const HairSettings::SStrand &strand : s->mSimStrands)
			for (uint32 v = strand.mStartVtx; v + 1 < strand.mEndVtx; ++v)
			{
				float length = (Vec3(s->mSimVertices[v + 1].mPosition) - Vec3(s->mSimVertices[v].mPosition)).Length();
				ok &= length > 0.0f;
			}
		if (!ok)
			continue;
		// Without skin points a second Init is defined too
		num_inits = s->mScalpTriangles.empty() && Draw(i, 2) == 0? 2 : 1;
		for (uint32 n = 0; n < num_inits; ++n)
			s->Init(max_dist_sq);
		for (const HairSettings::SStrand &strand : s->mSimStrands)
			for (uint32 v = strand.mStartVtx; v < strand.mEndVtx; ++v)
			{
				const HairSettings::SVertex &vertex = s->mSimVertices[v];
				Vec4 sum = Vec4::sLoadFloat4(&vertex.mBishop) + Vec4::sLoadFloat4(&vertex.mOmega0) + Vec4::sReplicate(vertex.mStrandFraction);
				ok &= !sum.IsNaN();
			}
		for (const HairSettings::SkinPoint &p : s->mSkinPoints)
		{
			const IndexedTriangleNoMaterial &t = s->mScalpTriangles[p.mTriangleIndex];
			Vec3 v0(s->mScalpVertices[t.mIdx[0]]), v1(s->mScalpVertices[t.mIdx[1]]), v2(s->mScalpVertices[t.mIdx[2]]);
			ok &= !(v1 - v0).Normalized().Cross(v2 - v0).Normalized().IsNaN();
		}
	}
	i.mWords = input;
	sPush(i.mWords, num_inits);
	s->InitCompute(sSystem);

	o(max_dist_sq);
	for (const HairSettings::SVertex &v : s->mSimVertices)
	{
		Put(o.mWords, v.mPosition);
		o(v.mLength, v.mStrandFraction);
		Put(o.mWords, v.mBishop);
		Put(o.mWords, v.mOmega0);
	}
	o(uint32(s->mSkinPoints.size()));
	for (const HairSettings::SkinPoint &p : s->mSkinPoints)
		o(uint32(p.mTriangleIndex), p.mU, p.mV, uint32(p.mToBishop));
	for (const HairSettings::RVertex &v : s->mRenderVertices)
		for (const HairSettings::SVertexInfluence &inf : v.mInfluences)
		{
			o(uint32(inf.mVertexIndex));
			Put(o.mWords, inf.mRelativePosition);
			o(inf.mWeight);
		}
	Put(o.mWords, s->mSimulationBounds.mMin);
	Put(o.mWords, s->mSimulationBounds.mMax);
	o(uint32(s->mNeutralDensity.size()));
	for (float density : s->mNeutralDensity)
		o(density);
	o(s->mDensityScale, uint32(s->mMaxVerticesPerStrand));

	Buffer(o, s->mScalpVerticesCB);
	Buffer(o, s->mScalpTrianglesCB);
	Buffer(o, s->mScalpSkinWeightsCB);
	Buffer(o, s->mSkinPointsCB);
	Buffer(o, s->mStrandVertexCountsCB);
	Buffer(o, s->mStrandMaterialIndexCB);
	Buffer(o, s->mNeutralDensityCB);
	Buffer(o, s->mSVertexInfluencesCB);

	// Only the places that a strand uses: C++ leaves the others undefined
	const uint32 *position = Data(s->mVerticesPositionCB), *bishop = Data(s->mVerticesBishopCB), *omega0 = Data(s->mVerticesOmega0CB), *length = Data(s->mVerticesLengthCB), *fixed = Data(s->mVerticesFixedCB), *fraction = Data(s->mVerticesStrandFractionCB);
	uint32 num_strands = uint32(s->mSimStrands.size());
	o(uint32(s->mVerticesPositionCB->GetSize()), uint32(s->mVerticesFixedCB->GetSize()), uint32(s->mVerticesStrandFractionCB->GetSize()));
	for (uint32 strand = 0; strand < num_strands; ++strand)
		for (uint32 v = 0; v < s->mSimStrands[strand].VertexCount(); ++v)
		{
			uint32 idx = strand + v * num_strands;
			o(position[3 * idx], position[3 * idx + 1], position[3 * idx + 2], bishop[idx], omega0[idx], length[idx]);
			o(uint32((fixed[idx >> 5] >> (idx & 31)) & 1), uint32((fraction[idx >> 2] >> (8 * (idx & 3))) & 0xff));
		}
	for (ComputeBuffer *buffer : { s->mVerticesPositionCB.GetPtr(), s->mVerticesBishopCB.GetPtr(), s->mVerticesOmega0CB.GetPtr(), s->mVerticesLengthCB.GetPtr(), s->mVerticesFixedCB.GetPtr(), s->mVerticesStrandFractionCB.GetPtr() })
		buffer->Unmap();

	// The scalp with other joints
	if (!s->mScalpInverseBindPose.empty())
	{
		Words recorded = i.mWords;
		std::vector<Mat44> joints;
		for (size_t j = 0; j < s->mScalpInverseBindPose.size(); ++j)
			joints.push_back(Joint(i));
		Mat44 joint_to_hair = Joint(i);
		i.mWords = recorded;
		sPush(i.mWords, joint_to_hair);
		for (const Mat44 &m : joints)
			sPush(i.mWords, m);
		std::vector<Mat44> prepared(joints.size());
		s->PrepareForScalpSkinning(joint_to_hair, joints.data(), prepared.data());
		for (const Mat44 &m : prepared)
			o(m);
		Array<Vec3> vertices;
		s->SkinScalpVertices(joint_to_hair, joints.data(), vertices);
		for (Vec3 v : vertices)
			o(v);
	}
}

// Influences of vertices that are in no strand: Init uses the frame that they have, also one that is no rotation. InitCompute
// reads out of range for them. Often a second Init follows, which sums the weights in the order of the first one.
static void Influences(In &i, Out &o)
{
	Ref<HairSettings> s = new HairSettings;
	s->mMaterials.resize(1);
	s->mGridSize = UVec4(2, 2, 2, 0);
	s->mSimulationBoundsPadding = Vec3::sReplicate(0.1f);
	s->mSimVertices.push_back(HairSettings::SVertex(Float3(0, 0, 0), 0.0f));
	s->mSimVertices.push_back(HairSettings::SVertex(Float3(0, 1, 0), 1.0f));
	s->mSimStrands.push_back(HairSettings::SStrand(0, 2, 0));
	for (int v = 0; v < 4; ++v)
	{
		HairSettings::SVertex vertex(Range3(i, -0.5f, 1.5f), 1.0f);
		float scale = Pick(i, { 0.0f, 1.0f, 1.0f, 2.0f, 1000.0f });
		float x = Range(i, -scale, scale), y = Range(i, -scale, scale), z = Range(i, -scale, scale), w = Range(i, -scale, scale);
		vertex.mBishop = Float4(x, y, z, w);
		s->mSimVertices.push_back(vertex);
	}
	for (int r = 0; r < 6; ++r)
	{
		HairSettings::RVertex v;
		v.mPosition = Range3(i, -0.5f, 1.5f);
		for (HairSettings::SVertexInfluence &inf : v.mInfluences)
			if (Draw(i, 8) != 0)
				inf.mVertexIndex = Draw(i, 6);
		s->mRenderVertices.push_back(v);
	}
	uint32 num_inits = 1 + Draw(i, 2);

	i.mWords.clear();
	for (size_t v = 2; v < s->mSimVertices.size(); ++v)
	{
		Put(i.mWords, s->mSimVertices[v].mPosition);
		Put(i.mWords, s->mSimVertices[v].mBishop);
	}
	for (const HairSettings::RVertex &v : s->mRenderVertices)
	{
		Put(i.mWords, v.mPosition);
		for (const HairSettings::SVertexInfluence &inf : v.mInfluences)
			i.mWords.push_back(inf.mVertexIndex);
	}
	i.mWords.push_back(num_inits);

	float max_dist_sq;
	for (uint32 n = 0; n < num_inits; ++n)
		s->Init(max_dist_sq);
	for (const HairSettings::RVertex &v : s->mRenderVertices)
		for (const HairSettings::SVertexInfluence &inf : v.mInfluences)
		{
			o(uint32(inf.mVertexIndex));
			Put(o.mWords, inf.mRelativePosition);
			o(inf.mWeight);
		}
}

static Register sHairInit("phys.hair_init", {
	{ "init", Run },
	{ "influences", Influences },
});

} // HairInitOracle
