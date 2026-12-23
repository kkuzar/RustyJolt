// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Hair/HairSettings.h>
#include <sstream>

namespace {

using Gradient = HairSettings::Gradient;
using Material = HairSettings::Material;

/// The number of bytes, then the bytes, padded to 4
void sBytes(Words &w, std::string inBytes)
{
	w.push_back(uint32(inBytes.size()));
	inBytes.resize((inBytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < inBytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, inBytes.data() + b, 4);
		w.push_back(word);
	}
}

/// The length and the FNV-1a hash of bytes
void sHash(Out &o, const std::string &inBytes)
{
	uint32 hash = 0x811c9dc5;
	for (char c : inBytes)
		hash = (hash ^ uint8(c)) * 0x01000193;
	o(uint32(inBytes.size()), hash);
}

std::string sObjectStream(const HairSettings &inSettings, ObjectStream::EStreamType inType)
{
	std::ostringstream stream;
	ObjectStreamOut::sWriteObject(stream, inType, inSettings);
	return stream.str();
}

/// The members that the object stream does not have. The binary stream alone does not show that two of them are
/// exchanged, because it is read and written in the same order.
void sCalculated(Out &o, const HairSettings &inSettings)
{
	for (const HairSettings::SVertex &v : inSettings.mSimVertices)
		o(v.mLength, v.mStrandFraction, v.mBishop.x, v.mBishop.y, v.mBishop.z, v.mBishop.w, v.mOmega0.x, v.mOmega0.y, v.mOmega0.z, v.mOmega0.w);
	for (const HairSettings::SkinPoint &p : inSettings.mSkinPoints)
		o(p.mTriangleIndex, p.mU, p.mV, p.mToBishop);
	o(inSettings.mSimulationBounds.mMin, inSettings.mSimulationBounds.mMax, inSettings.mDensityScale, inSettings.mMaxVerticesPerStrand);
	for (float density : inSettings.mNeutralDensity)
		o(density);
}

/// The bytes of the binary stream as an input, then what the object stream writes
void sStreams(In &i, Out &o, const HairSettings &inSettings)
{
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	inSettings.SaveBinaryState(wrapper);
	sBytes(i.mWords, stream.str());
	sCalculated(o, inSettings);

	// The text is long, so not every record has it
	if (i.Int(0, 3) == 0)
		sBytes(o.mWords, sObjectStream(inSettings, ObjectStream::EStreamType::Text));
	sHash(o, sObjectStream(inSettings, ObjectStream::EStreamType::Binary));
}

/// Mostly ordinary values, sometimes a value that shows if all bits stay. Without NaN, whose text differs per system.
float sValue(In &i)
{
	switch (i.Int(0, 7))
	{
	case 0:		return -0.0f;
	case 1:		return 1.0e-40f;
	case 2:		return FLT_MAX;
	default:	return i.Range(-1000, 1000);
	}
}

Float3 sFloat3(In &i)				{ float x = sValue(i), y = sValue(i), z = sValue(i); return Float3(x, y, z); }
Float4 sFloat4(In &i)				{ float x = sValue(i), y = sValue(i), z = sValue(i), w = sValue(i); return Float4(x, y, z, w); }
Vec3 sVec3(In &i)					{ float x = sValue(i), y = sValue(i), z = sValue(i); return Vec3(x, y, z); }
Gradient sGradient(In &i)			{ float a = sValue(i), b = sValue(i), c = sValue(i), d = sValue(i); return Gradient(a, b, c, d); }

Material sMaterial(In &i)
{
	Material m;
	m.mEnableCollision = i.Int(0, 1) != 0;
	m.mEnableLRA = i.Int(0, 1) != 0;
	m.mLinearDamping = sValue(i);
	m.mAngularDamping = sValue(i);
	m.mMaxLinearVelocity = sValue(i);
	m.mMaxAngularVelocity = sValue(i);
	m.mGravityFactor = sGradient(i);
	m.mFriction = sValue(i);
	m.mBendCompliance = sValue(i);
	m.mBendComplianceMultiplier = sFloat4(i);
	m.mStretchCompliance = sValue(i);
	m.mInertiaMultiplier = sValue(i);
	m.mHairRadius = sGradient(i);
	m.mWorldTransformInfluence = sGradient(i);
	m.mGridVelocityFactor = sGradient(i);
	m.mGridDensityForceFactor = sValue(i);
	m.mGlobalPose = sGradient(i);
	m.mSkinGlobalPose = sGradient(i);
	m.mSimulationStrandsFraction = sValue(i);
	m.mGravityPreloadFactor = sValue(i);
	return m;
}

/// All lists with any values, without the members that Init calculates
Ref<HairSettings> sLists(In &i)
{
	Ref<HairSettings> s = new HairSettings;
	for (int n = i.Int(0, 2); n > 0; --n)
	{
		HairSettings::SVertex v;
		v.mPosition = sFloat3(i); v.mInvMass = sValue(i); v.mLength = sValue(i); v.mStrandFraction = sValue(i);
		v.mBishop = sFloat4(i); v.mOmega0 = sFloat4(i);
		s->mSimVertices.push_back(v);
	}
	for (int n = i.Int(0, 2); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits(), m = i.Bits();
		s->mSimStrands.push_back(HairSettings::SStrand(a, b, m));
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		HairSettings::RVertex v;
		v.mPosition = sFloat3(i);
		for (HairSettings::SVertexInfluence &f : v.mInfluences)
		{
			f.mVertexIndex = i.Bits(); f.mRelativePosition = sFloat3(i); f.mWeight = sValue(i);
		}
		s->mRenderVertices.push_back(v);
	}
	for (int n = i.Int(0, 2); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits();
		s->mRenderStrands.push_back(HairSettings::RStrand(a, b));
	}
	for (int n = i.Int(0, 2); n > 0; --n)
		s->mScalpVertices.push_back(sFloat3(i));
	for (int n = i.Int(0, 2); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits(), c = i.Bits();
		s->mScalpTriangles.push_back(IndexedTriangleNoMaterial(a, b, c));
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		Vec4 c[4];
		for (Vec4 &column : c)
		{
			Float4 f = sFloat4(i);
			column = Vec4::sLoadFloat4(&f);
		}
		s->mScalpInverseBindPose.push_back(Mat44(c[0], c[1], c[2], c[3]));
	}
	for (int n = i.Int(0, 2); n > 0; --n)
	{
		HairSettings::SkinWeight w;
		w.mJointIdx = i.Bits(); w.mWeight = sValue(i);
		s->mScalpSkinWeights.push_back(w);
	}
	s->mScalpNumSkinWeightsPerVertex = i.Bits();
	s->mNumIterationsPerSecond = i.Bits();
	s->mMaxDeltaTime = sValue(i);
	uint32 x = i.Bits(), y = i.Bits(), z = i.Bits(), w = i.Bits();
	s->mGridSize = UVec4(x, y, z, w);
	s->mSimulationBoundsPadding = sVec3(i);
	s->mInitialGravity = sVec3(i);
	for (int n = i.Int(0, 2); n > 0; --n)
		s->mMaterials.push_back(sMaterial(i));
	Vec3 min = sVec3(i), max = sVec3(i);
	s->mSimulationBounds = AABox(min, max);
	s->mDensityScale = sValue(i);
	return s;
}

/// A small groom on an optional scalp, after Init
Ref<HairSettings> sGroom(In &i)
{
	Ref<HairSettings> s = new HairSettings;
	for (int n = i.Int(1, 2); n > 0; --n)
	{
		Material m;
		m.mGravityPreloadFactor = i.Int(0, 1) == 0? 0.0f : i.Range(0, 1);
		m.mBendCompliance = i.Range(1.0e-7f, 1.0e-4f);
		s->mMaterials.push_back(m);
	}
	for (int n = i.Int(1, 3); n > 0; --n)
	{
		uint32 start = uint32(s->mSimVertices.size());
		int count = i.Int(2, 5);
		Vec3 position = i.V3(-1, 1), direction = i.Dir();
		for (int v = 0; v < count; ++v)
		{
			HairSettings::SVertex vertex;
			(position + float(v) * 0.1f * direction + i.V3(-0.02f, 0.02f)).StoreFloat3(&vertex.mPosition);
			vertex.mInvMass = v == 0? 0.0f : i.Range(0.5f, 2.0f);
			s->mSimVertices.push_back(vertex);
		}
		s->mSimStrands.push_back(HairSettings::SStrand(start, start + uint32(count), uint32(i.Int(0, int(s->mMaterials.size()) - 1))));
	}
	uint32 start = 0;
	for (int n = i.Int(0, 4); n > 0; --n)
	{
		HairSettings::RVertex v;
		i.V3(-1, 1).StoreFloat3(&v.mPosition);
		for (int a = i.Int(0, 3); a > 0; --a)
			v.mInfluences[a - 1].mVertexIndex = uint32(i.Int(0, int(s->mSimVertices.size()) - 1));
		s->mRenderVertices.push_back(v);
		if (i.Int(0, 1) == 0)
		{
			s->mRenderStrands.push_back(HairSettings::RStrand(start, uint32(s->mRenderVertices.size())));
			start = uint32(s->mRenderVertices.size());
		}
	}
	if (i.Int(0, 1) == 0)
	{
		for (int v = 0; v < 4; ++v)
		{
			Float3 p;
			i.V3(-1, 1).StoreFloat3(&p);
			s->mScalpVertices.push_back(p);
		}
		s->mScalpTriangles.push_back(IndexedTriangleNoMaterial(0, 1, 2));
		if (i.Int(0, 1) == 0)
			s->mScalpTriangles.push_back(IndexedTriangleNoMaterial(3, 2, 1));
		if (i.Int(0, 1) == 0)
		{
			s->mScalpInverseBindPose.push_back(i.Transform(1));
			s->mScalpNumSkinWeightsPerVertex = 1;
			for (int v = 0; v < 4; ++v)
			{
				HairSettings::SkinWeight w;
				w.mJointIdx = 0; w.mWeight = 1.0f;
				s->mScalpSkinWeights.push_back(w);
			}
		}
	}
	uint32 x = uint32(i.Int(2, 3)), y = uint32(i.Int(2, 3)), z = uint32(i.Int(2, 3));
	s->mGridSize = UVec4(x, y, z, 0);
	float max_dist_sq;
	s->Init(max_dist_sq);
	return s;
}

} // namespace

static Register sHairSettings("phys.hair_settings", {
	// Gradients without pow: with the powers 0 and 1 it is exact
	{ "gradient", [](In &i, Out &o) {
		float a = i.F(), b = i.F(), c = i.F(), d = i.F();
		Gradient g(a, b, c, d);
		HairSettings::GradientSampler sampler(g);
		Float4 f = sampler.ToFloat4();
		o(f.x, f.y, f.z, f.w);
		for (int n = 0; n < 4; ++n)
			o(sampler.Sample(i.F()));
		uint32 start = uint32(i.Int(0, 100)), count = uint32(i.Int(1, 10));
		HairSettings::SStrand strand(start, start + count, 0);
		o(sampler.Sample(strand, start + uint32(i.Int(-1, 10))));
		for (float ratio : { 0.0f, 1.0f })
		{
			Gradient dependent = g.MakeStepDependent(ratio);
			o(dependent.mMin, dependent.mMax, dependent.mMinFraction, dependent.mMaxFraction);
		} } },
	{ "material", [](In &i, Out &o) {
		Material m;
		m.mEnableCollision = i.Int(0, 1) != 0;
		float values[5];
		for (float &v : values)
			v = i.Int(0, 1) == 0? float(i.Int(0, 1)) : i.F();
		m.mGridVelocityFactor = Gradient(values[0], values[1]);
		m.mGridDensityForceFactor = values[2];
		m.mGlobalPose = Gradient(values[3], values[4]);
		m.mBendCompliance = i.F();
		Vec4 multiplier = i.V4();
		multiplier.StoreFloat4(&m.mBendComplianceMultiplier);
		float fraction = i.Int(0, 3) == 0? float(i.Int(0, 3)) / 3.0f : i.Range(0, 1);
		o(m.NeedsGrid(), m.GlobalPoseOnly(), m.GetBendCompliance(fraction)); } },
	{ "measure_length", [](In &i, Out &o) {
		Array<HairSettings::SVertex> vertices;
		for (int n = i.Int(1, 6); n > 0; --n)
		{
			HairSettings::SVertex v;
			i.V3().StoreFloat3(&v.mPosition);
			vertices.push_back(v);
		}
		uint32 end = uint32(i.Int(1, int(vertices.size())));
		uint32 start = uint32(i.Int(0, int(end) - 1));
		o(HairSettings::RStrand(start, end).MeasureLength(vertices)); } },
	{ "grid", [](In &i, Out &o) {
		HairSettings s;
		uint32 x = uint32(i.Int(2, 4)), y = uint32(i.Int(2, 4)), z = uint32(i.Int(2, 4));
		s.mGridSize = UVec4(x, y, z, 0);
		Vec3 min = i.V3(-10, 10);
		s.mSimulationBounds = AABox(min, min + i.V3(0.001f, 10));
		for (uint32 c = 0; c < x * y * z; ++c)
			s.mNeutralDensity.push_back(i.Range(0, 1));
		uint32 a = uint32(i.Int(0, int(x) - 1)), b = uint32(i.Int(0, int(y) - 1)), c = uint32(i.Int(0, int(z) - 1));
		o(s.GetNeutralDensity(a, b, c));
		HairSettings::GridSampler sampler(&s);
		for (int n = 0; n < 3; ++n)
		{
			// NaN converts to another number on NEON than on SSE
			Vec3 position = i.Int(0, 1) == 0? i.V3([](float v) { return v == v; }) : i.V3(-15, 15);
			UVec4 index;
			Vec3 fraction;
			sampler.PositionToIndexAndFraction(position, index, fraction);
			o(index.GetX(), index.GetY(), index.GetZ(), fraction);
			sampler.Sample(position, [&o](uint32 inIndex, float inWeight) { o(inIndex, inWeight); });
		} } },
	{ "lists", [](In &i, Out &o) {
		// Only the bytes of the settings are inputs; the numbers that made them are not
		In seed(i.Bits());
		Ref<HairSettings> s = sLists(seed);
		sStreams(i, o, *s); } },
	{ "init", [](In &i, Out &o) {
		In seed(i.Bits());
		Ref<HairSettings> s = sGroom(seed);
		sStreams(i, o, *s); } },
});
