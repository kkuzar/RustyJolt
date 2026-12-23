// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <sstream>

// To fill the groups and the normals with any value
#define private public
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#undef private
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>

namespace {

using Settings = SoftBodySharedSettings;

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

template <class T>
std::string sText(const T &inObject)
{
	std::ostringstream stream;
	ObjectStreamOut::sWriteObject(stream, ObjectStream::EStreamType::Text, inObject);
	return stream.str();
}

template <class F>
std::string sBinary(F inSave)
{
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	inSave(wrapper);
	return stream.str();
}

/// Mostly ordinary values, sometimes a value that shows if all bits stay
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
Quat sQuat(In &i)					{ float x = sValue(i), y = sValue(i), z = sValue(i), w = sValue(i); return Quat(x, y, z, w); }

/// All lists with any values. The Rust test makes the same lists from the same numbers.
Ref<Settings> sLists(In &i)
{
	Ref<Settings> s = new Settings;
	for (int n = i.Int(0, 2); n > 0; --n)
	{
		Float3 p = sFloat3(i), v = sFloat3(i); float m = sValue(i);
		s->mVertices.push_back(Settings::Vertex(p, v, m));
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits(), c = i.Bits(), m = i.Bits();
		s->mFaces.push_back({ a, b, c, m });
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits();
		Settings::Edge e(a, b);
		e.mRestLength = sValue(i); e.mCompliance = sValue(i);
		s->mEdgeConstraints.push_back(e);
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		Settings::DihedralBend b;
		for (uint32 &v : b.mVertex) v = i.Bits();
		b.mCompliance = sValue(i); b.mInitialAngle = sValue(i);
		s->mDihedralBendConstraints.push_back(b);
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		Settings::Volume v;
		for (uint32 &x : v.mVertex) x = i.Bits();
		v.mSixRestVolume = sValue(i); v.mCompliance = sValue(i);
		s->mVolumeConstraints.push_back(v);
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		uint32 vertex = i.Bits(); float a = sValue(i), b = sValue(i), c = sValue(i);
		Settings::Skinned k(vertex, a, b, c);
		for (Settings::SkinWeight &w : k.mWeights)
		{
			w.mInvBindIndex = i.Bits(); w.mWeight = sValue(i);
		}
		s->mSkinnedConstraints.push_back(k);
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		uint32 joint = i.Bits();
		Vec4 c[4];
		for (Vec4 &column : c)
		{
			float x = sValue(i), y = sValue(i), z = sValue(i), w = sValue(i);
			column = Vec4(x, y, z, w);
		}
		s->mInvBindMatrices.push_back({ joint, Mat44(c[0], c[1], c[2], c[3]) });
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits(); float d = sValue(i);
		s->mLRAConstraints.push_back({ a, b, d });
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits();
		Settings::RodStretchShear r(a, b);
		r.mLength = sValue(i); r.mInvMass = sValue(i); r.mCompliance = sValue(i); r.mBishop = sQuat(i);
		s->mRodStretchShearConstraints.push_back(r);
	}
	for (int n = i.Int(0, 1); n > 0; --n)
	{
		uint32 a = i.Bits(), b = i.Bits();
		Settings::RodBendTwist r(a, b);
		r.mCompliance = sValue(i); r.mOmega0 = sQuat(i);
		s->mRodBendTwistConstraints.push_back(r);
	}
	return s;
}

/// Settings that C++ itself makes, with all kinds of constraints. inLarge allows enough vertices for several groups.
Ref<Settings> sMade(In &i, bool inLarge, bool inOptimize = true)
{
	if (i.Int(0, 15) == 0)
	{
		uint n = uint(i.Int(2, inLarge? 5 : 2));
		return Settings::sCreateCube(n, i.Range(0.1f, 1));
	}

	Ref<Settings> s = new Settings;

	// A grid of cloth; sometimes large enough for several groups, sometimes only a few points
	int size = inLarge? i.Int(0, 31) : 1;
	int nx = size == 0? i.Int(12, 24) : i.Int(1, inLarge? 5 : 3);
	int nz = size == 0? i.Int(12, 24) : i.Int(1, inLarge? 5 : 3);
	float spacing = i.Range(0.1f, 1);
	for (int z = 0; z < nz; ++z)
		for (int x = 0; x < nx; ++x)
		{
			Settings::Vertex v;
			v.mPosition = Float3(x * spacing, i.Int(0, 3) == 0? i.Range(-0.02f, 0.02f) : 0.0f, z * spacing);
			v.mVelocity = Float3(i.Range(-1, 1), 0, 0);
			v.mInvMass = i.Int(0, 5) == 0? 0.0f : i.Range(0.01f, 10);
			s->mVertices.push_back(v);
		}
	for (int z = 0; z < nz - 1; ++z)
		for (int x = 0; x < nx - 1; ++x)
		{
			uint32 v = uint32(x + z * nx);
			s->AddFace(Settings::Face(v, v + nx, v + nx + 1));
			s->AddFace(Settings::Face(v, v + nx + 1, v + 1));
		}
	uint32 num = uint32(s->mVertices.size());

	// Points without a constraint make groups without constraints
	if (inLarge && i.Int(0, 31) == 0)
		for (int n = i.Int(100, 400); n > 0; --n)
			s->mVertices.push_back(Settings::Vertex(Float3(float(n), 5, float(n % 7))));

	Settings::VertexAttributes attributes[2];
	for (Settings::VertexAttributes &a : attributes)
	{
		a.mCompliance = i.Int(0, 7) == 0? FLT_MAX : i.Range(0, 0.01f);
		a.mShearCompliance = i.Int(0, 7) == 0? FLT_MAX : i.Range(0, 0.01f);
		a.mBendCompliance = i.Int(0, 3) == 0? FLT_MAX : i.Range(0, 0.01f);
		a.mLRAType = Settings::ELRAType(i.Int(0, 2));
		a.mLRAMaxDistanceMultiplier = i.Range(0.5f, 2);
	}
	Settings::EBendType bend = Settings::EBendType(i.Int(0, 2));
	s->CreateConstraints(attributes, 2, bend, i.Range(0, 0.5f));

	// Volumes of a vertex and three others
	for (int n = i.Int(0, 3) == 0 && num >= 4? i.Int(1, 8) : 0; n > 0; --n)
	{
		uint32 a = uint32(i.Int(0, int(num) - 4));
		s->mVolumeConstraints.push_back({ a, a + 1, a + 2, a + 3, i.Range(0, 0.01f) });
	}
	s->CalculateVolumeConstraintVolumes();

	// A chain of rods
	if (num >= 3 && i.Int(0, 1) == 0)
	{
		uint32 rods = uint32(i.Int(2, int(num) - 1));
		for (uint32 r = 0; r < rods; ++r)
			s->mRodStretchShearConstraints.push_back({ r, r + 1, i.Range(0, 0.01f) });
		for (uint32 r = 0; r + 1 < rods; ++r)
			s->mRodBendTwistConstraints.push_back({ r, r + 1, i.Range(0, 0.01f) });
		s->CalculateRodProperties();
	}

	// Skinned vertices
	if (i.Int(0, 2) == 0)
	{
		s->mInvBindMatrices.push_back({ 0, Mat44::sIdentity() });
		s->mInvBindMatrices.push_back({ 1, i.Transform(2) });
		for (uint32 v = 0; v < num; v += uint32(i.Int(1, 3)))
		{
			float max_distance = i.Int(0, 3) == 0? FLT_MAX : i.Range(0, 1);
			float back_stop_distance = i.Int(0, 1) == 0? FLT_MAX : i.Range(0, 1);
			Settings::Skinned k(v, max_distance, back_stop_distance, i.Range(0, 1));
			if (i.Int(0, 3) != 0)
			{
				k.mWeights[0] = { 0, i.Range(0.1f, 1) };
				k.mWeights[1] = { 1, i.Range(0, 1) };
				k.NormalizeWeights();
			}
			s->mSkinnedConstraints.push_back(k);
		}
		s->CalculateSkinnedConstraintNormals();
	}

	if (inOptimize)
	{
		Settings::OptimizationResults results;
		s->Optimize(results);
	}
	return s;
}

std::string sSave(const Settings &inSettings)
{
	return sBinary([&](StreamOut &s) { inSettings.SaveBinaryState(s); });
}

} // namespace

/// The length and the FNV-1a hash of bytes
void sHash(Out &o, const std::string &inBytes)
{
	uint32 hash = 0x811c9dc5;
	for (char c : inBytes)
		hash = (hash ^ uint8(c)) * 0x01000193;
	o(uint32(inBytes.size()), hash);
}

/// What C++ calculates with a defined result, although it has no physical meaning
static Register sSoftBodyAccepted("phys.soft_body_accepted", {
	{ "unoptimized", [](In &i, Out &o) {
		In seed(i.Bits());
		Ref<Settings> s = sMade(seed, false, false);
		Settings::SharedSettingsToIDMap settings;
		Settings::MaterialToIDMap materials;
		std::string saved = sBinary([&](StreamOut &out) { s->SaveWithMaterials(out, settings, materials); });
		sBytes(i.mWords, saved);
		std::istringstream stream(saved);
		StreamInWrapper wrapper(stream);
		Settings::IDToSharedSettingsMap restored_settings;
		Settings::IDToMaterialMap restored_materials;
		Ref<Settings> restored = Settings::sRestoreWithMaterials(wrapper, restored_settings, restored_materials).Get();
		Settings::OptimizationResults results;
		restored->Optimize(results);
		sHash(o, sSave(*restored)); } },
	{ "unusual", [](In &i, Out &o) {
		Ref<Settings> s = new Settings;
		int nx = i.Int(2, 4), nz = i.Int(2, 4);
		bool large = i.Int(0, 2) == 0;
		float spacing = i.Range(0.5f, 1) * (large? 3.0e15f : 1.0f);
		for (int z = 0; z < nz; ++z)
			for (int x = 0; x < nx; ++x)
			{
				int kind = i.Int(0, 3);
				float inv_mass = kind == 0? 0.0f : (kind == 1? i.Range(-2, -0.1f) : i.Range(0.1f, 2));
				s->mVertices.push_back(Settings::Vertex(Float3(x * spacing, 0, z * spacing), Float3(0, 0, 0), inv_mass));
			}
		for (int z = 0; z < nz - 1; ++z)
			for (int x = 0; x < nx - 1; ++x)
			{
				uint32 v = uint32(x + z * nx);
				s->AddFace(Settings::Face(v, v + nx, v + nx + 1));
				s->AddFace(Settings::Face(v, v + nx + 1, v + 1));
			}
		Settings::VertexAttributes a;
		a.mCompliance = i.Range(-0.01f, 0.01f);
		a.mShearCompliance = i.Range(-0.01f, 0.01f);
		a.mBendCompliance = i.Range(-0.01f, 0.01f);
		a.mLRAType = Settings::ELRAType(i.Int(0, 2));
		a.mLRAMaxDistanceMultiplier = i.Range(0.5f, 2);
		// The angle of a dihedral bend constraint overflows for large triangles
		Settings::EBendType bend = Settings::EBendType(i.Int(0, large? 1 : 2));
		s->CreateConstraints(&a, 1, bend, 0.1f);

		for (int r = 0; r < nx - 1; ++r)
		{
			Settings::RodStretchShear rod(uint32(r), uint32(r + 1), i.Range(-0.01f, 0.01f));
			s->mRodStretchShearConstraints.push_back(rod);
		}
		for (int r = 0; r < nx - 2; ++r)
			s->mRodBendTwistConstraints.push_back({ uint32(r), uint32(r + 1), i.Range(-0.01f, 0.01f) });
		s->CalculateRodProperties();
		// Rotations that are set by hand, which do not have a length of 1
		for (Settings::RodStretchShear &rod : s->mRodStretchShearConstraints)
		{
			float x = i.Range(-2, 2), y = i.Range(-2, 2), z = i.Range(-2, 2), w = i.Range(-2, 2);
			rod.mBishop = Quat(x, y, z, w);
		}

		// A free vertex that the closest kinematic vertices of LRA constraints do not have
		if (i.Int(0, 1) == 0)
			s->mVertices.push_back(Settings::Vertex(Float3(-1, 0, 0), Float3(0, 0, 0), 1));
		Settings::OptimizationResults results;
		s->Optimize(results);
		sHash(o, sSave(*s)); } },
	{ "normals", [](In &i, Out &o) {
		Ref<Settings> s = new Settings;
		for (int v = 0; v < 3; ++v)
		{
			s->mVertices.push_back(Settings::Vertex(Float3(float(v), float(v * v), 0)));
			s->mSkinnedConstraints.push_back(Settings::Skinned(uint32(v), 1, 1, 1));
		}
		for (int n = i.Int(254, 600); n > 0; --n)
			s->AddFace(Settings::Face(0, 1, 2));
		s->CalculateSkinnedConstraintNormals();
		for (const Settings::Skinned &k : s->mSkinnedConstraints)
			o(k.mNormalInfo);
		sHash(o, sSave(*s)); } },
});

static Register sSoftBodyStream("phys.soft_body_stream", {
	{ "lists", [](In &i, Out &o) {
		Ref<Settings> s = sLists(i);
		// The text is long, so not every record has it
		if (i.Int(0, 1) == 0)
			sBytes(o.mWords, sText(*s));
		for (int n = i.Int(0, 2); n > 0; --n)
			s->mSkinnedConstraintNormals.push_back(i.Bits());
		for (int n = i.Int(0, 2); n > 0; --n)
		{
			Settings::UpdateGroup g;
			g.mEdgeEndIndex = i.Bits(); g.mLRAEndIndex = i.Bits(); g.mRodStretchShearEndIndex = i.Bits(); g.mRodBendTwistEndIndex = i.Bits();
			g.mDihedralBendEndIndex = i.Bits(); g.mVolumeEndIndex = i.Bits(); g.mSkinnedEndIndex = i.Bits();
			s->mUpdateGroups.push_back(g);
		}
		// An input, because the Rust test restores it
		sBytes(i.mWords, sSave(*s)); } },
	{ "made", [](In &i, Out &o) {
		// Only the bytes of the settings are inputs; the numbers that made them are not
		In seed(i.Bits());
		Ref<Settings> s = sMade(seed, true);
		sBytes(i.mWords, sSave(*s));
		o(uint32(s->mVertices.size()), uint32(s->mUpdateGroups.size())); } },
	{ "materials", [](In &i, Out &o) {
		In seed(i.Bits());
		RefConst<PhysicsMaterial> material = new PhysicsMaterialSimple("Material", Color(i.Bits()));
		Ref<Settings> a = sMade(seed, false), b = sMade(seed, false);
		a->mMaterials = { material, nullptr };
		b->mMaterials = { new PhysicsMaterialSimple("Other", Color(i.Bits())), material };
		Settings::SharedSettingsToIDMap settings;
		Settings::MaterialToIDMap materials;
		sBytes(i.mWords, sBinary([&](StreamOut &s) {
			a->SaveWithMaterials(s, settings, materials);
			a->SaveWithMaterials(s, settings, materials);
			b->SaveWithMaterials(s, settings, materials); }));
		o(uint32(settings.size()), uint32(materials.size())); } },
	{ "creation", [](In &i, Out &o) {
		// Small shared settings; "lists" has all of them
		Ref<Settings> lists = new Settings;
		Float3 p = sFloat3(i), v = sFloat3(i);
		lists->mVertices.push_back(Settings::Vertex(p, v, sValue(i)));
		SoftBodyCreationSettings c;
		float x = i.Range(-1000, 1000), y = i.Range(-1000, 1000), z = i.Range(-1000, 1000);
		c.mPosition = RVec3(x, y, z);
		c.mRotation = i.Rot();
		c.mUserData = i.Bits();
		c.mUserData = c.mUserData << 32 | i.Bits();
		c.mObjectLayer = ObjectLayer(i.Int(0, 65535));
		c.mCollisionGroup.SetGroupID(i.Bits());
		c.mCollisionGroup.SetSubGroupID(i.Bits());
		if (i.Int(0, 1) == 0)
			c.mCollisionGroup.SetGroupFilter(new GroupFilterTable(uint(i.Int(0, 40))));
		c.mNumIterations = i.Bits();
		c.mLinearDamping = sValue(i);
		c.mMaxLinearVelocity = sValue(i);
		c.mRestitution = sValue(i);
		c.mFriction = sValue(i);
		c.mPressure = sValue(i);
		c.mGravityFactor = sValue(i);
		c.mVertexRadius = sValue(i);
		c.mUpdatePosition = i.Int(0, 1) != 0;
		c.mMakeRotationIdentity = i.Int(0, 1) != 0;
		c.mAllowSleeping = i.Int(0, 1) != 0;
		c.mFacesDoubleSided = i.Int(0, 1) != 0;
		c.mSettings = lists;
		if (i.Int(0, 1) == 0)
			sBytes(o.mWords, sText(c));

		In seed(i.Bits());
		Ref<Settings> made = sMade(seed, false);
		sBytes(i.mWords, sSave(*made));
		c.mSettings = made;
		sBytes(o.mWords, sBinary([&](StreamOut &s) { c.SaveBinaryState(s); }));
		Settings::SharedSettingsToIDMap settings;
		Settings::MaterialToIDMap materials;
		SoftBodyCreationSettings::GroupFilterToIDMap filters;
		sBytes(o.mWords, sBinary([&](StreamOut &s) {
			c.SaveWithChildren(s, &settings, &materials, &filters);
			c.SaveWithChildren(s, &settings, &materials, &filters);
			c.SaveWithChildren(s, nullptr, &materials, &filters);
			c.SaveWithChildren(s, &settings, nullptr, nullptr); })); } },
});
