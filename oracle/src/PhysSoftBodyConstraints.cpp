// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
// The list of the skinned normals is private
#define private public
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#undef private

// The settings are made with a generator of their own, which is seeded from one recorded word. Each value that C++ gets
// is recorded, so the Rust side builds the same settings.

namespace {

using Settings = SoftBodySharedSettings;

struct Random
{
	explicit		Random(In &ioIn) : mIn(ioIn), mRandom(ioIn.Bits()) { }

	int				Int(int inMin, int inMax)				{ return inMin + int(mRandom() % uint32(inMax - inMin + 1)); }
	bool			OneIn(int inN)							{ return Int(1, inN) == 1; }
	float			Range(float inMin, float inMax)			{ return inMin + (inMax - inMin) * (float(mRandom() >> 8) * 0x1p-24f); }
	/// One draw per statement: C++ does not say in which order the arguments of a call are evaluated
	Vec3			Box(float inRange)						{ float x = Range(-inRange, inRange), y = Range(-inRange, inRange), z = Range(-inRange, inRange); return Vec3(x, y, z); }
	Quat			Rotation()								{ Vec3 v = Box(1); float w = Range(0.1f, 1); return Quat(v.GetX(), v.GetY(), v.GetZ(), w).Normalized(); }
	template <class T> T Put(T inV)							{ sPush(mIn.mWords, inV); return inV; }

	/// Inverse masses: in some records none or all are kinematic
	void			Vertices(Settings &ioSettings, const std::vector<Vec3> &inPositions)
	{
		int kinematic = Int(0, 5) == 0? 0 : Int(0, 9) == 0? 100 : Int(1, 50);
		Put(uint32(inPositions.size()));
		for (Vec3 p : inPositions)
		{
			float inv_mass = Int(1, 100) <= kinematic? (OneIn(2)? -0.0f : 0.0f) : (OneIn(3)? Range(0.01f, 5.0f) : 1.0f);
			Float3 f;
			Put(p).StoreFloat3(&f);
			ioSettings.mVertices.push_back(Settings::Vertex(f, Float3(0, 0, 0), Put(inv_mass)));
		}
	}

	/// Distinct points of a lattice, so that no edge or rod has length 0. It has many equal distances and lines.
	std::vector<Vec3> Lattice(int inNum)
	{
		float scale = OneIn(4)? 1.0e-3f : OneIn(4)? 1000.0f : Range(0.1f, 2.0f);
		int size_y = OneIn(4)? 1 : 4, size_z = OneIn(3)? 1 : 4;
		float jitter = OneIn(2)? 0.0f : OneIn(3)? 1.0e-6f : 0.3f;
		std::vector<Vec3> result;
		std::vector<bool> used(64 * size_y * size_z);
		while (int(result.size()) < inNum)
		{
			int wrap = OneIn(2)? 64 : 8;
			int x = Int(0, 63) % wrap, y = Int(0, size_y - 1), z = Int(0, size_z - 1);
			int key = x + 64 * (y + size_y * z);
			if (used[key])
				continue;
			used[key] = true;
			Vec3 offset = Box(jitter);
			result.push_back(scale * (Vec3(float(x), float(y), float(z)) + offset));
		}
		return result;
	}

	/// inNum different indices below inSize
	void			Distinct(uint32 *outIdx, int inNum, int inSize)
	{
		for (int i = 0; i < inNum; )
		{
			outIdx[i] = uint32(Int(0, inSize - 1));
			if (std::find(outIdx, outIdx + i, outIdx[i]) == outIdx + i)
				++i;
		}
		for (int i = 0; i < inNum; ++i)
			Put(outIdx[i]);
	}

	In &			mIn;
	std::mt19937	mRandom;
};

/// A grid of quads with folds and shears close to the angle tolerance, or a cloud of points with random faces
void sMesh(Random &r, Settings &ioSettings, float inTolerance)
{
	std::vector<Vec3> positions;
	std::vector<std::array<uint32, 3>> faces;
	if (r.OneIn(2))
	{
		int nx = r.Int(2, 6), nz = r.Int(2, 6);
		static const float cFactor[] = { 0.0f, 0.99f, 0.99999f, 1.0f, 1.00001f, 1.01f, 3.0f, -1.0f };
		float fold = Tan(min(inTolerance, 1.5f)) * cFactor[r.Int(0, 7)];
		float shear = Sin(inTolerance) * cFactor[r.Int(0, 7)];
		int fold_at = r.Int(0, nx - 1);
		float height = r.OneIn(4)? 0.2f : 0.0f;
		for (int z = 0; z < nz; ++z)
			for (int x = 0; x < nx; ++x)
				positions.push_back(Vec3(x + shear * z, fold * max(x - fold_at, 0) + r.Range(-height, height), float(z)));
		for (int z = 0; z < nz - 1; ++z)
			for (int x = 0; x < nx - 1; ++x)
			{
				uint32 a = x + z * nx, b = a + 1, c = a + nx, d = c + 1;
				if (r.OneIn(2))
				{
					faces.push_back({ a, c, d });
					faces.push_back({ a, d, b });
				}
				else
				{
					faces.push_back({ a, c, b });
					faces.push_back({ b, c, d });
				}
			}
	}
	else
	{
		int num = r.Int(3, 14);
		positions = r.Lattice(num);
		for (int f = r.Int(0, 30); f > 0; --f)
		{
			std::array<uint32, 3> face;
			do
				face = { uint32(r.Int(0, num - 1)), uint32(r.Int(0, num - 1)), uint32(r.Int(0, num - 1)) };
			while (face[0] == face[1] || face[0] == face[2] || face[1] == face[2]);
			faces.push_back(face);
		}
	}

	// Faces back to back, and edges with 3 and more faces
	for (int extra = faces.empty() || r.OneIn(2)? 0 : r.Int(1, 5); extra > 0; --extra)
	{
		std::array<uint32, 3> face = faces[r.Int(0, int(faces.size()) - 1)];
		if (r.OneIn(2))
			std::swap(face[0], face[1]);
		else if (!r.OneIn(3))
		{
			uint32 other = uint32(r.Int(0, int(positions.size()) - 1));
			if (other != face[0] && other != face[1])
				face[2] = other;
		}
		faces.push_back(face);
	}

	r.Vertices(ioSettings, positions);
	r.Put(uint32(faces.size()));
	for (const std::array<uint32, 3> &f : faces)
	{
		for (uint32 v : f)
			r.Put(v);
		ioSettings.mFaces.push_back(Settings::Face(f[0], f[1], f[2]));
	}
}

void sPutConstraints(Out &o, const Settings &inSettings)
{
	o(uint32(inSettings.mEdgeConstraints.size()));
	for (const Settings::Edge &e : inSettings.mEdgeConstraints)
		o(e.mVertex[0], e.mVertex[1], e.mRestLength, e.mCompliance);
	o(uint32(inSettings.mDihedralBendConstraints.size()));
	for (const Settings::DihedralBend &b : inSettings.mDihedralBendConstraints)
		o(b.mVertex[0], b.mVertex[1], b.mVertex[2], b.mVertex[3], b.mCompliance, b.mInitialAngle);
	o(uint32(inSettings.mLRAConstraints.size()));
	for (const Settings::LRA &l : inSettings.mLRAConstraints)
		o(l.mVertex[0], l.mVertex[1], l.mMaxDistance);
}

/// Records the attributes and runs CreateConstraints. A second call keeps the bend and LRA constraints and the closest
/// kinematic vertices, also when the positions change.
void sRun(Random &r, Out &o, Settings &ioSettings, const std::vector<Settings::VertexAttributes> &inAttributes, float inTolerance, int inCalls, float inScale)
{
	r.Put(uint32(inAttributes.size()));
	for (const Settings::VertexAttributes &a : inAttributes)
	{
		r.Put(a.mCompliance);
		r.Put(a.mShearCompliance);
		r.Put(a.mBendCompliance);
		r.Put(int(a.mLRAType));
		r.Put(a.mLRAMaxDistanceMultiplier);
	}
	Settings::EBendType bend_type = Settings::EBendType(r.Put(r.Int(0, 2)));
	r.Put(inCalls);
	r.Put(inScale);
	for (int call = 0; call < inCalls; ++call)
	{
		ioSettings.CreateConstraints(inAttributes.data(), uint(inAttributes.size()), bend_type, inTolerance);
		sPutConstraints(o, ioSettings);
		for (Settings::Vertex &v : ioSettings.mVertices)
			(inScale * Vec3(v.mPosition)).StoreFloat3(&v.mPosition);
	}
}

void sCreate(In &i, Out &o)
{
	Random r(i);
	Settings settings;
	float tolerance = r.Put(r.OneIn(3)? r.Range(0.0f, 1.6f) : r.OneIn(3)? 0.0f : DegreesToRadians(8.0f));
	sMesh(r, settings, tolerance);
	int num_vertices = int(settings.mVertices.size());

	// Rods connect vertices for the LRA constraints
	int num_rods = r.Put(r.OneIn(2)? 0 : r.Int(1, 4));
	for (int rod = 0; rod < num_rods; ++rod)
	{
		uint32 v[2];
		r.Distinct(v, 2, num_vertices);
		settings.mRodStretchShearConstraints.push_back(Settings::RodStretchShear(v[0], v[1]));
	}

	// The list can be shorter or longer than the vertices
	std::vector<Settings::VertexAttributes> attributes(r.OneIn(2)? r.Int(1, 3) : r.Int(1, num_vertices + 2));
	bool one_lra = r.OneIn(2);
	int lra = r.Int(0, 2);
	auto compliance = [&r]() { return r.OneIn(8)? FLT_MAX : r.OneIn(2)? 0.0f : r.Range(0.0f, 1.0f); };
	for (Settings::VertexAttributes &a : attributes)
	{
		a.mCompliance = compliance();
		a.mShearCompliance = compliance();
		a.mBendCompliance = compliance();
		a.mLRAType = Settings::ELRAType(one_lra? lra : r.Int(0, 2));
		a.mLRAMaxDistanceMultiplier = r.OneIn(2)? 1.0f : r.Range(0.0f, 2.0f);
	}
	int calls = r.OneIn(2)? 2 : 1;
	float scale = r.OneIn(2)? 1.0f : r.Range(0.5f, 2.0f);
	sRun(r, o, settings, attributes, tolerance, calls, scale);
}

/// A regular grid of rods with several kinematic vertices, so that many of them are equally close
void sTies(In &i, Out &o)
{
	Random r(i);
	Settings settings;
	float tolerance = r.Put(0.0f);
	int nx = r.Int(3, 7), nz = r.Int(1, 5);
	std::vector<std::array<uint32, 2>> rods;
	for (int z = 0; z < nz; ++z)
		for (int x = 0; x < nx; ++x)
		{
			uint32 v = x + z * nx;
			if (x + 1 < nx)
				rods.push_back({ v, v + 1 });
			if (z + 1 < nz)
				rods.push_back({ v, v + nx });
		}
	// Not std::shuffle: each standard library has another order
	for (int i = int(rods.size()) - 1; i > 0; --i)
		std::swap(rods[i], rods[r.Int(0, i)]);
	r.Put(uint32(nx * nz));
	for (int v = 0; v < nx * nz; ++v)
	{
		Float3 p(0.25f * (v % nx), 0, 0.25f * (v / nx));
		float inv_mass = r.OneIn(4)? 0.0f : 1.0f;
		r.Put(Vec3(p));
		settings.mVertices.push_back(Settings::Vertex(p, Float3(0, 0, 0), r.Put(inv_mass)));
	}
	r.Put(0); // No faces
	r.Put(uint32(rods.size()));
	for (const std::array<uint32, 2> &rod : rods)
	{
		r.Put(rod[0]);
		r.Put(rod[1]);
		settings.mRodStretchShearConstraints.push_back(Settings::RodStretchShear(rod[0], rod[1]));
	}
	Settings::VertexAttributes attributes;
	attributes.mLRAType = Settings::ELRAType(r.Int(1, 2));
	sRun(r, o, settings, { attributes }, tolerance, 1, 1.0f);
}

/// Two triangles of which the fold, or the angle of the quad, is the angle tolerance up to a few bits
void sBoundary(In &i, Out &o)
{
	Random r(i);
	Settings settings;
	r.Put(0.0f); // The tolerance, see below
	bool fold = r.OneIn(2);
	float angle = r.Range(0.05f, 0.7f);
	Quat rotation = r.Rotation();
	float a = r.Range(0.5f, 2.0f), b = r.Range(0.5f, 2.0f);
	// The shared edge is 0 - 1, from the corner 0 the sides of the quad go to 2 and 3
	Vec3 p[4] = { Vec3::sZero(), Vec3::sZero(), Vec3(a, 0, 0), Vec3(0, 0, b) };
	if (fold)
		p[3] = Vec3(0, b * Sin(angle), b * Cos(angle));
	else
		p[3] = Vec3(b * Sin(angle), 0, b * Cos(angle));
	p[1] = p[2] + p[3];
	for (Vec3 &v : p)
		v = rotation * v;

	r.Put(4);
	for (Vec3 v : p)
	{
		Float3 f;
		r.Put(v).StoreFloat3(&f);
		settings.mVertices.push_back(Settings::Vertex(f, Float3(0, 0, 0), r.Put(1.0f)));
	}
	r.Put(2);
	for (std::array<uint32, 3> f : { std::array<uint32, 3> { 0, 2, 1 }, std::array<uint32, 3> { 0, 1, 3 } })
	{
		for (uint32 v : f)
			r.Put(v);
		settings.mFaces.push_back(Settings::Face(f[0], f[1], f[2]));
	}
	r.Put(0); // No rods

	// The first tolerance that gives the shear edge, or the last one before it
	uint32 low = 0, high = BitCast<uint32>(1.5f);
	while (high - low > 1)
	{
		uint32 middle = (low + high) / 2;
		Settings copy;
		copy.mVertices = settings.mVertices;
		copy.mFaces = settings.mFaces;
		Settings::VertexAttributes attributes;
		copy.CreateConstraints(&attributes, 1, Settings::EBendType::Distance, BitCast<float>(middle));
		(copy.mEdgeConstraints.size() > 5? high : low) = middle;
	}
	float tolerance = BitCast<float>(high - uint32(r.Int(0, 1)));
	// The tolerance is the first input, but it is known only now
	i.mWords[1] = BitCast<uint32>(tolerance);
	sRun(r, o, settings, { Settings::VertexAttributes() }, tolerance, 1, 1.0f);
}

/// The functions that only set values of given constraints
void sLengths(In &i, Out &o)
{
	Random r(i);
	Settings settings;
	int num = r.Int(4, 12);
	r.Vertices(settings, r.Lattice(num));
	for (int c = r.Put(r.Int(0, 6)); c > 0; --c)
	{
		uint32 v[2];
		r.Distinct(v, 2, num);
		settings.mEdgeConstraints.push_back(Settings::Edge(v[0], v[1]));
	}
	for (int c = r.Put(r.Int(0, 6)); c > 0; --c)
	{
		uint32 v[2];
		r.Distinct(v, 2, num);
		settings.mLRAConstraints.push_back(Settings::LRA(v[0], v[1], 0.0f));
	}
	for (int c = r.Put(r.Int(0, 6)); c > 0; --c)
	{
		uint32 v[4];
		r.Distinct(v, 4, num);
		settings.mDihedralBendConstraints.push_back(Settings::DihedralBend(v[0], v[1], v[2], v[3]));
	}
	for (int c = r.Put(r.Int(0, 6)); c > 0; --c)
	{
		uint32 v[4];
		r.Distinct(v, 4, num);
		settings.mVolumeConstraints.push_back(Settings::Volume(v[0], v[1], v[2], v[3]));
	}
	float multiplier = r.Put(r.Range(0.1f, 3.0f));
	settings.CalculateEdgeLengths();
	settings.CalculateLRALengths(multiplier);
	settings.CalculateBendConstraintConstants();
	settings.CalculateVolumeConstraintVolumes();
	sPutConstraints(o, settings);
	for (const Settings::Volume &v : settings.mVolumeConstraints)
		o(v.mSixRestVolume);
}

/// Chains, trees and loops of rods, in any direction
void sRods(In &i, Out &o)
{
	Random r(i);
	Settings settings;
	int num = r.Int(2, 12);
	std::vector<Vec3> positions;
	if (r.OneIn(3))
	{
		// A line that goes forwards and back, exactly straight or nearly
		Vec3 direction = Vec3::sAxisX();
		if (r.OneIn(2))
			direction = (r.Box(1) + Vec3(0, 0, 1.1f)).Normalized();
		float jitter = r.OneIn(2)? 0.0f : 2.0e-6f;
		for (int v = 0; v < num; ++v)
			positions.push_back(float(v) * direction + r.Box(jitter));
	}
	else
		positions = r.Lattice(num);
	r.Vertices(settings, positions);

	bool chain = r.OneIn(2);
	int num_rods = r.Put(chain? num - 1 : r.Int(1, 12));
	for (int rod = 0; rod < num_rods; ++rod)
	{
		uint32 v[2];
		if (chain)
		{
			v[0] = rod;
			v[1] = rod + 1;
			if (r.OneIn(3))
				std::swap(v[0], v[1]);
			r.Put(v[0]);
			r.Put(v[1]);
		}
		else
			r.Distinct(v, 2, num);
		Settings::RodStretchShear s(v[0], v[1]);
		// Some rods have a frame already
		if (r.Put(r.OneIn(8)? 1 : 0) != 0)
		{
			s.mBishop = r.Put(r.Rotation());
		}
		settings.mRodStretchShearConstraints.push_back(s);
	}

	int num_bends = num_rods < 2? 0 : r.OneIn(3)? r.Int(0, 14) : num_rods - 1;
	bool tree = r.OneIn(2);
	r.Put(uint32(num_bends));
	for (int b = 0; b < num_bends; ++b)
	{
		uint32 rod[2];
		if (chain && tree && b + 1 < num_rods)
		{
			rod[0] = r.Put(uint32(b));
			rod[1] = r.Put(uint32(b + 1));
		}
		else
			r.Distinct(rod, 2, num_rods);
		settings.mRodBendTwistConstraints.push_back(Settings::RodBendTwist(rod[0], rod[1]));
	}

	for (int call = 0; call < 2; ++call)
	{
		settings.CalculateRodProperties();
		for (const Settings::RodStretchShear &s : settings.mRodStretchShearConstraints)
			o(s.mVertex[0], s.mVertex[1], s.mLength, s.mInvMass, s.mBishop);
		for (const Settings::RodBendTwist &b : settings.mRodBendTwistConstraints)
			o(b.mOmega0);
	}
}

void sNormals(In &i, Out &o)
{
	Random r(i);
	Settings settings;
	int num = r.Int(3, 10);
	for (int f = r.Put(r.Int(0, 20)); f > 0; --f)
	{
		// A face can have a vertex twice
		uint32 v[3];
		if (r.OneIn(4))
			for (uint32 &corner : v)
				corner = r.Put(uint32(r.Int(0, 2)));
		else
			r.Distinct(v, 3, num);
		settings.mFaces.push_back(Settings::Face(v[0], v[1], v[2]));
	}
	// A vertex can be skinned twice, or not at all
	bool all = r.OneIn(2);
	for (int s = 0, n = r.Put(all? num : r.Int(0, 12)); s < n; ++s)
		settings.mSkinnedConstraints.push_back(Settings::Skinned(r.Put(uint32(all? s : r.Int(0, num))), 1, 1, 1));
	settings.mVertices.resize(num + 1);

	for (int call = 0; call < 2; ++call)
	{
		settings.CalculateSkinnedConstraintNormals();
		o(uint32(settings.mSkinnedConstraintNormals.size()));
		for (uint32 n : settings.mSkinnedConstraintNormals)
			o(n);
		for (const Settings::Skinned &s : settings.mSkinnedConstraints)
			o(s.mNormalInfo);
		settings.mFaces.resize(settings.mFaces.size() / 2);
	}
}

Register sConstraints("phys.soft_body_constraints", { { "create", sCreate }, { "ties", sTies }, { "boundary", sBoundary }, { "lengths", sLengths }, { "rods", sRods } });
Register sSkinnedNormals("phys.soft_body_skinned_normals", { { "normals", sNormals } });

}
