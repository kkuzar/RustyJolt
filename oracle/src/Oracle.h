// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Math/DMat44.h>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace JPH;

// One golden record is a list of input words and a list of output words. Floats are stored as bits, doubles as two
// words (low word first). A NaN is stored as the canonical NaN because its payload differs per CPU.
using Words = std::vector<uint32>;

inline void sPush(Words &w, uint32 v)	{ w.push_back(v); }
inline void sPush(Words &w, uint64 v)	{ w.push_back(uint32(v)); w.push_back(uint32(v >> 32)); }
inline void sPush(Words &w, int v)		{ w.push_back(uint32(v)); }
inline void sPush(Words &w, bool v)		{ w.push_back(v); }
inline void sPush(Words &w, float v)	{ w.push_back(v != v? 0x7fc00000U : BitCast<uint32>(v)); }
inline void sPush(Words &w, double v)	{ sPush(w, v != v? uint64(0x7ff8000000000000ULL) : BitCast<uint64>(v)); }
inline void sPush(Words &w, Vec3Arg v)	{ for (int i = 0; i < 3; ++i) sPush(w, v[i]); }
inline void sPush(Words &w, Vec4Arg v)	{ for (int i = 0; i < 4; ++i) sPush(w, v[i]); }
inline void sPush(Words &w, UVec4Arg v)	{ for (int i = 0; i < 4; ++i) sPush(w, v[i]); }
inline void sPush(Words &w, QuatArg v)	{ sPush(w, v.GetXYZW()); }
inline void sPush(Words &w, DVec3Arg v)	{ for (int i = 0; i < 3; ++i) sPush(w, v[i]); }
inline void sPush(Words &w, Mat44Arg v)	{ for (int i = 0; i < 4; ++i) sPush(w, v.GetColumn4(i)); }
inline void sPush(Words &w, DMat44Arg v) { for (int i = 0; i < 3; ++i) sPush(w, v.GetColumn4(i)); sPush(w, v.GetTranslation()); }

/// The saved state of a constraint, a bool and then words, with one NaN for each NaN as above: the compiler and the CPU decide
/// the sign of a NaN. `canonical_state` in Rust.
inline std::string sCanonicalState(std::string ioState)
{
	for (size_t i = 1; i + sizeof(float) <= ioState.size(); i += sizeof(float))
	{
		float f;
		memcpy(&f, &ioState[i], sizeof(float));
		uint32 nan = 0x7fc00000U;
		if (f != f)
			memcpy(&ioState[i], &nan, sizeof(float));
	}
	return ioState;
}

// Rust follows the SSE4.1 code. There every input is allowed; elsewhere the inputs for which NEON differs are left out.
#ifdef JPH_USE_SSE4_1
inline constexpr bool cIsReference = true;
#elif defined(JPH_CPU_X86)
	#error The reference needs SSE4.1
#else
inline constexpr bool cIsReference = false;
#endif

/// Draws random inputs and records them, so that the Rust side reads the same values in the same order.
class In
{
public:
	explicit	In(uint32 inSeed)					: mRandom(inSeed) { }

	uint32		Bits()								{ return Rec(uint32(mRandom())); }
	int			Int(int inMin, int inMax)			{ return Rec(inMin + int(mRandom() % uint32(inMax - inMin + 1))); }
	float		Range(float inMin, float inMax)		{ return Rec(RawRange(inMin, inMax)); }
	double		RangeD(double inMin, double inMax)	{ return Rec(inMin + (inMax - inMin) * RawUnitD()); }

	/// Any finite float: mostly ordinary values, often zeros, ones, ties, denormals and extremes
	float		F()									{ return Rec(RawF()); }
	double		D()									{ return Rec(mRandom() % 4 == 0? double(RawF()) : 1000.0 * (2.0 * RawUnitD() - 1.0)); }
	Vec3		V3()								{ float x = RawF(), y = RawF(), z = RawF(); return Rec(Vec3(x, y, z)); }
	Vec4		V4()								{ float x = RawF(), y = RawF(), z = RawF(), w = RawF(); return Rec(Vec4(x, y, z, w)); }
	UVec4		U4()								{ uint32 x = RawU(), y = RawU(), z = RawU(), w = RawU(); return Rec(UVec4(x, y, z, w)); }
	DVec3		D3()								{ double x = D0(), y = D0(), z = D0(); return Rec(DVec3(x, y, z)); }
	Vec3		V3(float inMin, float inMax)		{ float x = RawRange(inMin, inMax), y = RawRange(inMin, inMax), z = RawRange(inMin, inMax); return Rec(Vec3(x, y, z)); }
	Vec4		V4(float inMin, float inMax)		{ float x = RawRange(inMin, inMax), y = RawRange(inMin, inMax), z = RawRange(inMin, inMax), w = RawRange(inMin, inMax); return Rec(Vec4(x, y, z, w)); }

	/// As the functions above, but each component is drawn again until inAccept returns true. This is for the functions
	/// whose result on NEON differs from SSE4.1, the code that Rust follows, see the constants below this class.
	template <class P> float	F(P inAccept)		{ return Rec(RawF(inAccept)); }
	template <class P> Vec3		V3(P inAccept)		{ float x = RawF(inAccept), y = RawF(inAccept), z = RawF(inAccept); return Rec(Vec3(x, y, z)); }
	template <class P> Vec4		V4(P inAccept)		{ float x = RawF(inAccept), y = RawF(inAccept), z = RawF(inAccept), w = RawF(inAccept); return Rec(Vec4(x, y, z, w)); }
	template <class P> DVec3	D3(P inAccept)
	{
		auto draw = [&]() { double v; do v = D0(); while (!cIsReference && !inAccept(v)); return v; };
		double x = draw(), y = draw(), z = draw();
		return Rec(DVec3(x, y, z));
	}

	/// 4 words, on NEON with a clear highest bit
	UVec4		U4Positive()						{ int s = cIsReference? 0 : 1; uint32 x = RawU() >> s, y = RawU() >> s, z = RawU() >> s, w = RawU() >> s; return Rec(UVec4(x, y, z, w)); }

	/// A unit vector; one in four is an axis
	Vec3		Dir()								{ return Rec(RawDir()); }

	/// A unit quaternion; one in eight is the identity
	Quat		Rot()
	{
		if (mRandom() % 8 == 0)
			return Rec(Quat::sIdentity());
		for (;;)
		{
			float x = RawRange(-1, 1), y = RawRange(-1, 1), z = RawRange(-1, 1), w = RawRange(-1, 1);
			Quat q(x, y, z, w);
			if (q.LengthSq() > 0.01f)
				return Rec(q.Normalized());
		}
	}

	/// A rotation with a translation
	Mat44		Transform(float inRange)			{ Quat q = Rot(); return Mat44::sRotationTranslation(q, V3(-inRange, inRange)); }

	Words		mWords;

private:
	template <class T> T Rec(T inV)					{ sPush(mWords, inV); return inV; }

	float		RawRange(float inMin, float inMax)	{ return inMin + (inMax - inMin) * (float(mRandom() >> 8) * 0x1p-24f); }
	double		RawUnitD()							{ uint64 high = mRandom(); return double((high << 21) ^ mRandom()) * 0x1p-53; }
	double		D0()
	{
		uint32 r = mRandom();
		if (cIsReference && r % 4 == 1) // Also values that do not fit in a float
			return (r & 16? 1.0 : -1.0) * ldexp(1.0 + RawUnitD(), int(r >> 8) % 300 - 150);
		return r % 4 == 0? double(RawF()) : 1000.0 * (2.0 * RawUnitD() - 1.0);
	}

	float		RawF()
	{
		static const float cSpecial[] = { 0.0f, -0.0f, 1.0f, -1.0f, 0.5f, -0.5f, 2.0f, FLT_MIN, -FLT_MIN, 0.5f * FLT_MIN, 1.0e-20f, -1.0e-20f, 1.0e10f, -1.0e10f, FLT_EPSILON, 1.0f + FLT_EPSILON,
			// Only on the reference
			NAN, INFINITY, -INFINITY, 3.0e9f, -3.0e9f, 2147483648.0f, -2147483648.0f, 1.0e15f, FLT_MAX, -FLT_MAX, 1.0e-45f, -1.0e-45f, 1.0e19f };
		constexpr size_t cNumSpecial = cIsReference? std::size(cSpecial) : 16;
		uint32 r = mRandom();
		switch (r & 3)
		{
		case 0:		return cSpecial[(r >> 2) % cNumSpecial];
		case 1:		return RawRange(-1000.0f, 1000.0f);
		default:	return RawRange(-1.0f, 1.0f);
		}
	}

	template <class P> float RawF(P inAccept)		{ float v; do v = RawF(); while (!cIsReference && !inAccept(v)); return v; }

	uint32		RawU()
	{
		static const uint32 cSpecial[] = { 0, 1, 0x7fffffffU, 0x80000000U, 0xffffffffU, 0xff };
		uint32 r = mRandom();
		return (r & 3) == 0? cSpecial[(r >> 2) % std::size(cSpecial)] : uint32(mRandom());
	}

	Vec3		RawDir()
	{
		static const Vec3 cAxis[] = { Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(0, -1, 0), Vec3(0, 0, 1), Vec3(0, 0, -1) };
		uint32 r = mRandom();
		if ((r & 3) == 0)
			return cAxis[(r >> 2) % 6];
		for (;;)
		{
			float x = RawRange(-1, 1), y = RawRange(-1, 1), z = RawRange(-1, 1);
			Vec3 v(x, y, z);
			if (v.LengthSq() > 0.01f)
				return v.Normalized();
		}
	}

	std::mt19937 mRandom;
};

/// min, max, clamp and abs: when 0 and -0 are compared, SSE returns the second operand but NEON orders -0 before 0.
inline constexpr auto cNoNegativeZero = [](auto inV) { return inV != 0 || !std::signbit(inV); };

/// Angles: the quadrant must fit in an int, because SSE converts it as signed and NEON as unsigned.
inline constexpr auto cAngle = [](float inV) { return abs(inV) < 1.0e9f; };

/// A source of random bits for the sRandom functions
struct RandomBits
{
	uint32		operator () ()						{ return mIn.Bits(); }
	static constexpr uint32 min()					{ return 0; }
	static constexpr uint32 max()					{ return ~uint32(0); }

	In &		mIn;
};

/// Collects the results of one record
class Out
{
public:
	template <class... T> Out & operator () (const T &... inV) { (sPush(mWords, inV), ...); return *this; }

	Words		mWords;
};

using Function = std::function<void(In &, Out &)>;

/// module name -> functions in order of registration
std::map<std::string, std::vector<std::pair<std::string, Function>>> &GetModules();

struct Register
{
				Register(const char *inModule, std::initializer_list<std::pair<std::string, Function>> inFunctions)
	{
		auto &f = GetModules()[inModule];
		f.insert(f.end(), inFunctions.begin(), inFunctions.end());
	}
};
