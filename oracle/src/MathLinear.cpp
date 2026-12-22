// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Math/BVec16.h>
#include <Jolt/Math/DynMatrix.h>
#include <Jolt/Math/EigenValueSymmetric.h>
#include <Jolt/Math/HalfFloat.h>
#include <Jolt/Math/Matrix.h>

using namespace JPH::HalfFloatConversion;

template <uint R> static void sPushV(Out &o, const Vector<R> &inV)				{ for (uint r = 0; r < R; ++r) o(inV[r]); }
template <uint R, uint C> static void sPushM(Out &o, const Matrix<R, C> &inM)	{ for (uint c = 0; c < C; ++c) sPushV(o, inM.GetColumn(c)); }

template <uint R> static Vector<R> sVector(In &i)
{
	Vector<R> v;
	for (uint r = 0; r < R; ++r) v[r] = i.F();
	return v;
}

/// One in three matrices holds small integers, which are often singular
template <uint R, uint C> static Matrix<R, C> sMatrix(In &i)
{
	bool small = i.Int(0, 2) == 0;
	Matrix<R, C> m;
	for (uint c = 0; c < C; ++c)
		for (uint r = 0; r < R; ++r)
			m(r, c) = small? float(i.Int(-1, 1)) : i.F();
	return m;
}

template <uint N> static void sInverse(In &i, Out &o)
{
	Matrix<N, N> m = sMatrix<N, N>(i), inv = Matrix<N, N>::sZero();
	o(inv.SetInversed(m));
	sPushM(o, inv);
}

template <uint N, uint M> static void sGauss(In &i, Out &o)
{
	Matrix<N, N> a = sMatrix<N, N>(i);
	Matrix<N, M> b = sMatrix<N, M>(i);
	float tolerance = i.Int(0, 1) == 0? 1.0e-16f : 1.0e-2f;
	o(GaussianElimination(a, b, tolerance));
	sPushM(o, a);
	sPushM(o, b);
}

template <uint N> static void sEigen(Out &o, const Matrix<N, N> &inM)
{
	Matrix<N, N> vec = Matrix<N, N>::sIdentity();
	Vector<N> val;
	o(EigenValueSymmetric(inM, vec, val));
	sPushV(o, val);
	sPushM(o, vec);
}

/// B * B^T + I is symmetric and positive definite, so the assertions of the function hold
template <uint N> static void sEigenRandom(In &i, Out &o)
{
	Matrix<N, N> b;
	for (uint c = 0; c < N; ++c)
		for (uint r = 0; r < N; ++r)
			b(r, c) = i.Range(-3, 3);
	Matrix<N, N> m = b * b.Transposed() + Matrix<N, N>::sIdentity();
	sEigen(o, m);
}

/// FNV-1a over 32 bit words
struct Fnv
{
	void	operator () (uint32 inV)		{ mValue = (mValue ^ inV) * 0x01000193; }
	uint32	mValue = 0x811c9dc5;
};

static float sToFloat(uint32 inHalf)		{ return ToFloat(UVec4(inHalf, 0, 0, 0)).GetX(); }

static void sAllModes(Out &o, float inV)	{ o(uint32(FromFloat<ROUND_TO_NEG_INF>(inV)), uint32(FromFloat<ROUND_TO_POS_INF>(inV)), uint32(FromFloat<ROUND_TO_NEAREST>(inV))); }

static Register sBVec16("math.bvec16", {
	{ "all", [](In &i, Out &o) {
		UVec4 a = i.U4(), b = i.U4();
		BVec16 x, y;
		memcpy(&x, &a, 16); memcpy(&y, &b, 16);
		BVec16 r[] = { BVec16::sEquals(x, y), BVec16::sOr(x, y), BVec16::sXor(x, y), BVec16::sAnd(x, y), BVec16::sNot(x) };
		for (const BVec16 &v : r) { UVec4 u; memcpy(&u, &v, 16); o(u); }
		o(x.GetTrues(), x.TestAnyTrue(), x.TestAllTrue(), x == y); } },
});

static Register sHalf("math.half", {
	// The records walk through all 65536 half floats
	{ "to_float_all", [](In &i, Out &o) {
		static uint32 sBlock = 0;
		uint32 first = i.Int(int(sBlock % 32) * 2048, int(sBlock % 32) * 2048); ++sBlock;
		Fnv h;
		for (uint32 v = first; v < first + 2048; ++v)
			h(BitCast<uint32>(sToFloat(v)));
		o(h.mValue); } },
	// The records walk through every rounding boundary of both signs
	{ "boundaries", [](In &i, Out &o) {
		static uint32 sBlock = 0;
		uint32 first = i.Int(int(sBlock % 31) * 1024, int(sBlock % 31) * 1024); ++sBlock;
		Fnv h;
		for (uint32 v = first; v < first + 1024; ++v)
		{
			float a = sToFloat(v), b = v == 0x7bff? 65536.0f : sToFloat(v + 1);
			float middle = (a + b) * 0.5f;
			for (float f : { a, middle })
				for (int offset = -1; offset <= 1; ++offset)
					for (uint32 sign = 0; sign < 2; ++sign)
					{
						uint32 bits = BitCast<uint32>(f);
						if (bits == 0 && offset < 0) continue;
						float x = BitCast<float>((bits + offset) | (sign << 31));
						h(FromFloat<ROUND_TO_NEG_INF>(x)); h(FromFloat<ROUND_TO_POS_INF>(x)); h(FromFloat<ROUND_TO_NEAREST>(x));
					}
		}
		o(h.mValue); } },
	// NEON C++ does not keep the payload of a NaN as F16C does: those are compared on the reference only
	{ "from_float", [](In &i, Out &o) {
		bool exact = i.Int(cIsReference, cIsReference) != 0;
		uint32 raw = i.Bits();
		uint32 exponent = i.Int(0, 3) == 0? 255 : i.Int(95, 145);
		uint32 value = (raw & 0x807fffff) | (exponent << 23);
		for (uint32 v : { raw, value })
			if (exact || (v & 0x7fffffff) <= 0x7f800000)
				sAllModes(o, BitCast<float>(v)); } },
	{ "special", [](In &i, Out &o) {
		float v = i.F();
		sAllModes(o, v); } },
	{ "to_float", [](In &i, Out &o) { o(ToFloat(i.U4()).ReinterpretAsInt()); } },
});

static Register sMatrixModule("math.matrix", {
	{ "vector", [](In &i, Out &o) {
		Vector<5> a = sVector<5>(i), b = sVector<5>(i); float s = i.F();
		sPushV(o, a * s); sPushV(o, a / s); sPushV(o, a + b); sPushV(o, a - b); sPushV(o, -a); sPushV(o, a.Normalized());
		o(a.Dot(b), a.LengthSq(), a.Length(), a == b, a.IsZero(), a.IsNearZero(), a.IsClose(b), a.IsNormalized()); } },
	{ "multiply", [](In &i, Out &o) {
		Matrix<3, 5> a = sMatrix<3, 5>(i); Matrix<5, 4> b = sMatrix<5, 4>(i); Vector<5> v = sVector<5>(i);
		sPushM(o, a * b); sPushV(o, a * v); sPushM(o, a.Transposed()); } },
	{ "arithmetic", [](In &i, Out &o) {
		Matrix<3, 4> a = sMatrix<3, 4>(i), b = sMatrix<3, 4>(i); float s = i.F();
		sPushM(o, a * s); sPushM(o, a + b); sPushM(o, a - b); o(a == b, a.IsZero(), a.IsIdentity());
		sPushM(o, Matrix<3, 4>::sDiagonal(sVector<3>(i))); } },
	{ "inverse2", sInverse<2> },
	{ "inverse3", sInverse<3> },
	{ "inverse4", sInverse<4> },
	{ "inverse6", sInverse<6> },
});

static Register sGaussian("math.gaussian", {
	{ "g1x1", sGauss<1, 1> },
	{ "g2x3", sGauss<2, 3> },
	{ "g3x2", sGauss<3, 2> },
	{ "g4x4", sGauss<4, 4> },
	{ "g6x1", sGauss<6, 1> },
	{ "dynamic", [](In &i, Out &o) {
		uint n = i.Int(1, 7);
		bool small = i.Int(0, 2) == 0;
		DynMatrix a(n, n), b(n, 1);
		for (uint r = 0; r < n; ++r)
		{
			for (uint c = 0; c < n; ++c)
				a(r, c) = small? float(i.Int(-1, 1)) : i.F();
			b(r, 0) = i.F();
		}
		o(GaussianElimination(a, b));
		for (uint r = 0; r < n; ++r)
			o(b(r, 0)); } },
});

static Register sEigenModule("math.eigen", {
	// Rotated scales, as the inertia tensors of MassProperties; one in three scales has two or three equal values
	{ "inertia", [](In &i, Out &o) {
		Mat44 rotation = Mat44::sRotation(i.Rot());
		float x = i.Range(0.1f, 10), y = i.Int(0, 2) == 0? x : i.Range(0.1f, 10), z = i.Int(0, 2) == 0? y : i.Range(0.1f, 10);
		float unit = i.Int(0, 3) == 0? 1.0e6f : 1.0f;
		Mat44 tensor4 = rotation.Multiply3x3(Mat44::sScale(Vec3(x, y, z) * unit)).Multiply3x3RightTransposed(rotation);
		Matrix<3, 3> m;
		m.CopyPart(tensor4, 0, 0, 3, 3, 0, 0);
		sEigen(o, m); } },
	{ "diagonal", [](In &i, Out &o) {
		Matrix<3, 3> m = Matrix<3, 3>::sZero();
		for (uint r = 0; r < 3; ++r)
			m(r, r) = float(i.Int(-1, 2));
		sEigen(o, m); } },
	{ "n1", sEigenRandom<1> },
	{ "n2", sEigenRandom<2> },
	{ "n4", sEigenRandom<4> },
	{ "n6", sEigenRandom<6> },
	// NaN never converges
	{ "failure", [](In &i, Out &o) {
		Matrix<3, 3> m = Matrix<3, 3>::sZero();
		for (uint r = 0; r < 3; ++r)
			m(r, r) = i.Range(-3, 3);
		m(0, 1) = m(1, 0) = NAN;
		m(0, 2) = m(2, 0) = i.Range(-3, 3);
		sEigen(o, m); } },
});
