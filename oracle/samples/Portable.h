// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

// The precompiled header of all samples. It replaces what each standard library does in its own way: the default random
// engine, the distributions, `shuffle`, `exp` and `pow`. All headers of the standard library come first, because of the
// macros.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <ostream>
#include <random>
#include <shared_mutex>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

// In `std`, because some samples write `std::shuffle`
namespace std {

/// `Random::range` of rustyjolt-testkit
template <class T>
struct PortableUniformReal
{
	static_assert(is_same_v<T, float>);
	float				mMin = 0.0f, mMax = 1.0f;

						PortableUniformReal(float inMin, float inMax) : mMin(inMin), mMax(inMax) { }
	float				operator () (mt19937 &ioRandom) const { return (mMax - mMin) * (float(uint32_t(ioRandom())) / 4294967296.0f) + mMin; }
};

/// `min + bits % (max - min + 1)`
template <class T>
struct PortableUniformInt
{
	T					mMin, mMax;

						PortableUniformInt(T inMin, T inMax) : mMin(inMin), mMax(inMax) { }
	T					operator () (mt19937 &ioRandom) const { return T(mMin + T(uint32_t(ioRandom()) % uint32_t(mMax - mMin + 1))); }
};

/// From the last element to the second: swap with element `bits % (index + 1)`
template <class Iterator>
void PortableShuffle(Iterator inBegin, Iterator inEnd, mt19937 &ioRandom)
{
	for (auto i = inEnd - inBegin - 1; i > 0; --i)
		swap(inBegin[i], inBegin[uint32_t(ioRandom()) % uint32_t(i + 1)]);
}

/// e^x with only `+`, `*`, `/` and `floor`, for |x| < 700
inline double PortableExp(double inX)
{
	double k = floor(inX / 0.693147180559945309417 + 0.5);
	double r = inX - k * 0.693147180559945309417;
	double sum = 1.0;
	for (int i = 16; i > 0; --i)
		sum = 1.0 + sum * r / i;
	return ldexp(sum, int(k));
}

/// x^y for x > 0
inline float PortablePow(float inX, float inY)
{
	int exponent;
	double m = frexp(double(inX), &exponent); // [0.5, 1)
	double s = (m - 1.0) / (m + 1.0), s2 = s * s;
	double sum = 0.0;
	for (int i = 41; i > 0; i -= 2)
		sum = sum * s2 + 1.0 / i;
	return float(PortableExp(double(inY) * (2.0 * s * sum + exponent * 0.693147180559945309417)));
}

inline float PortableExp(float inX) { return float(PortableExp(double(inX))); }

} // std

#define default_random_engine mt19937
#define uniform_real_distribution PortableUniformReal
#define uniform_int_distribution PortableUniformInt
#define shuffle PortableShuffle

#include <Samples.h>

// The arguments of the samples are `float`
#define exp(x) PortableExp(float(x))
#define pow(x, y) PortablePow(float(x), float(y))
