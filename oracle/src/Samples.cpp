// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// What the C++ samples get from their framework: the functions of oracle/samples/Portable.h and the noise
#include "../samples/Portable.h"
#include "Oracle.h"
#include <External/Perlin.cpp>

namespace {

void sIntegers(In &i, Out &o)
{
	mt19937 random(i.Bits());
	int min = i.Int(-1000, 1000), max = i.Int(min, min + 2000);
	uniform_int_distribution<int> distribution(min, max);
	for (int n = 0; n < 8; ++n)
		o(distribution(random));
	Array<int> list;
	for (int n = i.Int(0, 20); n > 0; --n)
		list.push_back(n);
	shuffle(list.begin(), list.end(), random);
	for (int v : list)
		o(v);
	o(uint32(random()));
}

void sExpPow(In &i, Out &o)
{
	float x = i.Range(-80.0f, 80.0f), y = i.Range(-3.0f, 3.0f), z = i.Range(1.0e-3f, 1000.0f);
	o(exp(x), exp(y), pow(z, y), pow(1.0f, x), exp(0.0f));
}

void sNoise(In &i, Out &o)
{
	float x = i.Range(-300.0f, 300.0f), y = i.Range(-300.0f, 300.0f), z = i.Range(-300.0f, 300.0f);
	int wrap[3];
	for (int &w : wrap)
		w = i.Int(0, 1) * (1 << i.Int(0, 8));
	o(PerlinNoise3(x, y, z, 256, 256, 256), PerlinNoise3(x, y, z, wrap[0], wrap[1], wrap[2]));
	o(PerlinNoise3(x, 0, z, 256, 256, 256), PerlinNoise3(floor(x), y, floor(z), 256, 256, 256));
}

Register sRegister("samples.portable", {
	{ "integers", sIntegers },
	{ "exp_pow", sExpPow },
	{ "noise", sNoise },
});

} // namespace
