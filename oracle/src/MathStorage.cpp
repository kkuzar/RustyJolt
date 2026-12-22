// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/Color.h>

static Register sHash("math.hash", {
	{ "vec3", [](In &i, Out &o) { Vec3 v = i.V3(); Float3 f; v.StoreFloat3(&f); o(Hash<Vec3> { } (v), Hash<Float3> { } (f)); } },
	{ "dvec3", [](In &i, Out &o) { DVec3 v = i.D3(); Double3 d; v.StoreDouble3(&d); o(Hash<DVec3> { } (v), Hash<Double3> { } (d)); } },
});

static Register sColor("math.color", {
	{ "distinct", [](In &i, Out &o) { o(Color::sGetDistinctColor(i.Int(0, 100)).GetUInt32()); } },
	{ "gradient", [](In &i, Out &o) { o(Color::sGreenRedGradient(i.Range(-0.2f, 1.2f)).GetUInt32()); } },
	{ "multiply", [](In &i, Out &o) { Color a(i.Bits()), b(i.Bits()); o((a * b).GetUInt32()); } },
	{ "intensity", [](In &i, Out &o) { Color a(i.Bits()); o((a * i.Range(0, 1)).GetUInt32()); } },
	{ "constants", [](In &, Out &o) {
		for (Color c : { Color::sBlack, Color::sDarkRed, Color::sRed, Color::sDarkGreen, Color::sGreen, Color::sDarkBlue, Color::sBlue, Color::sYellow, Color::sPurple, Color::sCyan, Color::sOrange, Color::sDarkOrange, Color::sGrey, Color::sLightGrey, Color::sWhite })
			o(c.GetUInt32()); } },
});
