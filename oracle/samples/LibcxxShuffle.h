// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

// `HairSettings::InitRenderAndSimulationStrands` selects the simulated strands with `std::shuffle`, which gives another
// order with another standard library. This comes before `HairSettings.cpp` only, and gives it the shuffle of libc++ on all
// systems, as the Rust port has it.
#include <algorithm>
#include <random>
#include <utility>

namespace std {

/// The number for `0..d` is made of the low bits of one value, again while it is too large
template <class Iterator>
void LibcxxShuffle(Iterator inBegin, Iterator inEnd, mt19937 &ioRandom)
{
	if (inBegin == inEnd)
		return;
	for (uint32_t d = uint32_t(inEnd - inBegin) - 1; d > 0; --d, ++inBegin)
	{
		uint32_t mask = UINT32_MAX;
		while ((mask >> 1) >= d)
			mask >>= 1;
		uint32_t i;
		do
			i = uint32_t(ioRandom()) & mask;
		while (i > d);
		swap(*inBegin, inBegin[i]);
	}
}

} // std

#define shuffle LibcxxShuffle
