// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

/// CMakeLists.txt includes this file before each C++ file of Jolt and of the oracle.
/// Vec4::SinCos and Vec4::Tan convert the quadrant of the angle to an int: above 2^31, SSE4.1 gives 0x80000000 and NEON another
/// number. Measured for angles from 2^33 to FLT_MAX: other results. gToIntDiffers remembers a quadrant from 2^31, but not that of
/// the unused fourth number that SixDOFConstraint reads after its rotation limits, FLT_MAX.
#ifdef __ARM_NEON
	#include <arm_neon.h>
	#include <cfloat>

	inline thread_local bool gToIntDiffers = false;

	static inline uint32x4_t sToInt(float32x4_t inV)
	{
		constexpr float cUnused = 0.6366197723675814f * (0.5f * FLT_MAX) + 0.5f;
		uint32x4_t differs = vcgeq_f32(inV, vdupq_n_f32(0x1p31f));
		if (vgetq_lane_f32(inV, 3) == cUnused)
			differs = vsetq_lane_u32(0, differs, 3);
		if (vmaxvq_u32(differs) != 0)
			gToIntDiffers = true;
		return vcvtq_u32_f32(inV);
	}

	#define vcvtq_u32_f32 sToInt
#else
	inline constexpr bool gToIntDiffers = false;
#endif
