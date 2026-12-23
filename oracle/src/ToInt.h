// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

/// CMakeLists.txt includes this file before each C++ file of Jolt and of the oracle.
/// Vec4::SinCos and Vec4::Tan convert the quadrant of the angle to an int. From 2^31, SSE4.1 gives 0x80000000. NEON converts to
/// an unsigned number, which stops at 0xffffffff, so the quadrant is another one: also when the results are infinite, the cosine
/// is +inf with SSE and -inf with NEON. From 2^64 the square of the angle is infinite, and the sine and the cosine are NaN with
/// both; an angle of FLT_MAX comes here, but never to Tan. gToIntDiffers remembers that there was a quadrant between these limits.
#ifdef __ARM_NEON
	#include <arm_neon.h>

	inline thread_local bool gToIntDiffers = false;

	static inline uint32x4_t sToInt(float32x4_t inV)
	{
		if (vmaxvq_u32(vandq_u32(vcgeq_f32(inV, vdupq_n_f32(0x1p31f)), vcltq_f32(inV, vdupq_n_f32(0x1p64f)))) != 0)
			gToIntDiffers = true;
		return vcvtq_u32_f32(inV);
	}

	#define vcvtq_u32_f32 sToInt
#else
	inline constexpr bool gToIntDiffers = false;
#endif
