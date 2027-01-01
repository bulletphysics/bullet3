// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Portable C++17 CPU shim for hand_task.cu's device code (N = 1 world, Windows MSVC / macOS Clang / Linux / Wasm).
#pragma once
#include <cmath>
#include <cstdint>

#ifndef __device__
#define __device__
#endif
#ifndef __host__
#define __host__
#endif
#ifndef __global__
#define __global__
#endif
#ifndef __forceinline__
#if defined(_MSC_VER)
#define __forceinline__ __forceinline
#else
#define __forceinline__ inline __attribute__((always_inline))
#endif
#endif
#if defined(_MSC_VER) && !defined(__restrict__)
#define __restrict__ __restrict
#endif
#ifndef __launch_bounds__
#define __launch_bounds__(...)
#endif
#ifndef __shared__
#define __shared__ static
#endif

namespace wuji_shim
{
struct uint2
{
	unsigned x, y;
};
struct uint4
{
	unsigned x, y, z, w;
};
static inline uint2 make_uint2(unsigned x, unsigned y) { return uint2{x, y}; }
static inline uint4 make_uint4(unsigned x, unsigned y, unsigned z, unsigned w) { return uint4{x, y, z, w}; }

struct WujiDim3
{
	unsigned x, y, z;
};
extern WujiDim3 threadIdx, blockIdx, blockDim, gridDim;

static inline void __syncthreads() {}
static inline unsigned __umulhi(unsigned a, unsigned b) { return unsigned((uint64_t(a) * uint64_t(b)) >> 32); }
static inline int __popc(unsigned x)
{
	x = x - ((x >> 1) & 0x55555555u);
	x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
	return int((((x + (x >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24);
}
static inline float wuji_rsqrtf(float x) { return 1.0f / std::sqrt(x); }
static inline float wuji_sinpif(float x)
{
	const double r = double(x) - std::rint(double(x));
	const int k = int(std::rint(double(x))) & 1;
	const double s = std::sin(r * 3.14159265358979323846);
	return float(k ? -s : s);
}
static inline float wuji_cospif(float x)
{
	const double r = double(x) - std::rint(double(x));
	const int k = int(std::rint(double(x))) & 1;
	const double c = (std::fabs(r) == 0.5) ? 0.0 : std::cos(r * 3.14159265358979323846);
	return float(k ? -c : c);
}
static inline int min(int a, int b) { return a < b ? a : b; }
static inline int max(int a, int b) { return a > b ? a : b; }

static inline int atomicAdd(int* p, int v)
{
	const int o = *p;
	*p = o + v;
	return o;
}
static inline unsigned atomicAdd(unsigned* p, unsigned v)
{
	const unsigned o = *p;
	*p = o + v;
	return o;
}
static inline float atomicAdd(float* p, float v)
{
	const float o = *p;
	*p = o + v;
	return o;
}
static inline double atomicAdd(double* p, double v)
{
	const double o = *p;
	*p = o + v;
	return o;
}

static inline float __shfl_xor_sync(unsigned, float, int) { return 0.0f; }
static inline double __shfl_xor_sync(unsigned, double, int) { return 0.0; }
static inline bool __any_sync(unsigned, bool p) { return p; }
}  // namespace wuji_shim

using namespace wuji_shim;
using std::isfinite;
using std::isnan;
using std::isinf;
using std::signbit;

// Avoid ambiguity with glibc 2.41+ C23 <math.h> declarations of rsqrtf, sinpif, cospif.
#ifdef rsqrtf
#undef rsqrtf
#endif
#define rsqrtf(x) wuji_shim::wuji_rsqrtf((x))
#ifdef sinpif
#undef sinpif
#endif
#define sinpif(x) wuji_shim::wuji_sinpif((x))
#ifdef cospif
#undef cospif
#endif
#define cospif(x) wuji_shim::wuji_cospif((x))
