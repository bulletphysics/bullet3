// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Portable C++17 CPU shim for compiling NVIDIA Dex's task.cu + common/*.cuh + baked TDS kernels
// on Windows MSVC, macOS Clang, Linux GCC/Clang, and Emscripten without a CUDA toolkit.
#pragma once

#ifndef __CUDACC__

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#if !defined(__EMSCRIPTEN__)
#include <thread>
#include <vector>
#endif

#define __device__
#define __host__
#define __global__
#define __forceinline__ inline
#define __noinline__
#define __constant__ static const
#define __shared__

#if defined(_MSC_VER) && !defined(__restrict__)
#define __restrict__ __restrict
#endif

using cudaStream_t = void*;

struct float3 {
  float x, y, z;
};
struct float4 {
  float x, y, z, w;
};
struct dim3 {
  unsigned x, y, z;
  dim3(unsigned x_ = 1, unsigned y_ = 1, unsigned z_ = 1) : x(x_), y(y_), z(z_) {}
};

namespace dex_cpu_shim {
using std::copysignf;
using std::cosf;
using std::expf;
using std::fabsf;
using std::floorf;
using std::fmaxf;
using std::fminf;
using std::isfinite;
using std::max;
using std::min;
using std::sinf;
using std::sqrtf;
using std::tanhf;

inline float dex_rsqrtf(float x) { return 1.0f / std::sqrt(x); }
inline void dex_sincosf(float x, float* s, float* c) {
  *s = std::sin(x);
  *c = std::cos(x);
}
inline unsigned int __float_as_uint(float x) {
  unsigned int u = 0;
  std::memcpy(&u, &x, sizeof(u));
  return u;
}
inline float __uint_as_float(unsigned int u) {
  float x = 0.0f;
  std::memcpy(&x, &u, sizeof(x));
  return x;
}
inline int __ffs(unsigned int mask) {
  if (!mask) return 0;
  int idx = 1;
  while ((mask & 1u) == 0u) {
    mask >>= 1;
    ++idx;
  }
  return idx;
}

extern thread_local dim3 threadIdx;
extern thread_local dim3 blockIdx;
extern thread_local dim3 blockDim;
extern thread_local dim3 gridDim;
}  // namespace dex_cpu_shim

using dex_cpu_shim::blockDim;
using dex_cpu_shim::blockIdx;
using dex_cpu_shim::gridDim;
using dex_cpu_shim::max;
using dex_cpu_shim::min;
using dex_cpu_shim::copysignf;
using dex_cpu_shim::cosf;
using dex_cpu_shim::expf;
using dex_cpu_shim::fabsf;
using dex_cpu_shim::floorf;
using dex_cpu_shim::fmaxf;
using dex_cpu_shim::fminf;
using dex_cpu_shim::isfinite;
using dex_cpu_shim::sinf;
using dex_cpu_shim::sqrtf;
using dex_cpu_shim::tanhf;
using dex_cpu_shim::threadIdx;
using dex_cpu_shim::__ffs;
using dex_cpu_shim::__float_as_uint;
using dex_cpu_shim::__uint_as_float;

#ifdef rsqrtf
#undef rsqrtf
#endif
#define rsqrtf(x) dex_cpu_shim::dex_rsqrtf((x))

#ifdef sincosf
#undef sincosf
#endif
#define sincosf(x, s, c) dex_cpu_shim::dex_sincosf((x), (s), (c))

#endif  // !__CUDACC__
