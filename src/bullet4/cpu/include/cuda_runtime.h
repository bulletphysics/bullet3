// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*
The CPU backend's stand-in for <cuda_runtime.h>: what the Metamorphysics kernels and their host code use of CUDA,
implemented on the host, so the same sources build with a plain C++ compiler and no CUDA toolkit (B4_CPU builds put
src/Metamorphysics/cpu/include first on the include path).

  * Kernels are ordinary functions: __global__, __device__ and __host__ expand to nothing. B4_LAUNCH runs one on
    every thread of every block (b4_CpuRuntime.cpp): blocks in parallel on a pool of threads, a block's threads one
    after another - or, for B4_LAUNCH_COOP kernels (barriers, shared memory, warp collectives), as fibers that switch
    at each __syncthreads() / __syncwarp() / __shfl_sync() so those keep their CUDA meaning.
  * threadIdx, blockIdx, blockDim and gridDim are the running thread's, kept per OS thread.
  * __shared__ variables are per OS thread (static thread_local): a block runs on one OS thread at a time.
  * Atomics are host atomics, so concurrently running blocks still see them as atomic.
  * The runtime API works on host memory: cudaMalloc allocates, copies are memcpy, streams and events complete at
    once, and graph capture reports itself unsupported (the pipeline then launches directly).
*/
#ifndef B4_CPU_CUDA_RUNTIME_H
#define B4_CPU_CUDA_RUNTIME_H

#ifndef B4_CPU
#define B4_CPU 1
#endif

#include <cfloat>
#include <climits>
#include <cmath>
#include <math.h>  //	(isfinite, isnan, ... in the global namespace, where CUDA has them)
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#if defined(_MSC_VER)
#include <atomic>
#endif

#include "bullet4/common/intrinsics.h"
#if defined(B4_CROSS_PLATFORM_DETERMINISTIC)
#include "bullet4/common/deterministic_math.h"
#endif

// ---------------------------------------------------------------------------
// Qualifiers
// ---------------------------------------------------------------------------

#define __host__
#define __device__
#define __global__
#define __forceinline__ B4_CPU_ALWAYS_INLINE  //	(as nvcc: the helpers are small and hot)
//	(no __noinline__: it is GCC's own spelling of the attribute, __attribute__((__noinline__)), as libstdc++ uses it
//	from GCC 12 on; the sources do not use it)
#define __launch_bounds__(...)
#define __align__(n) alignas(n)
#define __shared__ static thread_local
#define __constant__
#define __managed__
#define __grid_constant__
#if defined(_MSC_VER) && !defined(__restrict__)
#define __restrict__ __restrict
#endif
#define __CUDA_RUNTIME_H__
#define CUDART_VERSION 12080  //	(the API this stands in for)

// ---------------------------------------------------------------------------
// Vector types (CUDA's sizes and alignments)
// ---------------------------------------------------------------------------

#define B4_CPU_VECTOR_TYPES(T, N, A2, A4)                                                                      \
	struct alignas(A2) N##2 { T x, y; };                                                                     \
	struct N##3 { T x, y, z; };                                                                              \
	struct alignas(A4) N##4 { T x, y, z, w; };                                                               \
	inline N##2 make_##N##2(T x, T y) { return N##2{x, y}; }                                                 \
	inline N##3 make_##N##3(T x, T y, T z) { return N##3{x, y, z}; }                                         \
	inline N##4 make_##N##4(T x, T y, T z, T w) { return N##4{x, y, z, w}; }

B4_CPU_VECTOR_TYPES(char, char, 2, 4)
B4_CPU_VECTOR_TYPES(unsigned char, uchar, 2, 4)
B4_CPU_VECTOR_TYPES(short, short, 4, 8)
B4_CPU_VECTOR_TYPES(unsigned short, ushort, 4, 8)
B4_CPU_VECTOR_TYPES(int, int, 8, 16)
B4_CPU_VECTOR_TYPES(unsigned int, uint, 8, 16)
B4_CPU_VECTOR_TYPES(float, float, 8, 16)
B4_CPU_VECTOR_TYPES(long long, longlong, 16, 16)
B4_CPU_VECTOR_TYPES(unsigned long long, ulonglong, 16, 16)
B4_CPU_VECTOR_TYPES(double, double, 16, 16)
#undef B4_CPU_VECTOR_TYPES

struct dim3
{
	unsigned int x, y, z;
	constexpr dim3(unsigned int vx = 1, unsigned int vy = 1, unsigned int vz = 1) : x(vx), y(vy), z(vz) {}
	constexpr dim3(uint3 v) : x(v.x), y(v.y), z(v.z) {}
	constexpr operator uint3() const { return uint3{x, y, z}; }
};

// ---------------------------------------------------------------------------
// The running thread (b4_CpuRuntime.cpp keeps it)
// ---------------------------------------------------------------------------

//	(hidden: the module's own, so a function looks its thread-local storage up once for all of them - local-dynamic -
//	instead of once per variable. Not initial-exec: the kernels' __shared__ arrays make the module's thread-local block
//	far larger than the static TLS a dlopen'ed module may use.)
#define B4_CPU_FAST_TLS B4_CPU_HIDDEN
extern thread_local uint3 threadIdx B4_CPU_FAST_TLS;
extern thread_local uint3 blockIdx B4_CPU_FAST_TLS;
extern thread_local dim3 blockDim;
extern thread_local dim3 gridDim;
constexpr int warpSize = 32;

namespace mmp_cpu
{
void syncthreads();

enum WarpOp
{
	kWarpSync,
	kShflIdx,
	kShflUp,
	kShflDown,
	kShflXor,
	kBallot,
	kAny,
	kAll,
	kActiveMask,
};
//	Every lane of the warp that has not exited arrives, then each gets its result: the value of its source lane for a
//	shuffle, the mask of lanes whose value is nonzero for a ballot (any/all as 0 or 1).
unsigned long long warpCollective(WarpOp op, unsigned int mask, unsigned long long value, int param, int width);

//	The block's dynamic shared memory (the launch's third argument), for B4_DYNAMIC_SHARED.
void* dynamicShared();
}  // namespace mmp_cpu

inline void __syncthreads() { ::mmp_cpu::syncthreads(); }

inline void __syncwarp(unsigned int mask = 0xffffffffu) { ::mmp_cpu::warpCollective(::mmp_cpu::kWarpSync, mask, 0, 0, 32); }

namespace mmp_cpu
{
template <class T>
inline unsigned long long toBits(T v)
{
	static_assert(sizeof(T) <= 8 && std::is_trivially_copyable<T>::value, "warp collectives move up to 8 bytes");
	unsigned long long b = 0;
	std::memcpy(&b, &v, sizeof(T));
	return b;
}
template <class T>
inline T fromBits(unsigned long long b)
{
	T v;
	std::memcpy(&v, &b, sizeof(T));
	return v;
}
}  // namespace mmp_cpu

template <class T>
inline T __shfl_sync(unsigned int mask, T var, int srcLane, int width = 32)
{
	return ::mmp_cpu::fromBits<T>(::mmp_cpu::warpCollective(::mmp_cpu::kShflIdx, mask, ::mmp_cpu::toBits(var), srcLane, width));
}
template <class T>
inline T __shfl_up_sync(unsigned int mask, T var, unsigned int delta, int width = 32)
{
	return ::mmp_cpu::fromBits<T>(::mmp_cpu::warpCollective(::mmp_cpu::kShflUp, mask, ::mmp_cpu::toBits(var), (int)delta, width));
}
template <class T>
inline T __shfl_down_sync(unsigned int mask, T var, unsigned int delta, int width = 32)
{
	return ::mmp_cpu::fromBits<T>(::mmp_cpu::warpCollective(::mmp_cpu::kShflDown, mask, ::mmp_cpu::toBits(var), (int)delta, width));
}
template <class T>
inline T __shfl_xor_sync(unsigned int mask, T var, int laneMask, int width = 32)
{
	return ::mmp_cpu::fromBits<T>(::mmp_cpu::warpCollective(::mmp_cpu::kShflXor, mask, ::mmp_cpu::toBits(var), laneMask, width));
}
inline unsigned int __ballot_sync(unsigned int mask, int predicate)
{
	return (unsigned int)::mmp_cpu::warpCollective(::mmp_cpu::kBallot, mask, predicate != 0, 0, 32);
}
inline int __any_sync(unsigned int mask, int predicate) { return (int)::mmp_cpu::warpCollective(::mmp_cpu::kAny, mask, predicate != 0, 0, 32); }
inline int __all_sync(unsigned int mask, int predicate) { return (int)::mmp_cpu::warpCollective(::mmp_cpu::kAll, mask, predicate != 0, 0, 32); }
inline unsigned int __activemask() { return (unsigned int)::mmp_cpu::warpCollective(::mmp_cpu::kActiveMask, 0xffffffffu, 0, 0, 32); }

// ---------------------------------------------------------------------------
// Atomics: host atomics on the same memory
// ---------------------------------------------------------------------------

namespace mmp_cpu
{
#if defined(_MSC_VER)
inline int atomicLoad(int* a) { return (int)_InterlockedOr(reinterpret_cast<volatile long*>(a), 0); }
inline unsigned int atomicLoad(unsigned int* a) { return (unsigned int)_InterlockedOr(reinterpret_cast<volatile long*>(a), 0); }
inline long long atomicLoad(long long* a) { return _InterlockedOr64(reinterpret_cast<volatile long long*>(a), 0); }
inline unsigned long long atomicLoad(unsigned long long* a) { return (unsigned long long)_InterlockedOr64(reinterpret_cast<volatile long long*>(a), 0); }

inline bool atomicCas(int* a, int* expected, int desired)
{
	long prev = _InterlockedCompareExchange(reinterpret_cast<volatile long*>(a), (long)desired, (long)*expected);
	if (prev == (long)*expected) return true;
	*expected = (int)prev;
	return false;
}
inline bool atomicCas(unsigned int* a, unsigned int* expected, unsigned int desired)
{
	long prev = _InterlockedCompareExchange(reinterpret_cast<volatile long*>(a), (long)desired, (long)*expected);
	if (prev == (long)*expected) return true;
	*expected = (unsigned int)prev;
	return false;
}
inline bool atomicCas(long long* a, long long* expected, long long desired)
{
	long long prev = _InterlockedCompareExchange64(reinterpret_cast<volatile long long*>(a), desired, *expected);
	if (prev == *expected) return true;
	*expected = prev;
	return false;
}
inline bool atomicCas(unsigned long long* a, unsigned long long* expected, unsigned long long desired)
{
	long long prev = _InterlockedCompareExchange64(reinterpret_cast<volatile long long*>(a), (long long)desired, (long long)*expected);
	if (prev == (long long)*expected) return true;
	*expected = (unsigned long long)prev;
	return false;
}

template <class T, class F>
inline T atomicUpdate(T* address, F f)
{
	T old = atomicLoad(address);
	while (!atomicCas(address, &old, f(old))) {}
	return old;
}
#else
template <class T, class F>
inline T atomicUpdate(T* address, F f)  //	compare-and-swap loop for what has no fetch-op builtin
{
	T old = __atomic_load_n(address, __ATOMIC_RELAXED);
	while (!__atomic_compare_exchange_n(address, &old, f(old), true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED))
	{
	}
	return old;
}
#endif
template <class F>
inline float atomicUpdateFloat(float* address, F f)
{
	unsigned int* bits = reinterpret_cast<unsigned int*>(address);
#if defined(_MSC_VER)
	unsigned int old = atomicLoad(bits);
#else
	unsigned int old = __atomic_load_n(bits, __ATOMIC_RELAXED);
#endif
	for (;;)
	{
		float value;
		std::memcpy(&value, &old, 4);
		float next = f(value);
		unsigned int nextBits;
		std::memcpy(&nextBits, &next, 4);
#if defined(_MSC_VER)
		if (atomicCas(bits, &old, nextBits))
#else
		if (__atomic_compare_exchange_n(bits, &old, nextBits, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED))
#endif
			return value;
	}
}
template <class F>
inline double atomicUpdateDouble(double* address, F f)
{
	unsigned long long* bits = reinterpret_cast<unsigned long long*>(address);
#if defined(_MSC_VER)
	unsigned long long old = atomicLoad(bits);
#else
	unsigned long long old = __atomic_load_n(bits, __ATOMIC_RELAXED);
#endif
	for (;;)
	{
		double value;
		std::memcpy(&value, &old, 8);
		double next = f(value);
		unsigned long long nextBits;
		std::memcpy(&nextBits, &next, 8);
#if defined(_MSC_VER)
		if (atomicCas(bits, &old, nextBits))
#else
		if (__atomic_compare_exchange_n(bits, &old, nextBits, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED))
#endif
			return value;
	}
}
}  // namespace mmp_cpu

#if defined(_MSC_VER)
#define B4_CPU_INTEGER_ATOMICS(T)                                                                                     \
	inline T atomicAdd(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return (T)(o + v); }); }           \
	inline T atomicSub(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return (T)(o - v); }); }           \
	inline T atomicExch(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T) { return v; }); }                     \
	inline T atomicAnd(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return (T)(o & v); }); }           \
	inline T atomicOr(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return (T)(o | v); }); }            \
	inline T atomicXor(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return (T)(o ^ v); }); }           \
	inline T atomicMin(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return v < o ? v : o; }); }        \
	inline T atomicMax(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return v > o ? v : o; }); }        \
	inline T atomicCAS(T* a, T compare, T v)                                                                        \
	{                                                                                                               \
		::mmp_cpu::atomicCas(a, &compare, v);                                                                       \
		return compare;                                                                                             \
	}
#else
#define B4_CPU_INTEGER_ATOMICS(T)                                                                                     \
	inline T atomicAdd(T* a, T v) { return __atomic_fetch_add(a, v, __ATOMIC_SEQ_CST); }                            \
	inline T atomicSub(T* a, T v) { return __atomic_fetch_sub(a, v, __ATOMIC_SEQ_CST); }                            \
	inline T atomicExch(T* a, T v) { return __atomic_exchange_n(a, v, __ATOMIC_SEQ_CST); }                          \
	inline T atomicAnd(T* a, T v) { return __atomic_fetch_and(a, v, __ATOMIC_SEQ_CST); }                            \
	inline T atomicOr(T* a, T v) { return __atomic_fetch_or(a, v, __ATOMIC_SEQ_CST); }                              \
	inline T atomicXor(T* a, T v) { return __atomic_fetch_xor(a, v, __ATOMIC_SEQ_CST); }                            \
	inline T atomicMin(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return v < o ? v : o; }); }       \
	inline T atomicMax(T* a, T v) { return ::mmp_cpu::atomicUpdate(a, [v](T o) { return v > o ? v : o; }); }       \
	inline T atomicCAS(T* a, T compare, T v)                                                                       \
	{                                                                                                              \
		__atomic_compare_exchange_n(a, &compare, v, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);                      \
		return compare;                                                                                            \
	}
#endif

B4_CPU_INTEGER_ATOMICS(int)
B4_CPU_INTEGER_ATOMICS(unsigned int)
B4_CPU_INTEGER_ATOMICS(long long)
B4_CPU_INTEGER_ATOMICS(unsigned long long)
#undef B4_CPU_INTEGER_ATOMICS

inline unsigned int atomicInc(unsigned int* a, unsigned int limit)
{
	return ::mmp_cpu::atomicUpdate(a, [limit](unsigned int o) { return o >= limit ? 0u : o + 1u; });
}
inline unsigned int atomicDec(unsigned int* a, unsigned int limit)
{
	return ::mmp_cpu::atomicUpdate(a, [limit](unsigned int o) { return (o == 0u || o > limit) ? limit : o - 1u; });
}
inline float atomicAdd(float* a, float v) { return ::mmp_cpu::atomicUpdateFloat(a, [v](float o) { return o + v; }); }
inline float atomicExch(float* a, float v)
{
	return ::mmp_cpu::atomicUpdateFloat(a, [v](float) { return v; });
}
inline float atomicMin(float* a, float v) { return ::mmp_cpu::atomicUpdateFloat(a, [v](float o) { return v < o ? v : o; }); }
inline float atomicMax(float* a, float v) { return ::mmp_cpu::atomicUpdateFloat(a, [v](float o) { return v > o ? v : o; }); }
inline double atomicAdd(double* a, double v) { return ::mmp_cpu::atomicUpdateDouble(a, [v](double o) { return o + v; }); }

//	The _block and _system scopes are the same thing here.
#define atomicAdd_block atomicAdd
#define atomicAdd_system atomicAdd
#define atomicMax_block atomicMax
#define atomicMin_block atomicMin
#define atomicExch_block atomicExch
#define atomicCAS_block atomicCAS

#if defined(_MSC_VER)
inline void __threadfence() { std::atomic_thread_fence(std::memory_order_seq_cst); }
inline void __threadfence_block() { std::atomic_thread_fence(std::memory_order_seq_cst); }
inline void __threadfence_system() { std::atomic_thread_fence(std::memory_order_seq_cst); }
#else
inline void __threadfence() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
inline void __threadfence_block() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
inline void __threadfence_system() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
#endif

// ---------------------------------------------------------------------------
// Intrinsics
// ---------------------------------------------------------------------------

//	CUDA's host+device math overloads (min/max for every arithmetic type, the f-suffixed functions in the global
//	namespace), which the kernels call unqualified.
#define B4_CPU_MINMAX(T)                                    \
	inline T min(T a, T b) { return b < a ? b : a; }         \
	inline T max(T a, T b) { return a < b ? b : a; }
B4_CPU_MINMAX(int)
B4_CPU_MINMAX(unsigned int)
B4_CPU_MINMAX(long long)
B4_CPU_MINMAX(unsigned long long)
B4_CPU_MINMAX(long)
B4_CPU_MINMAX(unsigned long)
#undef B4_CPU_MINMAX
//	CUDA's fminf/fmaxf (the other operand where one is NaN) inline: the C library's are calls, as the compiler may not
//	turn them into minss/maxss without -ffinite-math-only. The kernels (namespace b4_cuda) find these first.
namespace mmp_cpu
{
inline float fminf(float a, float b) { return (a < b || b != b) ? a : b; }
inline float fmaxf(float a, float b) { return (a > b || b != b) ? a : b; }
inline double fmin(double a, double b) { return (a < b || b != b) ? a : b; }
inline double fmax(double a, double b) { return (a > b || b != b) ? a : b; }
//	Keep __sinf..__powf, sincosf, rsqrtf, and rsqrt out of the global namespace on glibc:
//	<math.h> (and C23 glibc 2.41+ for rsqrt/rsqrtf) declares them extern "C" noexcept(true),
//	and redeclaring them at global scope without noexcept is a hard error in Clang.
inline float rsqrtf(float x) { return 1.f / sqrtf(x); }
inline double rsqrt(double x) { return 1.0 / sqrt(x); }
#if defined(B4_CROSS_PLATFORM_DETERMINISTIC)
inline float __sinf(float x) { return ::b4_det_math::sinf(x); }
inline float __cosf(float x) { return ::b4_det_math::cosf(x); }
inline float __expf(float x) { return ::b4_det_math::expf(x); }
inline float __logf(float x) { return ::b4_det_math::logf(x); }
inline float __powf(float a, float b) { return ::b4_det_math::powf(a, b); }
inline void sincosf(float x, float* s, float* c) { ::b4_det_math::sincosf(x, s, c); }
#else
inline float __sinf(float x) { return sinf(x); }
inline float __cosf(float x) { return cosf(x); }
inline float __expf(float x) { return expf(x); }
inline float __logf(float x) { return logf(x); }
inline float __powf(float a, float b) { return powf(a, b); }
inline void sincosf(float x, float* s, float* c) { *s = sinf(x); *c = cosf(x); }
#endif
}  // namespace mmp_cpu
namespace b4_cuda
{
using ::mmp_cpu::__cosf;
using ::mmp_cpu::__expf;
using ::mmp_cpu::__logf;
using ::mmp_cpu::__powf;
using ::mmp_cpu::__sinf;
using ::mmp_cpu::fmax;
using ::mmp_cpu::fmaxf;
using ::mmp_cpu::fmin;
using ::mmp_cpu::fminf;
using ::mmp_cpu::rsqrt;
using ::mmp_cpu::rsqrtf;
using ::mmp_cpu::sincosf;
#if defined(B4_CROSS_PLATFORM_DETERMINISTIC)
using ::b4_det_math::acosf;
using ::b4_det_math::asinf;
using ::b4_det_math::atan2f;
using ::b4_det_math::atanf;
using ::b4_det_math::cosf;
using ::b4_det_math::expf;
using ::b4_det_math::logf;
using ::b4_det_math::powf;
using ::b4_det_math::sinf;
using ::b4_det_math::tanf;
#endif
}  // namespace b4_cuda
inline float min(float a, float b) { return ::mmp_cpu::fminf(a, b); }
inline float max(float a, float b) { return ::mmp_cpu::fmaxf(a, b); }
inline double min(double a, double b) { return ::mmp_cpu::fmin(a, b); }
inline double max(double a, double b) { return ::mmp_cpu::fmax(a, b); }
inline unsigned int min(unsigned int a, int b) { return min(a, (unsigned int)b); }
inline unsigned int min(int a, unsigned int b) { return min((unsigned int)a, b); }
inline unsigned int max(unsigned int a, int b) { return max(a, (unsigned int)b); }
inline unsigned int max(int a, unsigned int b) { return max((unsigned int)a, b); }

inline float __frsqrt_rn(float x) { return 1.f / sqrtf(x); }
inline float __fdividef(float a, float b) { return a / b; }
inline float __saturatef(float x) { return x < 0.f ? 0.f : (x > 1.f ? 1.f : x); }
#if !defined(__GLIBC__)
using ::mmp_cpu::__cosf;
using ::mmp_cpu::__expf;
using ::mmp_cpu::__logf;
using ::mmp_cpu::__powf;
using ::mmp_cpu::__sinf;
using ::mmp_cpu::rsqrt;
using ::mmp_cpu::rsqrtf;
using ::mmp_cpu::sincosf;
#endif
//	Directed rounding: the exact difference (in double) rounded up or down to a float.
inline float __fsub_ru(float a, float b)
{
	double d = (double)a - (double)b;
	float f = (float)d;
	return (double)f < d ? nextafterf(f, INFINITY) : f;
}
inline float __fsub_rd(float a, float b)
{
	double d = (double)a - (double)b;
	float f = (float)d;
	return (double)f > d ? nextafterf(f, -INFINITY) : f;
}
inline float __fadd_rn(float a, float b) { return a + b; }
inline float __fmul_rn(float a, float b) { return a * b; }
inline float __fdiv_rn(float a, float b) { return a / b; }
inline float __fsqrt_rn(float x) { return sqrtf(x); }
inline float __frcp_rn(float x) { return 1.f / x; }

inline int __float_as_int(float f) { int i; std::memcpy(&i, &f, 4); return i; }
inline unsigned int __float_as_uint(float f) { unsigned int u; std::memcpy(&u, &f, 4); return u; }
inline float __int_as_float(int i) { float f; std::memcpy(&f, &i, 4); return f; }
inline float __uint_as_float(unsigned int u) { float f; std::memcpy(&f, &u, 4); return f; }
inline long long __double_as_longlong(double d) { long long i; std::memcpy(&i, &d, 8); return i; }
inline double __longlong_as_double(long long i) { double d; std::memcpy(&d, &i, 8); return d; }
inline int __float2int_rn(float f) { return (int)nearbyintf(f); }
inline int __float2int_rd(float f) { return (int)floorf(f); }
inline int __float2int_ru(float f) { return (int)ceilf(f); }
inline int __float2int_rz(float f) { return (int)f; }

inline int __popc(unsigned int x) { return b4_Popcount32(x); }
inline int __popcll(unsigned long long x) { return b4_Popcount64(x); }
inline int __ffs(int x) { return b4_Ffs32(x); }
inline int __ffsll(long long x) { return b4_Ffs64(x); }
inline int __clz(int x) { return b4_Clz32((unsigned int)x); }
inline int __clzll(long long x) { return b4_Clz64((unsigned long long)x); }
inline unsigned int __brev(unsigned int x)
{
	x = ((x >> 1) & 0x55555555u) | ((x & 0x55555555u) << 1);
	x = ((x >> 2) & 0x33333333u) | ((x & 0x33333333u) << 2);
	x = ((x >> 4) & 0x0f0f0f0fu) | ((x & 0x0f0f0f0fu) << 4);
	x = ((x >> 8) & 0x00ff00ffu) | ((x & 0x00ff00ffu) << 8);
	return (x >> 16) | (x << 16);
}
inline unsigned int __umulhi(unsigned int a, unsigned int b) { return (unsigned int)(((unsigned long long)a * b) >> 32); }

template <class T>
inline T __ldg(const T* p) { return *p; }
template <class T>
inline T __ldcg(const T* p) { return *p; }
template <class T>
inline T __ldcs(const T* p) { return *p; }
template <class T>
inline void __stcg(T* p, T v) { *p = v; }

long long clock64();
inline void __nanosleep(unsigned int) {}

// ---------------------------------------------------------------------------
// Runtime API
// ---------------------------------------------------------------------------

enum cudaError_t
{
	cudaSuccess = 0,
	cudaErrorInvalidValue = 1,
	cudaErrorMemoryAllocation = 2,
	cudaErrorInvalidDevice = 101,
	cudaErrorNotReady = 600,
	cudaErrorPeerAccessUnsupported = 217,
	cudaErrorPeerAccessAlreadyEnabled = 704,
	cudaErrorNotSupported = 801,
	cudaErrorStreamCaptureUnsupported = 900,
	cudaErrorUnknown = 999,
};
typedef cudaError_t cudaError;

enum cudaMemcpyKind
{
	cudaMemcpyHostToHost = 0,
	cudaMemcpyHostToDevice = 1,
	cudaMemcpyDeviceToHost = 2,
	cudaMemcpyDeviceToDevice = 3,
	cudaMemcpyDefault = 4,
};

struct CUstream_st;
struct CUevent_st;
struct CUgraph_st;
struct CUgraphExec_st;
struct CUgraphNode_st;
typedef CUstream_st* cudaStream_t;
typedef CUevent_st* cudaEvent_t;
typedef CUgraph_st* cudaGraph_t;
typedef CUgraphExec_st* cudaGraphExec_t;
typedef CUgraphNode_st* cudaGraphNode_t;

#define cudaStreamDefault 0x0
#define cudaStreamNonBlocking 0x1
#define cudaStreamLegacy ((cudaStream_t)0x1)
#define cudaStreamPerThread ((cudaStream_t)0x2)
#define cudaEventDefault 0x0
#define cudaEventBlockingSync 0x1
#define cudaEventDisableTiming 0x2
#define cudaEventRecordDefault 0x0
#define cudaEventRecordExternal 0x1
#define cudaHostAllocDefault 0x0
#define cudaHostAllocPortable 0x1
#define cudaHostAllocMapped 0x2
#define cudaHostAllocWriteCombined 0x4
#define cudaDeviceScheduleAuto 0x0
#define cudaDeviceScheduleSpin 0x1
#define cudaDeviceScheduleYield 0x2
#define cudaDeviceScheduleBlockingSync 0x4
#define cudaDeviceScheduleMask 0x7
#define cudaDeviceMapHost 0x8
#define cudaEnableDefault 0x0

enum cudaStreamCaptureStatus
{
	cudaStreamCaptureStatusNone = 0,
	cudaStreamCaptureStatusActive = 1,
	cudaStreamCaptureStatusInvalidated = 2,
};
enum cudaStreamCaptureMode
{
	cudaStreamCaptureModeGlobal = 0,
	cudaStreamCaptureModeThreadLocal = 1,
	cudaStreamCaptureModeRelaxed = 2,
};
enum cudaGraphExecUpdateResult
{
	cudaGraphExecUpdateSuccess = 0,
	cudaGraphExecUpdateError = 1,
};
struct cudaGraphExecUpdateResultInfo
{
	cudaGraphExecUpdateResult result;
	cudaGraphNode_t errorNode;
	cudaGraphNode_t errorFromNode;
};
enum cudaDeviceAttr
{
	cudaDevAttrMaxThreadsPerBlock = 1,
	cudaDevAttrMultiProcessorCount = 16,
	cudaDevAttrMaxThreadsPerMultiProcessor = 39,
	cudaDevAttrVirtualMemoryManagementSupported = 120,
};
enum cudaDeviceP2PAttr
{
	cudaDevP2PAttrPerformanceRank = 1,
	cudaDevP2PAttrAccessSupported = 2,
};
enum cudaFuncAttribute
{
	cudaFuncAttributeMaxDynamicSharedMemorySize = 8,
};
enum cudaDriverEntryPointQueryResult
{
	cudaDriverEntryPointSuccess = 0,
	cudaDriverEntryPointSymbolNotFound = 1,
	cudaDriverEntryPointVersionNotSufficent = 2,
};
enum cudaMemoryType
{
	cudaMemoryTypeUnregistered = 0,
	cudaMemoryTypeHost = 1,
	cudaMemoryTypeDevice = 2,
	cudaMemoryTypeManaged = 3,
};
struct cudaPointerAttributes
{
	cudaMemoryType type;
	int device;
	void* devicePointer;
	void* hostPointer;
};
struct cudaDeviceProp
{
	char name[256];
	size_t totalGlobalMem;
	size_t sharedMemPerBlock;
	int warpSize;
	int maxThreadsPerBlock;
	int multiProcessorCount;
	int maxThreadsPerMultiProcessor;
	int major;
	int minor;
	int pciBusID;
	int pciDeviceID;
	int pciDomainID;
	int canMapHostMemory;
	int unifiedAddressing;
};

const char* cudaGetErrorString(cudaError_t error);
const char* cudaGetErrorName(cudaError_t error);
cudaError_t cudaGetLastError();
cudaError_t cudaPeekAtLastError();

cudaError_t cudaMalloc(void** p, size_t bytes);
template <class T>
inline cudaError_t cudaMalloc(T** p, size_t bytes) { return cudaMalloc(reinterpret_cast<void**>(p), bytes); }
cudaError_t cudaMallocAsync(void** p, size_t bytes, cudaStream_t stream);
template <class T>
inline cudaError_t cudaMallocAsync(T** p, size_t bytes, cudaStream_t stream)
{
	return cudaMallocAsync(reinterpret_cast<void**>(p), bytes, stream);
}
cudaError_t cudaFree(void* p);
cudaError_t cudaFreeAsync(void* p, cudaStream_t stream);
cudaError_t cudaMallocHost(void** p, size_t bytes);
template <class T>
inline cudaError_t cudaMallocHost(T** p, size_t bytes) { return cudaMallocHost(reinterpret_cast<void**>(p), bytes); }
cudaError_t cudaHostAlloc(void** p, size_t bytes, unsigned int flags);
template <class T>
inline cudaError_t cudaHostAlloc(T** p, size_t bytes, unsigned int flags) { return cudaHostAlloc(reinterpret_cast<void**>(p), bytes, flags); }
cudaError_t cudaFreeHost(void* p);
cudaError_t cudaHostGetDevicePointer(void** device, void* host, unsigned int flags);
template <class T>
inline cudaError_t cudaHostGetDevicePointer(T** device, void* host, unsigned int flags)
{
	return cudaHostGetDevicePointer(reinterpret_cast<void**>(device), host, flags);
}
cudaError_t cudaMemGetInfo(size_t* free, size_t* total);
cudaError_t cudaPointerGetAttributes(cudaPointerAttributes* attributes, const void* p);

cudaError_t cudaMemcpy(void* dst, const void* src, size_t bytes, cudaMemcpyKind kind);
cudaError_t cudaMemcpyAsync(void* dst, const void* src, size_t bytes, cudaMemcpyKind kind, cudaStream_t stream = 0);
cudaError_t cudaMemcpy2DAsync(void* dst, size_t dpitch, const void* src, size_t spitch, size_t width, size_t height,
							  cudaMemcpyKind kind, cudaStream_t stream = 0);
cudaError_t cudaMemcpyPeerAsync(void* dst, int dstDevice, const void* src, int srcDevice, size_t bytes, cudaStream_t stream = 0);
cudaError_t cudaMemset(void* p, int value, size_t bytes);
cudaError_t cudaMemsetAsync(void* p, int value, size_t bytes, cudaStream_t stream = 0);
template <class T>
inline cudaError_t cudaMemcpyToSymbol(T& symbol, const void* src, size_t bytes, size_t offset = 0,
									  cudaMemcpyKind = cudaMemcpyHostToDevice)
{
	std::memcpy(reinterpret_cast<char*>(&symbol) + offset, src, bytes);
	return cudaSuccess;
}
template <class T>
inline cudaError_t cudaMemcpyFromSymbol(void* dst, const T& symbol, size_t bytes, size_t offset = 0,
										cudaMemcpyKind = cudaMemcpyDeviceToHost)
{
	std::memcpy(dst, reinterpret_cast<const char*>(&symbol) + offset, bytes);
	return cudaSuccess;
}

cudaError_t cudaStreamCreate(cudaStream_t* stream);
cudaError_t cudaStreamCreateWithFlags(cudaStream_t* stream, unsigned int flags);
cudaError_t cudaStreamDestroy(cudaStream_t stream);
cudaError_t cudaStreamSynchronize(cudaStream_t stream);
cudaError_t cudaStreamQuery(cudaStream_t stream);
cudaError_t cudaStreamWaitEvent(cudaStream_t stream, cudaEvent_t event, unsigned int flags = 0);
cudaError_t cudaStreamIsCapturing(cudaStream_t stream, cudaStreamCaptureStatus* status);
cudaError_t cudaStreamBeginCapture(cudaStream_t stream, cudaStreamCaptureMode mode);
cudaError_t cudaThreadExchangeStreamCaptureMode(cudaStreamCaptureMode* mode);
cudaError_t cudaStreamEndCapture(cudaStream_t stream, cudaGraph_t* graph);

cudaError_t cudaEventCreate(cudaEvent_t* event);
cudaError_t cudaEventCreateWithFlags(cudaEvent_t* event, unsigned int flags);
cudaError_t cudaEventDestroy(cudaEvent_t event);
cudaError_t cudaEventRecord(cudaEvent_t event, cudaStream_t stream = 0);
cudaError_t cudaEventRecordWithFlags(cudaEvent_t event, cudaStream_t stream = 0, unsigned int flags = 0);
cudaError_t cudaEventSynchronize(cudaEvent_t event);
cudaError_t cudaEventQuery(cudaEvent_t event);
cudaError_t cudaEventElapsedTime(float* ms, cudaEvent_t start, cudaEvent_t end);

cudaError_t cudaGraphInstantiate(cudaGraphExec_t* exec, cudaGraph_t graph, unsigned long long flags = 0);
cudaError_t cudaGraphInstantiate(cudaGraphExec_t* exec, cudaGraph_t graph, cudaGraphNode_t* errorNode, char* log, size_t logSize);
cudaError_t cudaGraphLaunch(cudaGraphExec_t exec, cudaStream_t stream);
cudaError_t cudaGraphExecUpdate(cudaGraphExec_t exec, cudaGraph_t graph, cudaGraphExecUpdateResultInfo* info);
cudaError_t cudaGraphExecUpdate(cudaGraphExec_t exec, cudaGraph_t graph, cudaGraphNode_t* errorNode, cudaGraphExecUpdateResult* result);
cudaError_t cudaGraphExecDestroy(cudaGraphExec_t exec);
cudaError_t cudaGraphDestroy(cudaGraph_t graph);

cudaError_t cudaGetDeviceCount(int* count);
cudaError_t cudaGetDevice(int* device);
cudaError_t cudaSetDevice(int device);
cudaError_t cudaGetDeviceFlags(unsigned int* flags);
cudaError_t cudaSetDeviceFlags(unsigned int flags);
cudaError_t cudaDeviceSynchronize();
cudaError_t cudaDeviceGetAttribute(int* value, cudaDeviceAttr attribute, int device);
cudaError_t cudaGetDeviceProperties(cudaDeviceProp* properties, int device);
cudaError_t cudaDeviceGetPCIBusId(char* id, int length, int device);
cudaError_t cudaDeviceCanAccessPeer(int* canAccess, int device, int peer);
cudaError_t cudaDeviceEnablePeerAccess(int peer, unsigned int flags);
cudaError_t cudaDeviceDisablePeerAccess(int peer);
cudaError_t cudaDeviceGetP2PAttribute(int* value, cudaDeviceP2PAttr attribute, int src, int dst);
cudaError_t cudaGetDriverEntryPoint(const char* symbol, void** function, unsigned long long flags,
									cudaDriverEntryPointQueryResult* status = 0);

template <class K>
inline cudaError_t cudaFuncSetAttribute(K*, cudaFuncAttribute, int) { return cudaSuccess; }
template <class K>
inline cudaError_t cudaOccupancyMaxActiveBlocksPerMultiprocessor(int* blocks, K*, int, size_t)
{
	*blocks = 1;  //	one block per hardware thread at a time
	return cudaSuccess;
}

// ---------------------------------------------------------------------------
// Launches (B4_LAUNCH in Metamorphysics/shared/b4_Launch.h)
// ---------------------------------------------------------------------------

namespace mmp_cpu
{
int hardwareThreads();  //	the threads a launch runs on

//	The CPU engine's options (Python: set_cpu_options, cpu_options), for the whole process - its CPU worlds share one
//	pool of threads. Set them between steps, not while a world steps on another thread. Their initial values come
//	from the environment where it sets them (B4_CPU_THREADS, B4_CPU_SPIN_US, B4_CPU_SAP_KERNELS,
//	B4_CPU_MIDPHASE_KERNELS, B4_CPU_ROBOT_KERNELS), else from the defaults below.
//	  threads: the threads a launch runs on, the calling one included (0: the hardware's, the default)
//	  spin: how long an idle worker spins for the next launch before it sleeps (default 200 microseconds)
//	  path(stage): a stage's serial path (by the launching thread) or its kernels (on all the threads), or the choice
//	    by the scene (auto, the default: serial for one robot or a small scene, the kernels for thousands of bodies)
void setThreads(int threads);
void setSpinMicroseconds(int microseconds);
int spinMicroseconds();
enum CpuPath
{
	kCpuPathAuto = -1,
	kCpuPathSerial = 0,
	kCpuPathKernels = 1,
};
enum CpuStage
{
	kCpuBroadphase,  //	the SAP sweep: serial up to 2048 AABBs
	kCpuMidphase,    //	the compound midphase: serial up to 4096 pairs
	kCpuRobots,      //	robots: a robot to a thread (serial: all by the launching thread), or the GPU's warps
	kCpuStages,
};
void setPath(CpuStage stage, int path);
int path(CpuStage stage);

//	task(context, i) for every i in [0, count), on the threads a launch runs on (host code of the CPU backend's own,
//	such as its broadphase; on the calling thread alone if they are busy)
void parallelFor(size_t count, void (*task)(void*, size_t), void* context);

//	Stages run one after the other, each on all of those threads, without a launch for each - Box3D's solver stages
//	(solver.c): the threads stay in one parallel region, wait for a stage's blocks to be done and go on to the next.
//	A thread starts at its share of a stage's blocks (worker w of W at block w * blocks / W) and takes the next ones
//	until it reaches one taken, then those before its share, so a block of every stage tends to go to the same
//	thread, and its data stays in that core's cache from stage to stage. run(context, stage, block) for each block of
//	each stage; blocks[stage] of them (0: none, skipped). At most 65535 stages.
struct Stages
{
	int count;
	const int* blocks;
	void (*run)(void* context, int stage, int block);
	void* context;
};
void runStages(const Stages& stages);

//	Runs body(context) once for each thread of each block; blocks in parallel. cooperative: the threads of a block
//	are fibers, so barriers and warp collectives inside work. name: the kernel's, for the kernel profile.
void run(const char* name, const char* file, bool cooperative, dim3 grid, dim3 block, size_t sharedBytes, void (*body)(void*),
		 void* context);

//	Every launch's time, by kernel, while profiling is on (the module's profile_start; all OS threads' launches).
struct KernelStats
{
	const char* name;  //	as the launch spells it
	const char* file;  //	that launches it
	bool cooperative;
	long long launches;
	long long blocks;   //	in all its launches
	long long threads;  //	the same
	double seconds;
};
void setKernelProfiling(bool on);
void resetKernelProfile();
int kernelProfile(KernelStats* out, int capacity);  //	the kernels launched, the longest first; how many there are

//	The threads of the launches in its scope, at most (an B4_LAUNCH whose threads past a count return at once, a
//	1-D grid of 1-D blocks): those past it are not run, rather than run to return - each costs a call and its
//	arguments' copy, and grids sized by capacities have thousands for a handful of items (cooperative launches
//	and 3-D ones are run whole). Set from the count on the device, which the CPU reads as it launches.
struct ThreadLimit
{
	explicit ThreadLimit(long long threads);
	~ThreadLimit();
	long long previous;
};

//	The launches in its scope run on the pool from this many threads in all (blocks x threads), rather than from 2048:
//	for kernels each of whose threads is a large piece of work (a robot to a thread), whose few threads are worth
//	spreading over the cores
struct PoolFrom
{
	explicit PoolFrom(size_t threads);
	~PoolFrom();
	size_t previous;
};

//	kernel: calls the kernel with the arguments it is given (B4_LAUNCH wraps the kernel's name in a lambda, so a
//	kernel template's arguments are deduced from the call, as CUDA does)
template <class Kernel>
struct Launch
{
	const char* name;
	const char* file;
	Kernel kernel;
	bool cooperative;
	dim3 grid, block;
	size_t sharedBytes;
	template <class... Args>
	void operator()(Args&&... args) const
	{
		auto call = [&]() { kernel(args...); };
		run(name, file, cooperative, grid, block, sharedBytes, [](void* c) { (*static_cast<decltype(call)*>(c))(); }, &call);
	}
};

template <class Kernel>
inline Launch<Kernel> launch(bool cooperative, const char* name, const char* file, Kernel kernel, dim3 grid, dim3 block,
							 size_t sharedBytes = 0, cudaStream_t = 0)
{
	return Launch<Kernel>{name, file, kernel, cooperative, grid, block, sharedBytes};
}
}  // namespace mmp_cpu

#endif  //B4_CPU_CUDA_RUNTIME_H
