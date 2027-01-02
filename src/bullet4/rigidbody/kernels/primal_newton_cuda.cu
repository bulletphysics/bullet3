// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Coupled primal Newton contact solver on Bullet 4's general contact manifolds
// (boxes, spheres, capsules, convex hulls, compounds, SDFs, meshes), coupling
// maximal-coordinate rigid bodies and reduced-coordinate articulated robots.
//
// Minimize 1/2 u' M u + 1/2 sum_i D_i min(0, J_i (u + v* - v0) - h aref_i)^2,
// where u = (u_rigid, u_robots) is the velocity correction to the free
// prediction. Unknowns and CG directions are stored in impulse space (x = M u).
// PCG preconditioned by M^-1 uses each rigid body's inverse inertia and each
// robot's O(n) ABA inverse mass operator (or L^-1 D^-1 L^-T for external
// robots), needing only one M^-1 evaluation per CG iteration.

#ifndef B4_CPU
#include <cub/device/device_scan.cuh>  //	(first: CCCL before Bullet 4 headers' macros)
#endif

#include "bullet4/rigidbody/gpu_primal_newton_solver_cuda.h"
#include "bullet4/rigidbody/gpu_articulations_cuda.h"
#include "bullet4/parallel/cuda_graph_region_cuda.h"
#include "bullet4/rigidbody/kernels/spatial_cuda.h"
#include "dvi_solver_cuda.h"
#include "bullet4/common/array.h"
#include "bullet4/common/logging.h"
#include "bullet4/common/status.h"
#include "bullet4/shared/quat.h"
#include "bullet4/shared/launch.h"
#include <cmath>
#include <climits>
#include <cstdlib>
#include <cstring>

namespace b4_cuda { namespace primal {
using namespace b4_cuda;
using namespace b4_cuda::joint;
using V = dvi::Velocity;
using F = b4_cuFloat4;
using Settings = b4_GpuPrimalNewtonSolverCUDA::Settings;
using ArtTables = b4_cuda::articulation::Tables;
using ArtType = b4_cuda::articulation::Type;
using ArtInstance = b4_cuda::articulation::Instance;

enum ManifoldFlags
{
	kDynA = 1,
	kDynB = 2,
	kRobotA = 4,
	kRobotB = 8,
};

struct State
{
	float norm[2], initial, curvature[2], threshold;
	float linear, quadratic, deriv, hess, alpha, lo, hi;
	bool done, solved[2], accepted;
};

// SoA per-manifold contact storage (1 entry per contact manifold, up to 4 compacted points).
// All float4 planes live in one contiguous buffer with stride rounded up to 32 (512-byte aligned):
//   [0]      n          normal (xyz)
//   [1]      t          first tangent (xyz); s = cross(n, t) recomputed on the fly
//   [2..5]   ra[0..3]   lever arm on A (or point - robotOriginA) in xyz, mu in w
//   [6..9]   rb[0..3]   lever arm on B (or point - robotOriginB) in xyz, weight in w
//   [10..13] bias[0..3] 4-edge pyramid bias (only read in rows<Gradient>)
//   [14..17] gap[0..3]  4-edge pyramid gap (written in Gradient, read in Line)
//   [18..21] slope[0..3] 4-edge pyramid slope (written in lineSlope, read in Line)
//   [22]     lineWeight weights of the up to 4 compacted points in xyzw (0 past count)
//   [23..25] wForce, wTorqueA, wTorqueB (CUDA deterministic CSR gather wrench planes)
#ifdef B4_CPU
constexpr int kFloatPlanes = 23;
#else
constexpr int kFloatPlanes = 26;
#endif

struct P2PData
{
	int a, b, flags, pad;
	F ra, rb;
	F bias, weight;
	F gap, slope;
};

struct Work
{
	int nb, nm, nj, stride;
	const int* numContacts;  // optional device/host valid manifold count (clamped to nm)
	V *x, *velocity, *gradient, *residual, *direction, *product, *step;
	State* state;
	int4* header;            // {a, b, count, flags}
	unsigned int* activeMask;  // 16-bit bitmask of active pyramid edges (contacts 0..nm-1, P2P nm..nm+nj-1)
	F *n, *t, *ra, *rb, *bias, *gap, *slope, *lineWeight;
	P2PData* p2p;
	b4_RigidBodyCL* bodies;
	const BodyInertia* inertia;
	// Coupled reduced-coordinate articulations (nr == 0 when none are present).
	int nr, nd, maxBodies;
	ArtTables art;
	int4* robotHeader;  // {instA, linkA, instB, linkB} (only allocated when nr > 0)
	const int* dofOffsets;
	float *rx, *rvel, *rgrad, *rres, *rdir, *rprod, *rstep, *rminvr;
	spatial::Vec* rz;  // nr * maxBodies scratch for O(n) ABA M^-1
#ifndef B4_CPU
	// Deterministic CUDA CSR gather & block-partial reduction buffers (zero float atomics).
	F *wForce, *wTorqueA, *wTorqueB;
	int *bodyCounts, *bodyOffsets, *bodyCursor;
	unsigned int* bodyAdj;
	int *robotCounts, *robotOffsets, *robotCursor;
	unsigned int* robotAdj;
	float *partialsA, *partialsB, *robotPartialsA, *robotPartialsB;
	int nbBlk, nrBlk, ndBlk;
#endif
};

__device__ __forceinline__ int activeManifolds(const Work& w)
{
	int limit = w.numContacts ? *w.numContacts : w.nm;
	if (limit < 0) limit = 0;
	if (limit > w.nm) limit = w.nm;
	return limit;
}
__device__ __forceinline__ bool isProxy(const Work& w, int body)
{
	return w.nr > 0 && w.art.bodyLinks && body < w.art.numBodies && w.art.bodyLinks[body].x >= 0;
}
__device__ __forceinline__ V plus(V a, V b, float t) { return {a.linear + b.linear*t, a.angular + b.angular*t}; }
__device__ __forceinline__ float dot(V a, V b) { return b4_cuDot3F4(a.linear,b.linear) + b4_cuDot3F4(a.angular,b.angular); }
__device__ __forceinline__ V applyInverse(const Work& w, int i, V v)
{
	if (isProxy(w, i)) return {};
	const auto& m = w.inertia[i].m_invInertiaWorld.m_row;
	return {v.linear*w.bodies[i].m_invMass, b4_cuMakeFloat4(b4_cuDot3F4(m[0],v.angular),
		b4_cuDot3F4(m[1],v.angular), b4_cuDot3F4(m[2],v.angular))};
}
__device__ __forceinline__ F project(F n, F t, F s, float mu, F v)
{
	float vn = b4_cuDot3F4(n,v);
	float vt = mu*b4_cuDot3F4(t,v), vs = mu*b4_cuDot3F4(s,v);
	return b4_cuMakeFloat4(vn+vt,vn-vt,vn+vs,vn-vs);
}

#ifndef B4_CPU
__device__ __forceinline__ float warpReduceSum(float v)
{
	v += __shfl_down_sync(0xffffffffu, v, 16);
	v += __shfl_down_sync(0xffffffffu, v, 8);
	v += __shfl_down_sync(0xffffffffu, v, 4);
	v += __shfl_down_sync(0xffffffffu, v, 2);
	v += __shfl_down_sync(0xffffffffu, v, 1);
	return v;
}

template <int kBlockThreads>
__device__ __forceinline__ float blockReduceSum(float v)
{
	constexpr int kWarps = kBlockThreads / 32;
	__shared__ float shared[kWarps];
	const int lane = threadIdx.x & 31;
	const int warp = threadIdx.x >> 5;
	v = warpReduceSum(v);
	if (lane == 0) shared[warp] = v;
	__syncthreads();
	if (warp == 0)
	{
		v = (lane < kWarps) ? shared[lane] : 0.f;
		if (kWarps > 16) v += __shfl_down_sync(0xffffffffu, v, 16);
		if (kWarps > 8) v += __shfl_down_sync(0xffffffffu, v, 8);
		if (kWarps > 4) v += __shfl_down_sync(0xffffffffu, v, 4);
		if (kWarps > 2) v += __shfl_down_sync(0xffffffffu, v, 2);
		if (kWarps > 1) v += __shfl_down_sync(0xffffffffu, v, 1);
	}
	return v;
}

template <int kBlockThreads>
__device__ __forceinline__ float reducePartialsBroadcast(const float* a, int na, const float* b, int nb)
{
	constexpr int kWarps = kBlockThreads / 32;
	__shared__ float shared[kWarps];
	float v = 0.f;
	for (int i = threadIdx.x; i < na; i += kBlockThreads) v += a[i];
	for (int i = threadIdx.x; i < nb; i += kBlockThreads) v += b[i];
	const int lane = threadIdx.x & 31;
	const int warp = threadIdx.x >> 5;
	v = warpReduceSum(v);
	if (lane == 0) shared[warp] = v;
	__syncthreads();
	if (warp == 0)
	{
		v = (lane < kWarps) ? shared[lane] : 0.f;
		if (kWarps > 16) v += __shfl_down_sync(0xffffffffu, v, 16);
		if (kWarps > 8) v += __shfl_down_sync(0xffffffffu, v, 8);
		if (kWarps > 4) v += __shfl_down_sync(0xffffffffu, v, 4);
		if (kWarps > 2) v += __shfl_down_sync(0xffffffffu, v, 2);
		if (kWarps > 1) v += __shfl_down_sync(0xffffffffu, v, 1);
		if (lane == 0) shared[0] = v;
	}
	__syncthreads();
	return shared[0];
}

template <int kBlockThreads>
__device__ __forceinline__ void blockReduceSum2(float& a, float& b)
{
	constexpr int kWarps = kBlockThreads / 32;
	__shared__ float sa[kWarps], sb[kWarps];
	const int lane = threadIdx.x & 31;
	const int warp = threadIdx.x >> 5;
	a = warpReduceSum(a);
	b = warpReduceSum(b);
	if (lane == 0) { sa[warp] = a; sb[warp] = b; }
	__syncthreads();
	if (warp == 0)
	{
		a = (lane < kWarps) ? sa[lane] : 0.f;
		b = (lane < kWarps) ? sb[lane] : 0.f;
		if (kWarps > 16) { a += __shfl_down_sync(0xffffffffu, a, 16); b += __shfl_down_sync(0xffffffffu, b, 16); }
		if (kWarps > 8) { a += __shfl_down_sync(0xffffffffu, a, 8); b += __shfl_down_sync(0xffffffffu, b, 8); }
		if (kWarps > 4) { a += __shfl_down_sync(0xffffffffu, a, 4); b += __shfl_down_sync(0xffffffffu, b, 4); }
		if (kWarps > 2) { a += __shfl_down_sync(0xffffffffu, a, 2); b += __shfl_down_sync(0xffffffffu, b, 2); }
		if (kWarps > 1) { a += __shfl_down_sync(0xffffffffu, a, 1); b += __shfl_down_sync(0xffffffffu, b, 1); }
	}
}
#endif

// ---------------------------------------------------------------------------
// Articulation Jacobian & O(n) ABA / LDL^T inverse-mass helpers
// ---------------------------------------------------------------------------

__device__ __forceinline__ float3 artAxisAngular(const ArtInstance& r, int dof)
{
	const float* a = r.axis + (6 * dof) * r.stride;
	return make_float3(a[0], a[r.stride], a[2 * r.stride]);
}
__device__ __forceinline__ float3 artAxisLinear(const ArtInstance& r, int dof)
{
	const float* a = r.axis + (6 * dof + 3) * r.stride;
	return make_float3(a[0], a[r.stride], a[2 * r.stride]);
}
__device__ __forceinline__ spatial::Vec artAxisAbout(const ArtInstance& r, int dof, float3 ref)
{
	const float3 w = artAxisAngular(r, dof);
	return spatial::Vec{w, spatial::add(artAxisLinear(r, dof), spatial::cross3(w, ref))};
}
__device__ __forceinline__ const int* artChainOf(const ArtTables& t, const ArtType& type, int link, int& length)
{
	const int* starts = t.pool + type.chainStart;
	const int begin = starts[link];
	length = starts[link + 1] - begin;
	return t.pool + type.chainDofs + begin;
}

// Spatial velocity {v_origin, w_link} of robot link at r.origin from generalized velocity u.
// Any contact point velocity is then v_origin + cross(w_link, worldPoint - r.origin),
// matching the maximal-coordinate formula once ra = worldPoint - r.origin.
__device__ V linkSpatialVelocity(const ArtTables& t, int inst, int link, const float* u, int stride)
{
	const ArtInstance& r = t.instances[inst];
	const ArtType& type = t.types[r.type];
	int len = 0;
	const int* chain = artChainOf(t, type, link, len);
	float3 wSum = make_float3(0.f, 0.f, 0.f);
	float3 vSum = make_float3(0.f, 0.f, 0.f);
	for (int c = 0; c < len; ++c)
	{
		const int dof = chain[c];
		const float qd = u[dof * stride];
		wSum = spatial::add(wSum, spatial::scale(qd, artAxisAngular(r, dof)));
		vSum = spatial::add(vSum, spatial::scale(qd, artAxisLinear(r, dof)));
	}
	return {b4_cuMakeFloat4(vSum.x, vSum.y, vSum.z, 0.f), b4_cuMakeFloat4(wSum.x, wSum.y, wSum.z, 0.f)};
}

// Scatter combined 6D wrench (forceSum, momentAboutOrigin) on robot link into generalized impulse y.
// Uses dot(v_dof + cross(w_dof, r), f) = dot(v_dof, f) + dot(w_dof, cross(r, f)).
__device__ void scatterLinkWrench(const ArtTables& t, int inst, int link, F forceSum, F momentSum, float* y)
{
	const ArtInstance& r = t.instances[inst];
	const ArtType& type = t.types[r.type];
	int len = 0;
	const int* chain = artChainOf(t, type, link, len);
	const float3 f3 = make_float3(forceSum.x, forceSum.y, forceSum.z);
	const float3 m3 = make_float3(momentSum.x, momentSum.y, momentSum.z);
	for (int c = 0; c < len; ++c)
	{
		const int dof = chain[c];
		y[dof] += spatial::dot3(artAxisLinear(r, dof), f3) + spatial::dot3(artAxisAngular(r, dof), m3);
	}
}

// Exact normal effective inverse mass n^T J M^-1 J^T n along a single link chain (zero global scratch).
__device__ float robotLinkNormalInvMass(const ArtTables& t, int inst, int link, F worldPoint, F normal)
{
	const ArtInstance& r = t.instances[inst];
	const float3 pRel = make_float3(worldPoint.x - r.origin.x, worldPoint.y - r.origin.y, worldPoint.z - r.origin.z);
	const float3 n3 = make_float3(normal.x, normal.y, normal.z);
	if (r.robot >= 0)
	{
		const robot::Robot rb = t.robot.robots[r.robot];
		const robot::Model m = t.robot.models[rb.model];
		const robot::Body* bodies = t.robot.bodies + m.firstBody;
		const float* response = rb.response;
		const float* base = response + 7 * m.numBodies;
		const float3 ref = make_float3(base[21], base[22], base[23]);
		const int baseDofs = m.floating ? 6 : 0;
		const float3 arm = spatial::sub(pRel, ref);
		spatial::Vec Z = spatial::scale(-1.f, spatial::Vec{spatial::cross3(arm, n3), n3});
		int chainBody[articulation::kMaxChain];
		float chainY[articulation::kMaxChain];
		int len = 0;
		for (int i = t.robot.links[m.firstLink + link].body; i > 0 && len < articulation::kMaxChain; i = bodies[i].parent)
		{
			const int dof = baseDofs + i - 1;
			const float* u = response + 7 * i;
			const float y = -spatial::dot(artAxisAbout(r, dof, ref), Z);
			chainBody[len] = i;
			chainY[len] = y;
			++len;
			Z = spatial::add(Z, spatial::scale(y * u[6], spatial::load(u)));
		}
		spatial::Vec a = m.floating ? spatial::scale(-1.f, spatial::choleskySolve(base, Z)) : spatial::zero();
		for (int c = len - 1; c >= 0; --c)
		{
			const int i = chainBody[c];
			const int dof = baseDofs + i - 1;
			const float* u = response + 7 * i;
			const float qdd = (chainY[c] - spatial::dot(a, spatial::load(u))) * u[6];
			a = spatial::add(a, spatial::scale(qdd, artAxisAbout(r, dof, ref)));
		}
		const float3 dv = spatial::add(a.v, spatial::cross3(a.w, arm));
		return fmaxf(0.f, spatial::dot3(n3, dv));
	}
	if (r.factor)
	{
		// External robot with M = L^T D L: L^-T preserves chain support, so J M^-1 J^T = sum_c z_c^2 / D_c.
		const ArtType& type = t.types[r.type];
		const int* parent = t.pool + type.parent;
		const int* factorIndex = t.pool + type.factorIndex;
		int len = 0;
		const int* chain = artChainOf(t, type, link, len);
		float z[articulation::kMaxChain];
		for (int c = 0; c < len && c < articulation::kMaxChain; ++c)
		{
			const int dof = chain[c];
			const float3 w = artAxisAngular(r, dof);
			const float3 v = spatial::add(artAxisLinear(r, dof), spatial::cross3(w, pRel));
			z[c] = spatial::dot3(v, n3);
		}
		for (int c = (len < articulation::kMaxChain ? len : articulation::kMaxChain) - 1; c >= 0; --c)
		{
			const int i = chain[c];
			const float zi = z[c];
			int o = factorIndex[i] + 1;
			int pIdx = c - 1;
			for (int j = parent[i]; j >= 0; j = parent[j], ++o)
			{
				while (pIdx >= 0 && chain[pIdx] > j) --pIdx;
				if (pIdx >= 0 && chain[pIdx] == j)
					z[pIdx] -= r.factor[o * r.stride] * zi;
			}
		}
		float inv = 0.f;
		for (int c = 0; c < len && c < articulation::kMaxChain; ++c)
		{
			const float d = r.factor[factorIndex[chain[c]] * r.stride];
			if (d > 1.e-15f)
				inv += (z[c] * z[c]) / d;
		}
		return fmaxf(0.f, inv);
	}
	return 0.f;
}

// Exact O(n) generalized inverse mass v = M^-1 z for robot `inst` (safe in-place when out == in).
__device__ void solveRobotInverseMass(const ArtTables& t, int inst, const float* in, float* out,
									  spatial::Vec* Z, int maxBodies)
{
	(void)maxBodies;
	const ArtInstance& r = t.instances[inst];
	const ArtType& type = t.types[r.type];
	if (r.robot >= 0)
	{
		const robot::Robot rb = t.robot.robots[r.robot];
		const robot::Model m = t.robot.models[rb.model];
		const robot::Body* bodies = t.robot.bodies + m.firstBody;
		const float* response = rb.response;
		const float* base = response + 7 * m.numBodies;
		const float3 ref = make_float3(base[21], base[22], base[23]);
		const int baseDofs = m.floating ? 6 : 0;
		const int nb = m.numBodies;
		for (int i = 0; i < nb; ++i)
			Z[i] = spatial::zero();
		// Inward pass: leaves to root (bodies are depth-first, parent[i] < i).
		for (int i = nb - 1; i >= 1; --i)
		{
			const int dof = baseDofs + i - 1;
			const float* u = response + 7 * i;
			const float y = in[dof] - spatial::dot(artAxisAbout(r, dof, ref), Z[i]);
			out[dof] = y;
			const int p = bodies[i].parent;
			Z[p] = spatial::add(Z[p], spatial::add(Z[i], spatial::scale(y * u[6], spatial::load(u))));
		}
		// Base solve: Z[0] holds articulated bias from children; subtract base generalized impulse in[0..5].
		if (m.floating)
		{
			const spatial::Vec f0{make_float3(in[0], in[1], in[2]), make_float3(in[3], in[4], in[5])};
			const spatial::Vec Z0 = spatial::sub(Z[0], f0);
			const spatial::Vec a0 = spatial::scale(-1.f, spatial::choleskySolve(base, Z0));
			spatial::store(out, a0);
			Z[0] = a0;
		}
		else
		{
			Z[0] = spatial::zero();
		}
		// Outward pass: root to leaves; reuse Z[i] to hold body i's spatial acceleration a[i].
		for (int i = 1; i < nb; ++i)
		{
			const int dof = baseDofs + i - 1;
			const float* u = response + 7 * i;
			const spatial::Vec aParent = Z[bodies[i].parent];
			const float qdd = (out[dof] - spatial::dot(aParent, spatial::load(u))) * u[6];
			out[dof] = qdd;
			Z[i] = spatial::add(aParent, spatial::scale(qdd, artAxisAbout(r, dof, ref)));
		}
		return;
	}
	// External robot with M = L^T D L factorization.
	const int n = type.numDofs;
	if (!r.factor)
	{
		for (int i = 0; i < n; ++i) out[i] = 0.f;
		return;
	}
	const int* parent = t.pool + type.parent;
	const int* factorIndex = t.pool + type.factorIndex;
	const float* factor = r.factor;
	const int stride = r.stride;
	for (int i = 0; i < n; ++i) out[i] = in[i];
	for (int i = n - 1; i >= 0; --i)
	{
		const float yi = out[i];
		int o = factorIndex[i] + 1;
		for (int j = parent[i]; j >= 0; j = parent[j], ++o)
			out[j] -= factor[o * stride] * yi;
	}
	for (int i = 0; i < n; ++i)
	{
		const float d = factor[factorIndex[i] * stride];
		out[i] = d > 1.e-15f ? out[i] / d : 0.f;
	}
	for (int i = 0; i < n; ++i)
	{
		float xi = out[i];
		int o = factorIndex[i] + 1;
		for (int j = parent[i]; j >= 0; j = parent[j], ++o)
			xi -= factor[o * stride] * out[j];
		out[i] = xi;
	}
}

// Adapted from tiny-differentiable-simulator/src/newton/newton_kernel.h,
// nw_kbimp (REFSAFE). Keep the standalone Bullet 4 build independent of TDS.
__device__ void kbimp(const Settings& opt, float dt, float pos, float& k, float& b, float& imp)
{
	const float* sr = opt.solref;
	const float* si = opt.solimp;
	const float tc = fmaxf(sr[0],2.f*dt), dr = sr[1];
	const float low = fminf(.9999f,fmaxf(.0001f,si[0])), high = fminf(.9999f,fmaxf(.0001f,si[1]));
	const float mid = fminf(.9999f,fmaxf(.0001f,si[3])), power = si[4];
	k = sr[0] <= 0 ? -sr[0]/(high*high) : 1.f/fmaxf(1.e-15f,high*high*tc*tc*dr*dr);
	b = sr[1] <= 0 ? -sr[1]/high : 2.f/(high*tc);
	const float x = fminf(1.f,fabsf(pos)/fmaxf(1.e-15f,si[2]));
	float y = x;
	if (power > 1.f && x > 0.f && x < 1.f)
		y = x <= mid ? mid*powf(x/mid,power) : 1.f-(1.f-mid)*powf((1.f-x)/(1.f-mid),power);
	imp = si[2] <= 1.e-15f ? .5f*(low+high) : low + y*(high-low);
}

// Prepare one contact manifold m (compacting its 0..4 valid points into SoA planes).
template <bool kHasRobots>
__device__ void prepareManifold(const Work& w, int m, const b4_cuContact4Data* contacts, float dt,
								const V* before, const float* qdBefore, const Settings& opt)
{
	const auto& c = contacts[m];
	int rawCount = int(c.m_worldNormalOnB.w);
	if (rawCount > 4) rawCount = 4;
	const int a = abs(c.m_bodyAPtrAndSignBit), b = abs(c.m_bodyBPtrAndSignBit);
	const bool bad = rawCount <= 0 || a == b || unsigned(a) >= unsigned(w.nb) || unsigned(b) >= unsigned(w.nb) ||
					 b4_cuDot3F4(c.m_worldNormalOnB, c.m_worldNormalOnB) < 1.e-16f;
	if (bad)
	{
		w.header[m] = make_int4(0, 0, 0, 0);
		w.activeMask[m] = 0u;
		w.lineWeight[m] = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		return;
	}

	int instA = -1, linkA = -1, instB = -1, linkB = -1;
	if (kHasRobots && w.nr > 0 && w.art.bodyLinks)
	{
		if (a < w.art.numBodies) { instA = w.art.bodyLinks[a].x; linkA = w.art.bodyLinks[a].y; }
		if (b < w.art.numBodies) { instB = w.art.bodyLinks[b].x; linkB = w.art.bodyLinks[b].y; }
		if (instA >= 0 && instA == instB && linkA == linkB)
		{
			w.header[m] = make_int4(0, 0, 0, 0);
			w.activeMask[m] = 0u;
			w.lineWeight[m] = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
			return;
		}
	}

	const auto& A = w.bodies[a];
	const auto& B = w.bodies[b];
	const F n = b4_cuFastNormalize4(c.m_worldNormalOnB);
	const F axis = fabsf(n.x) < .7f ? b4_cuMakeFloat4(1, 0, 0) : b4_cuMakeFloat4(0, 1, 0);
	const F t = b4_cuFastNormalize4(b4_cuCross3(n, axis));
	const F s = b4_cuCross3(n, t);

	float pairMu = fminf(10.f, fmaxf(0.f, A.m_frictionCoeff * B.m_frictionCoeff));
	if (kHasRobots && instA >= 0 && instA == instB && w.art.selfFriction >= 0.f)
		pairMu = fminf(10.f, pairMu * w.art.selfFriction);

	const V vFreeA = (kHasRobots && instA >= 0)
		? linkSpatialVelocity(w.art, instA, linkA, w.art.instances[instA].qd, w.art.instances[instA].stride)
		: V{A.m_linVel, A.m_angVel};
	const V vFreeB = (kHasRobots && instB >= 0)
		? linkSpatialVelocity(w.art, instB, linkB, w.art.instances[instB].qd, w.art.instances[instB].stride)
		: V{B.m_linVel, B.m_angVel};
	const V vInitA = (kHasRobots && instA >= 0)
		? linkSpatialVelocity(w.art, instA, linkA, qdBefore + w.dofOffsets[instA], 1)
		: before[a];
	const V vInitB = (kHasRobots && instB >= 0)
		? linkSpatialVelocity(w.art, instB, linkB, qdBefore + w.dofOffsets[instB], 1)
		: before[b];

	const F refA = (kHasRobots && instA >= 0)
		? b4_cuMakeFloat4(w.art.instances[instA].origin.x, w.art.instances[instA].origin.y, w.art.instances[instA].origin.z, 0.f)
		: A.m_pos;
	const F refB = (kHasRobots && instB >= 0)
		? b4_cuMakeFloat4(w.art.instances[instB].origin.x, w.art.instances[instB].origin.y, w.art.instances[instB].origin.z, 0.f)
		: B.m_pos;

	int valid = 0;
	F lw = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	const size_t stride = (size_t)w.stride;
	for (int raw = 0; raw < rawCount; ++raw)
	{
		float pos = c.m_worldPosB[raw].w;
		const F point = c.m_worldPosB[raw].xyz() + n * (.5f * pos);
		const F ra = point - refA;
		const F rb = point - refB;

		const float invA = (kHasRobots && instA >= 0) ? robotLinkNormalInvMass(w.art, instA, linkA, point, n) : A.m_invMass;
		const float invB = (kHasRobots && instB >= 0) ? robotLinkNormalInvMass(w.art, instB, linkB, point, n) : B.m_invMass;
		const float inv = invA + invB;
		if (inv <= 0.f) continue;

		// The lever arms use the physical midpoint. Only the normal gap is shifted.
		pos -= opt.restOffset;
		float mu = pairMu;
		const F freeVel = (vFreeA.linear + b4_cuCross3(vFreeA.angular, ra)) -
						  (vFreeB.linear + b4_cuCross3(vFreeB.angular, rb));
		const F initVel = (vInitA.linear + b4_cuCross3(vInitA.angular, ra)) -
						  (vInitB.linear + b4_cuCross3(vInitB.angular, rb));

		float k, damping, imp;
		kbimp(opt, dt, pos, k, damping, imp);
		F bias;
		// A speculative gap permits closing by pos over the step. It must not
		// produce a friction force for pure tangential motion before impact.
		if (pos > 0.f)
		{
			mu = 0.f;
			const float g0 = b4_cuDot3F4(n, freeVel) + pos / dt;
			bias = b4_cuMakeFloat4(g0, g0, g0, g0);
		}
		else
		{
			const F v = project(n, t, s, mu, initVel);
			bias = project(n, t, s, mu, freeVel - initVel) + v * (dt * damping);
			for (int j = 0; j < 4; ++j) bias.s[j] += dt * k * imp * pos;
		}
		// Four pyramid edges, impratio = 1. A frictionless point has one
		// normal row, represented by four equal copies at quarter weight.
		const float mu2 = mu * mu;
		const float iw = inv * (mu2 > 0.f ? 2.f * mu2 * (1.f + mu2) : 4.f);
		const float weight = imp / fmaxf(1.e-15f, iw * (1.f - imp));
		if (weight <= 0.f) continue;

		const size_t slot = (size_t)valid * stride + (size_t)m;
		w.ra[slot] = b4_cuMakeFloat4(ra.x, ra.y, ra.z, mu);
		w.rb[slot] = b4_cuMakeFloat4(rb.x, rb.y, rb.z, weight);
		w.bias[slot] = bias;
		lw.s[valid] = weight;
		++valid;
	}

	int flags = 0;
	if (kHasRobots && instA >= 0) flags |= kRobotA;
	else if (A.m_invMass > 0.f) flags |= kDynA;
	if (kHasRobots && instB >= 0) flags |= kRobotB;
	else if (B.m_invMass > 0.f) flags |= kDynB;

	w.header[m] = valid > 0 ? make_int4(a, b, valid, flags) : make_int4(0, 0, 0, 0);
	w.activeMask[m] = 0u;
	w.lineWeight[m] = lw;
	if (valid > 0)
	{
		w.n[m] = n;
		w.t[m] = t;
		if (kHasRobots && w.robotHeader)
			w.robotHeader[m] = make_int4(instA, linkA, instB, linkB);
	}
}

// Effective angular inverse mass (r x axis)^T I^-1 (r x axis) for a rigid body along a world axis.
__device__ __forceinline__ float bodyAxisAngInvMass(const BodyInertia& in, F r, F axis)
{
	const F c = b4_cuCross3(r, axis);
	const auto& m = in.m_invInertiaWorld.m_row;
	const F ic = b4_cuMakeFloat4(b4_cuDot3F4(m[0], c), b4_cuDot3F4(m[1], c), b4_cuDot3F4(m[2], c), 0.f);
	return fmaxf(0.f, b4_cuDot3F4(c, ic));
}

// Prepare one bilateral point-to-point joint (e.g. interactive pick anchor) as a 3-DOF quadratic penalty.
__device__ void prepareP2POne(const Work& w, int j, const b4_GpuGenericConstraint* joints, float dt,
							  const V* before, const Settings& opt)
{
	P2PData& p = w.p2p[j];
	const int slot = w.nm + j;
	const auto& c = joints[j];
	const int a = c.m_rbA, b = c.m_rbB;
	const bool bad = !(c.m_flags & 1) || a == b || unsigned(a) >= unsigned(w.nb) || unsigned(b) >= unsigned(w.nb) ||
					 isProxy(w, a) || isProxy(w, b);
	if (bad)
	{
		p.a = p.b = p.flags = p.pad = 0;
		p.weight = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		w.activeMask[slot] = 0u;
		return;
	}
	const auto& A = w.bodies[a];
	const auto& B = w.bodies[b];
	int flags = 0;
	if (A.m_invMass > 0.f) flags |= kDynA;
	if (B.m_invMass > 0.f) flags |= kDynB;
	if (!flags)
	{
		p.a = p.b = p.flags = p.pad = 0;
		p.weight = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		w.activeMask[slot] = 0u;
		return;
	}

	const F ra = b4_cuQuatRotate(A.m_quat, c.m_pivotInA);
	const F rb = b4_cuQuatRotate(B.m_quat, c.m_pivotInB);
	const F err = (A.m_pos + ra) - (B.m_pos + rb);
	const float errLen = sqrtf(fmaxf(0.f, b4_cuDot3F4(err, err)));

	float k, damping, imp;
	kbimp(opt, dt, errLen, k, damping, imp);

	const F vFree = (A.m_linVel + b4_cuCross3(A.m_angVel, ra)) - (B.m_linVel + b4_cuCross3(B.m_angVel, rb));
	const F vInit = (before[a].linear + b4_cuCross3(before[a].angular, ra)) -
					(before[b].linear + b4_cuCross3(before[b].angular, rb));
	const F bias = (vFree - vInit) + vInit * (dt * damping) + err * (dt * k * imp);

	const F axes[3] = {b4_cuMakeFloat4(1.f, 0.f, 0.f, 0.f),
					   b4_cuMakeFloat4(0.f, 1.f, 0.f, 0.f),
					   b4_cuMakeFloat4(0.f, 0.f, 1.f, 0.f)};
	F weight = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	for (int d = 0; d < 3; ++d)
	{
		float inv = 0.f;
		if (flags & kDynA) inv += A.m_invMass + bodyAxisAngInvMass(w.inertia[a], ra, axes[d]);
		if (flags & kDynB) inv += B.m_invMass + bodyAxisAngInvMass(w.inertia[b], rb, axes[d]);
		weight.s[d] = inv > 0.f ? imp / fmaxf(1.e-15f, inv * (1.f - imp)) : 0.f;
	}

	p.a = a;
	p.b = b;
	p.flags = flags;
	p.pad = 0;
	p.ra = ra;
	p.rb = rb;
	p.bias = bias;
	p.weight = weight;
	p.gap = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	p.slope = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	w.activeMask[slot] = 1u;
}

__global__ void saveVelocity(int count, const b4_RigidBodyCL* bodies, V* before)
{
	int i = blockIdx.x*blockDim.x + threadIdx.x;
	if (i < count) before[i] = {bodies[i].m_linVel,bodies[i].m_angVel};
}

__global__ void saveRobotVelocity(ArtTables art, const int* dofOffsets, float* qdBefore)
{
	int inst = blockIdx.x * blockDim.x + threadIdx.x;
	if (inst >= art.numInstances) return;
	const ArtInstance& r = art.instances[inst];
	const int n = art.types[r.type].numDofs;
	float* dst = qdBefore + dofOffsets[inst];
	for (int d = 0; d < n; ++d)
		dst[d] = r.qd[d * r.stride];
}

enum Phase { Gradient, Hessian };

// ---------------------------------------------------------------------------
// Deterministic CUDA kernels (zero float atomics: sorted CSR gather + ordered block partials)
// ---------------------------------------------------------------------------
#ifndef B4_CPU

constexpr int kBlock = 128;
constexpr int kRobotBlock = 64;

template <bool kHasRobots>
__global__ void prepareKernel(Work w, const b4_cuContact4Data* contacts, float dt,
							  const V* before, const float* qdBefore, Settings opt)
{
	const int m = blockIdx.x * blockDim.x + threadIdx.x;
	if (m >= activeManifolds(w)) return;
	prepareManifold<kHasRobots>(w, m, contacts, dt, before, qdBefore, opt);
	const int4 hdr = w.header[m];
	if (hdr.z <= 0) return;
	const int flags = hdr.w;
	if (flags & kDynA) atomicAdd(&w.bodyCounts[hdr.x], 1);
	if (flags & kDynB) atomicAdd(&w.bodyCounts[hdr.y], 1);
	if (kHasRobots && (flags & (kRobotA | kRobotB)))
	{
		const int4 rhdr = w.robotHeader[m];
		if (flags & kRobotA) atomicAdd(&w.robotCounts[rhdr.x], 1);
		if (flags & kRobotB) atomicAdd(&w.robotCounts[rhdr.z], 1);
	}
}

__global__ void prepareP2PKernel(Work w, const b4_GpuGenericConstraint* joints, float dt,
								 const V* before, Settings opt)
{
	const int j = blockIdx.x * blockDim.x + threadIdx.x;
	if (j >= w.nj) return;
	prepareP2POne(w, j, joints, dt, before, opt);
	const P2PData& p = w.p2p[j];
	if (p.flags & kDynA) atomicAdd(&w.bodyCounts[p.a], 1);
	if (p.flags & kDynB) atomicAdd(&w.bodyCounts[p.b], 1);
}

__global__ void fillP2PAdjKernel(Work w)
{
	const int j = blockIdx.x * blockDim.x + threadIdx.x;
	if (j >= w.nj) return;
	const P2PData& p = w.p2p[j];
	if (!p.flags) return;
	const unsigned int enc = ((unsigned int)(w.nm + j)) << 1;
	if (p.flags & kDynA) w.bodyAdj[atomicAdd(&w.bodyCursor[p.a], 1)] = enc;
	if (p.flags & kDynB) w.bodyAdj[atomicAdd(&w.bodyCursor[p.b], 1)] = enc | 1u;
}

template <int phase>
__global__ void p2pWrenchKernel(Work w, int slot)
{
	const auto& state = *w.state;
	if (state.done || (phase == Hessian && state.solved[slot])) return;
	const int j = blockIdx.x * blockDim.x + threadIdx.x;
	if (j >= w.nj) return;
	P2PData& p = w.p2p[j];
	if (!p.flags) return;
	const V va = w.velocity[p.a];
	const V vb = w.velocity[p.b];
	const F vrel = (va.linear - vb.linear) + b4_cuCross3(va.angular, p.ra) - b4_cuCross3(vb.angular, p.rb);
	F f;
	if (phase == Gradient)
	{
		const F gap = vrel + p.bias;
		p.gap = gap;
		f = b4_cuMakeFloat4(p.weight.x * gap.x, p.weight.y * gap.y, p.weight.z * gap.z, 0.f);
	}
	else
	{
		f = b4_cuMakeFloat4(p.weight.x * vrel.x, p.weight.y * vrel.y, p.weight.z * vrel.z, 0.f);
	}
	const int m = w.nm + j;
	w.wForce[m] = f;
	w.wTorqueA[m] = b4_cuCross3(p.ra, f);
	w.wTorqueB[m] = b4_cuCross3(p.rb, f);
}

__global__ void p2pLineSlopeKernel(Work w)
{
	if (w.state->done) return;
	const int j = blockIdx.x * blockDim.x + threadIdx.x;
	if (j >= w.nj) return;
	P2PData& p = w.p2p[j];
	if (!p.flags) return;
	const V va = w.velocity[p.a];
	const V vb = w.velocity[p.b];
	p.slope = (va.linear - vb.linear) + b4_cuCross3(va.angular, p.ra) - b4_cuCross3(vb.angular, p.rb);
}

template <bool kHasRobots>
__global__ void fillAdjKernel(Work w)
{
	const int m = blockIdx.x * blockDim.x + threadIdx.x;
	if (m >= activeManifolds(w)) return;
	const int4 hdr = w.header[m];
	if (hdr.z <= 0) return;
	const int flags = hdr.w;
	const unsigned int enc = ((unsigned int)m) << 1;
	if (flags & kDynA) w.bodyAdj[atomicAdd(&w.bodyCursor[hdr.x], 1)] = enc;
	if (flags & kDynB) w.bodyAdj[atomicAdd(&w.bodyCursor[hdr.y], 1)] = enc | 1u;
	if (kHasRobots && (flags & (kRobotA | kRobotB)))
	{
		const int4 rhdr = w.robotHeader[m];
		if (flags & kRobotA) w.robotAdj[atomicAdd(&w.robotCursor[rhdr.x], 1)] = enc;
		if (flags & kRobotB) w.robotAdj[atomicAdd(&w.robotCursor[rhdr.z], 1)] = enc | 1u;
	}
}

__device__ void sortU32Slice(unsigned int* arr, int n)
{
	if (n <= 1) return;
	if (n <= 32)
	{
		for (int i = 1; i < n; ++i)
		{
			const unsigned int key = arr[i];
			int j = i - 1;
			while (j >= 0 && arr[j] > key)
			{
				arr[j + 1] = arr[j];
				--j;
			}
			arr[j + 1] = key;
		}
		return;
	}
	// In-place max-heapsort (O(n log n), zero auxiliary memory).
	auto siftDown = [&](int start, int end) {
		int root = start;
		while (2 * root + 1 < end)
		{
			int child = 2 * root + 1;
			if (child + 1 < end && arr[child] < arr[child + 1]) ++child;
			if (arr[root] >= arr[child]) break;
			const unsigned int tmp = arr[root];
			arr[root] = arr[child];
			arr[child] = tmp;
			root = child;
		}
	};
	for (int start = n / 2 - 1; start >= 0; --start)
		siftDown(start, n);
	for (int end = n - 1; end > 0; --end)
	{
		const unsigned int tmp = arr[0];
		arr[0] = arr[end];
		arr[end] = tmp;
		siftDown(0, end);
	}
}

__global__ void sortAdjKernel(int count, const int* offsets, unsigned int* adj)
{
	const int i = blockIdx.x * blockDim.x + threadIdx.x;
	if (i >= count) return;
	const int begin = offsets[i], end = offsets[i + 1];
	sortU32Slice(adj + begin, end - begin);
}

template <int phase, bool kHasRobots>
__global__ void rowsWrenchKernel(Work w, int slot)
{
	const auto& state = *w.state;
	if (state.done || (phase == Hessian && state.solved[slot])) return;
	const int m = blockIdx.x * blockDim.x + threadIdx.x;
	if (m >= activeManifolds(w)) return;

	unsigned int mask = 0u;
	if (phase == Hessian)
	{
		mask = w.activeMask[m];
		if (!mask) return;
	}
	const int4 hdr = w.header[m];
	const int count = hdr.z;
	if (count <= 0) return;

	const int a = hdr.x, b = hdr.y, flags = hdr.w;
	V va, vb;
	if (kHasRobots && (flags & (kRobotA | kRobotB)))
	{
		const int4 rhdr = w.robotHeader[m];
		va = (flags & kRobotA) ? linkSpatialVelocity(w.art, rhdr.x, rhdr.y, w.rvel + w.dofOffsets[rhdr.x], 1) : w.velocity[a];
		vb = (flags & kRobotB) ? linkSpatialVelocity(w.art, rhdr.z, rhdr.w, w.rvel + w.dofOffsets[rhdr.z], 1) : w.velocity[b];
	}
	else
	{
		va = w.velocity[a];
		vb = w.velocity[b];
	}

	const F n = w.n[m];
	const F t = w.t[m];
	const F s = b4_cuCross3(n, t);
	const size_t stride = (size_t)w.stride;

	F forceSum = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	F torqueA = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	F torqueB = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	unsigned int newMask = 0u;

	for (int k = 0; k < count; ++k)
	{
		const unsigned int pmask = phase == Hessian ? ((mask >> (4 * k)) & 0xFu) : 0xFu;
		if (phase == Hessian && !pmask) continue;

		const size_t pSlot = (size_t)k * stride + (size_t)m;
		const F ra = w.ra[pSlot];
		const F rb = w.rb[pSlot];
		const float mu = ra.w;
		const float weight = rb.w;

		const F vrel = (va.linear - vb.linear) + b4_cuCross3(va.angular, ra) - b4_cuCross3(vb.angular, rb);
		F f = project(n, t, s, mu, vrel);

		if (phase == Gradient)
		{
			const F gap = f + w.bias[pSlot];
			w.gap[pSlot] = gap;
			unsigned int km = 0u;
			#pragma unroll
			for (int j = 0; j < 4; ++j)
			{
				if (gap.s[j] < 0.f)
				{
					km |= (1u << j);
					f.s[j] = weight * gap.s[j];
				}
				else
				{
					f.s[j] = 0.f;
				}
			}
			newMask |= (km << (4 * k));
			if (!km) continue;
		}
		else
		{
			#pragma unroll
			for (int j = 0; j < 4; ++j)
				f.s[j] = (pmask & (1u << j)) ? (weight * f.s[j]) : 0.f;
		}

		const F force = n * (f.x + f.y + f.z + f.w) + t * (mu * (f.x - f.y)) + s * (mu * (f.z - f.w));
		forceSum += force;
		torqueA += b4_cuCross3(ra, force);
		torqueB += b4_cuCross3(rb, force);
	}

	if (phase == Gradient)
	{
		w.activeMask[m] = newMask;
		if (!newMask) return;
	}

	w.wForce[m] = forceSum;
	w.wTorqueA[m] = torqueA;
	w.wTorqueB[m] = torqueB;
}

__device__ __forceinline__ void accumulateBodyWrenchesGpu(const Work& w, int i, V& acc)
{
	const int begin = w.bodyOffsets[i], end = w.bodyOffsets[i + 1];
	for (int k = begin; k < end; ++k)
	{
		const unsigned int e = w.bodyAdj[k];
		const int m = (int)(e >> 1);
		if (!w.activeMask[m]) continue;
		const F f = w.wForce[m];
		if ((e & 1u) == 0u)
		{
			const F ta = w.wTorqueA[m];
			acc.linear.x += f.x; acc.linear.y += f.y; acc.linear.z += f.z;
			acc.angular.x += ta.x; acc.angular.y += ta.y; acc.angular.z += ta.z;
		}
		else
		{
			const F tb = w.wTorqueB[m];
			acc.linear.x -= f.x; acc.linear.y -= f.y; acc.linear.z -= f.z;
			acc.angular.x -= tb.x; acc.angular.y -= tb.y; acc.angular.z -= tb.z;
		}
	}
}

__device__ __forceinline__ void accumulateRobotWrenchesGpu(const Work& w, int inst, float* ry)
{
	const int begin = w.robotOffsets[inst], end = w.robotOffsets[inst + 1];
	for (int k = begin; k < end; ++k)
	{
		const unsigned int e = w.robotAdj[k];
		const int m = (int)(e >> 1);
		if (!w.activeMask[m]) continue;
		const int4 rhdr = w.robotHeader[m];
		const F f = w.wForce[m];
		if ((e & 1u) == 0u)
			scatterLinkWrench(w.art, rhdr.x, rhdr.y, f, w.wTorqueA[m], ry);
		else
			scatterLinkWrench(w.art, rhdr.z, rhdr.w, -f, -w.wTorqueB[m], ry);
	}
}

__global__ void rowsLineKernel(Work w)
{
	const auto& state = *w.state;
	if (state.done || state.accepted) return;
	const int limit = activeManifolds(w);
	if (int(blockIdx.x * kBlock) >= limit) return;

	const int m = blockIdx.x * kBlock + threadIdx.x;
	float gSum = 0.f, hSum = 0.f;
	if (m < limit)
	{
		const F wt = w.lineWeight[m];
		const float alpha = state.alpha;
		const size_t stride = (size_t)w.stride;
		#pragma unroll
		for (int k = 0; k < 4; ++k)
		{
			const float wk = wt.s[k];
			if (wk == 0.f) break;
			const size_t slot = (size_t)k * stride + (size_t)m;
			const F gap = w.gap[slot];
			const F slope = w.slope[slot];
			float g = 0.f, h = 0.f;
			#pragma unroll
			for (int j = 0; j < 4; ++j)
			{
				const float sl = slope.s[j];
				const float gp = gap.s[j] + alpha * sl;
				if (gp < 0.f) { g += gp * sl; h += sl * sl; }
			}
			gSum += wk * g;
			hSum += wk * h;
		}
	}
	blockReduceSum2<kBlock>(gSum, hSum);
	if (threadIdx.x == 0)
	{
		w.partialsA[blockIdx.x] = gSum;
		w.partialsB[blockIdx.x] = hSum;
	}
}

template <bool kHasRobots>
__global__ void lineSlopeKernel(Work w)
{
	if (w.state->done) return;
	const int m = blockIdx.x * blockDim.x + threadIdx.x;
	if (m >= activeManifolds(w)) return;
	const int4 hdr = w.header[m];
	const int count = hdr.z;
	if (count <= 0) return;

	const int a = hdr.x, b = hdr.y, flags = hdr.w;
	V va, vb;
	if (kHasRobots && (flags & (kRobotA | kRobotB)))
	{
		const int4 rhdr = w.robotHeader[m];
		va = (flags & kRobotA) ? linkSpatialVelocity(w.art, rhdr.x, rhdr.y, w.rvel + w.dofOffsets[rhdr.x], 1) : w.velocity[a];
		vb = (flags & kRobotB) ? linkSpatialVelocity(w.art, rhdr.z, rhdr.w, w.rvel + w.dofOffsets[rhdr.z], 1) : w.velocity[b];
	}
	else
	{
		va = w.velocity[a];
		vb = w.velocity[b];
	}

	const F n = w.n[m];
	const F t = w.t[m];
	const F s = b4_cuCross3(n, t);
	const size_t stride = (size_t)w.stride;
	for (int k = 0; k < count; ++k)
	{
		const size_t slot = (size_t)k * stride + (size_t)m;
		const F ra = w.ra[slot];
		const F rb = w.rb[slot];
		const F vrel = (va.linear - vb.linear) + b4_cuCross3(va.angular, ra) - b4_cuCross3(vb.angular, rb);
		w.slope[slot] = project(n, t, s, ra.w, vrel);
	}
}

// ---------------------------------------------------------------------------
// Rigid body CG / Newton kernels (CUDA, deterministic zero-atomic)
// ---------------------------------------------------------------------------

__global__ void initGradient(Work w)
{
	int i = blockIdx.x*blockDim.x + threadIdx.x;
	if (i >= w.nb || w.state->done) return;
	if (isProxy(w, i)) { w.velocity[i] = {}; return; }
	w.velocity[i] = applyInverse(w,i,w.x[i]);
}
__global__ void gatherGradientInitCG(Work w)
{
	if (w.state->done) return;
	int i = blockIdx.x*kBlock + threadIdx.x;
	float val = 0.f;
	if (i < w.nb)
	{
		if (isProxy(w, i))
		{
			w.gradient[i] = w.step[i] = w.residual[i] = w.direction[i] = w.product[i] = w.velocity[i] = {};
		}
		else
		{
			V g = w.x[i];
			accumulateBodyWrenchesGpu(w, i, g);
			w.gradient[i] = g;
			V r = {-g.linear, -g.angular};
			w.step[i] = {};
			w.residual[i] = w.direction[i] = r;
			V v = applyInverse(w, i, r);
			w.velocity[i] = v;
			val = dot(r, v);
		}
	}
	val = blockReduceSum<kBlock>(val);
	if (threadIdx.x == 0) w.partialsA[blockIdx.x] = val;
}
__global__ void checkGradient(Work w, int iteration, float tolerance)
{
	auto* s = w.state;
	if (s->done) return;
	float v = 0.f;
	for (int i = threadIdx.x; i < w.nbBlk; i += kBlock) v += w.partialsA[i];
	if (w.nr > 0)
		for (int i = threadIdx.x; i < w.nrBlk; i += kBlock) v += w.robotPartialsA[i];
	const float n0 = blockReduceSum<kBlock>(v);
	if (threadIdx.x == 0)
	{
		s->norm[0] = n0;
		if (!iteration) s->initial = n0;
		s->done = n0 <= fmaxf(1.e-25f, s->initial * tolerance * tolerance);
		s->threshold = fmaxf(1.e-25f, n0 * 1.e-10f);
		s->solved[0] = s->solved[1] = false;
		s->accepted = false;
		s->norm[1] = 0.f;
		s->curvature[0] = s->curvature[1] = 0.f;
		s->linear = s->quadratic = s->deriv = s->hess = s->lo = 0.f;
		s->alpha = s->hi = 1.f;
	}
}
__global__ void gatherHessianCurvature(Work w, int cur)
{
	if (w.state->done || w.state->solved[cur]) return;
	int i = blockIdx.x*kBlock + threadIdx.x;
	float val = 0.f;
	if (i < w.nb && !isProxy(w, i))
	{
		V prod = w.direction[i];
		accumulateBodyWrenchesGpu(w, i, prod);
		w.product[i] = prod;
		val = dot(w.velocity[i], prod);
	}
	val = blockReduceSum<kBlock>(val);
	if (threadIdx.x == 0) w.partialsA[blockIdx.x] = val;
}
__global__ void updateCG(Work w, int cur)
{
	auto& s = *w.state;
	if (s.done || s.solved[cur]) return;
	const float curv = reducePartialsBroadcast<kBlock>(
		w.partialsA, w.nbBlk, w.nr > 0 ? w.robotPartialsA : nullptr, w.nr > 0 ? w.nrBlk : 0);
	if (blockIdx.x == 0 && threadIdx.x == 0) s.curvature[cur] = curv;
	if (!(curv > 0.f)) return;
	int i = blockIdx.x*kBlock + threadIdx.x;
	float val = 0.f;
	if (i < w.nb && !isProxy(w, i))
	{
		const float a = s.norm[cur] / curv;
		w.step[i] = plus(w.step[i],w.direction[i],a);
		V r = plus(w.residual[i],w.product[i],-a);
		w.residual[i] = r;
		val = dot(r, applyInverse(w,i,r));
	}
	val = blockReduceSum<kBlock>(val);
	if (threadIdx.x == 0) w.partialsB[blockIdx.x] = val;
}
__global__ void nextCG(Work w, int cur)
{
	auto& s = *w.state;
	if (s.done) return;
	const int nxt = cur ^ 1;
	const float curv = s.curvature[cur];
	if (s.solved[cur] || !(curv > 0.f))
	{
		if (blockIdx.x == 0 && threadIdx.x == 0) s.solved[nxt] = true;
		return;
	}
	const float newNorm = reducePartialsBroadcast<kBlock>(
		w.partialsB, w.nbBlk, w.nr > 0 ? w.robotPartialsB : nullptr, w.nr > 0 ? w.nrBlk : 0);
	const bool nowSolved = newNorm <= s.threshold;
	if (blockIdx.x == 0 && threadIdx.x == 0)
	{
		s.norm[nxt] = newNorm;
		s.solved[nxt] = nowSolved;
	}
	if (nowSolved) return;
	int i = blockIdx.x*kBlock + threadIdx.x;
	if (i >= w.nb || isProxy(w, i)) return;
	V d = plus(w.residual[i], w.direction[i], newNorm / s.norm[cur]);
	w.direction[i] = d;
	w.velocity[i] = applyInverse(w,i,d);
}
__global__ void lineMass(Work w)
{
	if (w.state->done) return;
	int i = blockIdx.x*kBlock + threadIdx.x;
	float lin = 0.f, quad = 0.f;
	if (i < w.nb && !isProxy(w, i))
	{
		V v = applyInverse(w,i,w.step[i]);
		w.velocity[i] = v;
		lin = dot(w.x[i], v);
		quad = dot(w.step[i], v);
	}
	blockReduceSum2<kBlock>(lin, quad);
	if (threadIdx.x == 0)
	{
		w.partialsA[blockIdx.x] = lin;
		w.partialsB[blockIdx.x] = quad;
	}
}
__global__ void sumLineMass(Work w)
{
	auto* s = w.state;
	if (s->done) return;
	float lin = 0.f, quad = 0.f;
	for (int i = threadIdx.x; i < w.nbBlk; i += kBlock) { lin += w.partialsA[i]; quad += w.partialsB[i]; }
	if (w.nr > 0)
		for (int i = threadIdx.x; i < w.nrBlk; i += kBlock) { lin += w.robotPartialsA[i]; quad += w.robotPartialsB[i]; }
	blockReduceSum2<kBlock>(lin, quad);
	if (threadIdx.x == 0)
	{
		s->linear = lin;
		s->quadratic = quad;
	}
}
// Safeguarded Newton search on the piecewise quadratic restricted to [0,1].
// A negative derivative is always safe by convexity, even at the iteration cap.
__global__ void lineStep(Work w, bool last)
{
	auto* s = w.state;
	if (s->done || s->accepted) return;
	const int limit = activeManifolds(w);
	const int activeBlocks = (limit + kBlock - 1) / kBlock;
	float deriv = 0.f, hess = 0.f;
	for (int i = threadIdx.x; i < activeBlocks; i += kBlock)
	{
		deriv += w.partialsA[i];
		hess += w.partialsB[i];
	}
	const float alpha = s->alpha;
	for (int j = threadIdx.x; j < w.nj; j += kBlock)
	{
		const P2PData& p = w.p2p[j];
		if (!p.flags) continue;
		#pragma unroll
		for (int d = 0; d < 3; ++d)
		{
			const float wk = p.weight.s[d];
			const float sl = p.slope.s[d];
			const float gp = p.gap.s[d] + alpha * sl;
			deriv += wk * gp * sl;
			hess += wk * sl * sl;
		}
	}
	blockReduceSum2<kBlock>(deriv, hess);
	if (threadIdx.x == 0)
	{
		const float g = s->linear + s->alpha * s->quadratic + deriv;
		if ((s->alpha == 1.f && g <= 0.f) || fabsf(g) <= 1.e-6f * s->quadratic)
		{
			s->accepted = true;
			return;
		}
		if (g > 0.f) s->hi = s->alpha; else s->lo = s->alpha;
		float a = s->alpha - g / fmaxf(1.e-30f, s->quadratic + hess);
		if (!(a > s->lo && a < s->hi)) a = .5f * (s->lo + s->hi);
		s->alpha = last ? s->lo : a;
	}
}
__global__ void takeStep(Work w)
{
	int i = blockIdx.x*blockDim.x + threadIdx.x;
	if (i < w.nb && !w.state->done && !isProxy(w, i))
		w.x[i] = plus(w.x[i],w.step[i],w.state->alpha);
}
__global__ void apply(Work w)
{
	int i = blockIdx.x*blockDim.x + threadIdx.x;
	if (i >= w.nb || isProxy(w, i) || w.bodies[i].m_invMass <= 0.f) return;
	V dv = applyInverse(w,i,w.x[i]);
	w.bodies[i].m_linVel += dv.linear;
	w.bodies[i].m_angVel += dv.angular;
}

// ---------------------------------------------------------------------------
// Articulated robot CG / Newton kernels (CUDA, deterministic zero-atomic)
// ---------------------------------------------------------------------------

__global__ void initRobotGradient(Work w)
{
	int inst = blockIdx.x * blockDim.x + threadIdx.x;
	if (inst >= w.nr || w.state->done) return;
	const int off = w.dofOffsets[inst];
	solveRobotInverseMass(w.art, inst, w.rx + off, w.rvel + off, w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
}

__global__ void gatherRobotGradientInitCG(Work w)
{
	if (w.state->done) return;
	int inst = blockIdx.x * kRobotBlock + threadIdx.x;
	float localNorm = 0.f;
	if (inst < w.nr)
	{
		const int off = w.dofOffsets[inst];
		const int n = w.dofOffsets[inst + 1] - off;
		float* rg = w.rgrad + off;
		for (int d = 0; d < n; ++d) rg[d] = w.rx[off + d];
		accumulateRobotWrenchesGpu(w, inst, rg);
		for (int d = 0; d < n; ++d)
		{
			float r = -rg[d];
			w.rstep[off + d] = 0.f;
			w.rres[off + d] = w.rdir[off + d] = r;
		}
		solveRobotInverseMass(w.art, inst, w.rres + off, w.rvel + off, w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
		for (int d = 0; d < n; ++d)
			localNorm += w.rres[off + d] * w.rvel[off + d];
	}
	localNorm = blockReduceSum<kRobotBlock>(localNorm);
	if (threadIdx.x == 0) w.robotPartialsA[blockIdx.x] = localNorm;
}

__global__ void gatherRobotHessianCurvature(Work w, int cur)
{
	if (w.state->done || w.state->solved[cur]) return;
	int inst = blockIdx.x * kRobotBlock + threadIdx.x;
	float localCurv = 0.f;
	if (inst < w.nr)
	{
		const int off = w.dofOffsets[inst];
		const int n = w.dofOffsets[inst + 1] - off;
		float* rp = w.rprod + off;
		for (int d = 0; d < n; ++d) rp[d] = w.rdir[off + d];
		accumulateRobotWrenchesGpu(w, inst, rp);
		for (int d = 0; d < n; ++d)
			localCurv += w.rvel[off + d] * rp[d];
	}
	localCurv = blockReduceSum<kRobotBlock>(localCurv);
	if (threadIdx.x == 0) w.robotPartialsA[blockIdx.x] = localCurv;
}

__global__ void updateRobotCG(Work w, int cur)
{
	auto& s = *w.state;
	const float curv = s.curvature[cur];
	if (s.done || s.solved[cur] || !(curv > 0.f)) return;
	int inst = blockIdx.x * kRobotBlock + threadIdx.x;
	float localNorm = 0.f;
	if (inst < w.nr)
	{
		const int off = w.dofOffsets[inst];
		const int n = w.dofOffsets[inst + 1] - off;
		const float a = s.norm[cur] / curv;
		for (int d = 0; d < n; ++d)
		{
			w.rstep[off + d] += a * w.rdir[off + d];
			w.rres[off + d] -= a * w.rprod[off + d];
		}
		// Compute M^-1 r once per CG iteration; nextRobotCG reuses rminvr by linearity:
		// M^-1(r + beta * d) = M^-1 r + beta * (M^-1 d).
		solveRobotInverseMass(w.art, inst, w.rres + off, w.rminvr + off, w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
		for (int d = 0; d < n; ++d)
			localNorm += w.rres[off + d] * w.rminvr[off + d];
	}
	localNorm = blockReduceSum<kRobotBlock>(localNorm);
	if (threadIdx.x == 0) w.robotPartialsB[blockIdx.x] = localNorm;
}

__global__ void nextRobotCG(Work w, int cur)
{
	const auto& s = *w.state;
	const int nxt = cur ^ 1;
	int d = blockIdx.x * blockDim.x + threadIdx.x;
	if (d >= w.nd || s.done || s.solved[nxt]) return;
	const float beta = s.norm[nxt] / s.norm[cur];
	const float dir = w.rres[d] + beta * w.rdir[d];
	w.rdir[d] = dir;
	w.rvel[d] = w.rminvr[d] + beta * w.rvel[d];
}

__global__ void robotLineMass(Work w)
{
	if (w.state->done) return;
	int inst = blockIdx.x * kRobotBlock + threadIdx.x;
	float lin = 0.f, quad = 0.f;
	if (inst < w.nr)
	{
		const int off = w.dofOffsets[inst];
		const int n = w.dofOffsets[inst + 1] - off;
		solveRobotInverseMass(w.art, inst, w.rstep + off, w.rvel + off, w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
		for (int d = 0; d < n; ++d)
		{
			const float v = w.rvel[off + d];
			lin += w.rx[off + d] * v;
			quad += w.rstep[off + d] * v;
		}
	}
	blockReduceSum2<kRobotBlock>(lin, quad);
	if (threadIdx.x == 0)
	{
		w.robotPartialsA[blockIdx.x] = lin;
		w.robotPartialsB[blockIdx.x] = quad;
	}
}

__global__ void robotTakeStep(Work w)
{
	int d = blockIdx.x * blockDim.x + threadIdx.x;
	if (d < w.nd && !w.state->done)
		w.rx[d] += w.state->alpha * w.rstep[d];
}

__global__ void applyRobot(Work w)
{
	int inst = blockIdx.x * blockDim.x + threadIdx.x;
	if (inst >= w.nr) return;
	const int off = w.dofOffsets[inst];
	const int n = w.dofOffsets[inst + 1] - off;
	solveRobotInverseMass(w.art, inst, w.rx + off, w.rvel + off, w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
	const ArtInstance& r = w.art.instances[inst];
	for (int d = 0; d < n; ++d)
		r.qd[d * r.stride] += w.rvel[off + d];
}

void iterateCuda(Work w, Settings opt, cudaStream_t st)
{
	const int nb = w.nbBlk;
	const int nm = w.nm > 0 ? 1 + (w.nm - 1) / kBlock : 0;
	const int njBlk = w.nj > 0 ? 1 + (w.nj - 1) / 64 : 0;
	const bool hasRobots = w.nr > 0 && w.nd > 0;
	const int nrBlk = w.nrBlk;
	const int ndBlk = w.ndBlk;
	for (int j = 0; j < opt.iterations; ++j)
	{
		{
			B4_PROFILE("primal_newton::gradient");
			B4_LAUNCH(initGradient, nb, kBlock, 0, st)(w);
			if (hasRobots) B4_LAUNCH(initRobotGradient, nrBlk, kRobotBlock, 0, st)(w);
			if (nm > 0)
			{
				if (hasRobots)
					B4_LAUNCH((rowsWrenchKernel<Gradient, true>), nm, kBlock, 0, st)(w, 0);
				else
					B4_LAUNCH((rowsWrenchKernel<Gradient, false>), nm, kBlock, 0, st)(w, 0);
			}
			if (njBlk > 0) B4_LAUNCH(p2pWrenchKernel<Gradient>, njBlk, 64, 0, st)(w, 0);
			B4_LAUNCH_COOP(gatherGradientInitCG, nb, kBlock, 0, st)(w);
			if (hasRobots) B4_LAUNCH_COOP(gatherRobotGradientInitCG, nrBlk, kRobotBlock, 0, st)(w);
			B4_LAUNCH_COOP(checkGradient, 1, kBlock, 0, st)(w, j, opt.tolerance);
		}
		{
			B4_PROFILE("primal_newton::cg");
			for (int k = 0; k < opt.cgIterations; ++k)
			{
				const int cur = k & 1;
				if (nm > 0)
				{
					if (hasRobots)
						B4_LAUNCH((rowsWrenchKernel<Hessian, true>), nm, kBlock, 0, st)(w, cur);
					else
						B4_LAUNCH((rowsWrenchKernel<Hessian, false>), nm, kBlock, 0, st)(w, cur);
				}
				if (njBlk > 0) B4_LAUNCH(p2pWrenchKernel<Hessian>, njBlk, 64, 0, st)(w, cur);
				B4_LAUNCH_COOP(gatherHessianCurvature, nb, kBlock, 0, st)(w, cur);
				if (hasRobots) B4_LAUNCH_COOP(gatherRobotHessianCurvature, nrBlk, kRobotBlock, 0, st)(w, cur);
				B4_LAUNCH_COOP(updateCG, nb, kBlock, 0, st)(w, cur);
				if (hasRobots) B4_LAUNCH_COOP(updateRobotCG, nrBlk, kRobotBlock, 0, st)(w, cur);
				if (k + 1 < opt.cgIterations)
				{
					B4_LAUNCH_COOP(nextCG, nb, kBlock, 0, st)(w, cur);
					if (hasRobots) B4_LAUNCH(nextRobotCG, ndBlk, kBlock, 0, st)(w, cur);
				}
			}
		}
		{
			B4_PROFILE("primal_newton::lineSearch");
			B4_LAUNCH_COOP(lineMass, nb, kBlock, 0, st)(w);
			if (hasRobots) B4_LAUNCH_COOP(robotLineMass, nrBlk, kRobotBlock, 0, st)(w);
			B4_LAUNCH_COOP(sumLineMass, 1, kBlock, 0, st)(w);
			if (nm > 0)
			{
				if (hasRobots)
					B4_LAUNCH((lineSlopeKernel<true>), nm, kBlock, 0, st)(w);
				else
					B4_LAUNCH((lineSlopeKernel<false>), nm, kBlock, 0, st)(w);
			}
			if (njBlk > 0) B4_LAUNCH(p2pLineSlopeKernel, njBlk, 64, 0, st)(w);
			for (int k = 0; k < 12; ++k)
			{
				if (nm > 0) B4_LAUNCH_COOP(rowsLineKernel, nm, kBlock, 0, st)(w);
				B4_LAUNCH_COOP(lineStep, 1, kBlock, 0, st)(w, k == 11);
			}
			B4_LAUNCH(takeStep, nb, kBlock, 0, st)(w);
			if (hasRobots) B4_LAUNCH(robotTakeStep, ndBlk, kBlock, 0, st)(w);
		}
	}
	{
		B4_PROFILE("primal_newton::apply");
		B4_LAUNCH(apply, nb, kBlock, 0, st)(w);
		if (hasRobots) B4_LAUNCH(applyRobot, nrBlk, kRobotBlock, 0, st)(w);
	}
}

#else  // B4_CPU

// ---------------------------------------------------------------------------
// Native CPU fast path: zero atomics, CSR body/robot gather, bit-identical
// across arbitrary CPU thread counts (fixed chunking + ordered reductions).
// ---------------------------------------------------------------------------

constexpr int kCpuChunk = 128;

struct ManifoldWrench
{
	float fx, fy, fz;
	float tax, tay, taz;
	float tbx, tby, tbz;
};

struct CpuScratch
{
	b4_Array<int> bodyCounts, bodyOffsets, bodyCursor;
	b4_Array<unsigned int> bodyAdj;
	b4_Array<int> robotCounts, robotOffsets, robotCursor;
	b4_Array<unsigned int> robotAdj;
	b4_Array<ManifoldWrench> wrenches;
	b4_Array<float> partialsA, partialsB;
	b4_Array<float> robotPartialsA, robotPartialsB;
	b4_Array<int> stageBlocks;
};

template <class T>
inline void growNoInit(b4_Array<T>& arr, size_t n)
{
	if (arr.capacity() < n)
	{
		size_t cap = arr.capacity() ? arr.capacity() : 64;
		while (cap < n) cap += cap / 2;
		arr.reserve(cap);
	}
	arr.resizeNoInit(n);
}

template <class Fn>
inline void cpuRunChunks(int count, int chunkSize, Fn&& fn)
{
	const int chunks = (count + chunkSize - 1) / chunkSize;
	if (chunks <= 1)
	{
		if (chunks == 1) fn(0);
		return;
	}
	struct Ctx { Fn* fn; };
	Ctx ctx{&fn};
	mmp_cpu::parallelFor((size_t)chunks, [](void* p, size_t c) { (*static_cast<Ctx*>(p)->fn)((int)c); }, &ctx);
}

inline void prepareCpu(const Work& w, int nm, const b4_cuContact4Data* contacts,
					   const b4_GpuGenericConstraint* p2pJoints, float dt,
					   const V* before, const float* qdBefore, const Settings& opt, CpuScratch& sc)
{
	const bool hasRobots = w.nr > 0 && w.nd > 0;
	if (nm > 0)
	{
		cpuRunChunks(nm, kCpuChunk, [&](int c) {
			const int begin = c * kCpuChunk;
			const int end = (begin + kCpuChunk < nm) ? (begin + kCpuChunk) : nm;
			if (hasRobots)
			{
				for (int m = begin; m < end; ++m)
					prepareManifold<true>(w, m, contacts, dt, before, qdBefore, opt);
			}
			else
			{
				for (int m = begin; m < end; ++m)
					prepareManifold<false>(w, m, contacts, dt, before, qdBefore, opt);
			}
		});
	}
	if (w.nj > 0)
	{
		cpuRunChunks(w.nj, kCpuChunk, [&](int c) {
			const int begin = c * kCpuChunk;
			const int end = (begin + kCpuChunk < w.nj) ? (begin + kCpuChunk) : w.nj;
			for (int j = begin; j < end; ++j)
				prepareP2POne(w, j, p2pJoints, dt, before, opt);
		});
	}

	// Build deterministic body CSR adjacency in ascending index order (contacts 0..nm-1, P2P nm..nm+nj-1).
	const int nb = w.nb;
	growNoInit(sc.bodyCounts, (size_t)nb);
	growNoInit(sc.bodyOffsets, (size_t)nb + 1);
	growNoInit(sc.bodyCursor, (size_t)nb);
	std::memset(sc.bodyCounts.data(), 0, (size_t)nb * sizeof(int));

	if (hasRobots)
	{
		growNoInit(sc.robotCounts, (size_t)w.nr);
		growNoInit(sc.robotOffsets, (size_t)w.nr + 1);
		growNoInit(sc.robotCursor, (size_t)w.nr);
		std::memset(sc.robotCounts.data(), 0, (size_t)w.nr * sizeof(int));
	}

	int* bCounts = sc.bodyCounts.data();
	int* rCounts = hasRobots ? sc.robotCounts.data() : nullptr;
	for (int m = 0; m < nm; ++m)
	{
		const int4 hdr = w.header[m];
		if (hdr.z <= 0) continue;
		const int flags = hdr.w;
		if (flags & kDynA) ++bCounts[hdr.x];
		if (flags & kDynB) ++bCounts[hdr.y];
		if (hasRobots && (flags & (kRobotA | kRobotB)))
		{
			const int4 rhdr = w.robotHeader[m];
			if (flags & kRobotA) ++rCounts[rhdr.x];
			if (flags & kRobotB) ++rCounts[rhdr.z];
		}
	}
	for (int j = 0; j < w.nj; ++j)
	{
		const P2PData& p = w.p2p[j];
		if (p.flags & kDynA) ++bCounts[p.a];
		if (p.flags & kDynB) ++bCounts[p.b];
	}

	int* bOff = sc.bodyOffsets.data();
	int* bCur = sc.bodyCursor.data();
	int totalB = 0;
	for (int i = 0; i < nb; ++i)
	{
		bOff[i] = totalB;
		bCur[i] = totalB;
		totalB += bCounts[i];
	}
	bOff[nb] = totalB;
	growNoInit(sc.bodyAdj, (size_t)totalB);
	unsigned int* bAdj = sc.bodyAdj.data();

	unsigned int* rAdj = nullptr;
	int* rCur = nullptr;
	if (hasRobots)
	{
		int* rOff = sc.robotOffsets.data();
		rCur = sc.robotCursor.data();
		int totalR = 0;
		for (int i = 0; i < w.nr; ++i)
		{
			rOff[i] = totalR;
			rCur[i] = totalR;
			totalR += rCounts[i];
		}
		rOff[w.nr] = totalR;
		growNoInit(sc.robotAdj, (size_t)totalR);
		rAdj = sc.robotAdj.data();
	}

	for (int m = 0; m < nm; ++m)
	{
		const int4 hdr = w.header[m];
		if (hdr.z <= 0) continue;
		const int flags = hdr.w;
		const unsigned int enc = (unsigned int)m << 1;
		if (flags & kDynA) bAdj[bCur[hdr.x]++] = enc;
		if (flags & kDynB) bAdj[bCur[hdr.y]++] = enc | 1u;
		if (hasRobots && (flags & (kRobotA | kRobotB)))
		{
			const int4 rhdr = w.robotHeader[m];
			if (flags & kRobotA) rAdj[rCur[rhdr.x]++] = enc;
			if (flags & kRobotB) rAdj[rCur[rhdr.z]++] = enc | 1u;
		}
	}
	for (int j = 0; j < w.nj; ++j)
	{
		const P2PData& p = w.p2p[j];
		if (!p.flags) continue;
		const unsigned int enc = (unsigned int)(nm + j) << 1;
		if (p.flags & kDynA) bAdj[bCur[p.a]++] = enc;
		if (p.flags & kDynB) bAdj[bCur[p.b]++] = enc | 1u;
	}
}

template <int phase>
inline void computeP2PWrenchesCpu(const Work& w, int nm, ManifoldWrench* wrenches)
{
	for (int j = 0; j < w.nj; ++j)
	{
		P2PData& p = w.p2p[j];
		if (!p.flags) continue;
		const V va = w.velocity[p.a];
		const V vb = w.velocity[p.b];
		const F vrel = (va.linear - vb.linear) + b4_cuCross3(va.angular, p.ra) - b4_cuCross3(vb.angular, p.rb);
		F f;
		if (phase == Gradient)
		{
			const F gap = vrel + p.bias;
			p.gap = gap;
			f = b4_cuMakeFloat4(p.weight.x * gap.x, p.weight.y * gap.y, p.weight.z * gap.z, 0.f);
		}
		else
		{
			f = b4_cuMakeFloat4(p.weight.x * vrel.x, p.weight.y * vrel.y, p.weight.z * vrel.z, 0.f);
		}
		const F ta = b4_cuCross3(p.ra, f);
		const F tb = b4_cuCross3(p.rb, f);
		wrenches[nm + j] = {f.x, f.y, f.z, ta.x, ta.y, ta.z, tb.x, tb.y, tb.z};
	}
}

template <int phase, bool kHasRobots>
inline void computeManifoldWrenchRangeCpu(const Work& w, int begin, int end, ManifoldWrench* wrenches)
{
	const size_t stride = (size_t)w.stride;
	for (int m = begin; m < end; ++m)
	{
		unsigned int mask = 0u;
		if (phase == Hessian)
		{
			mask = w.activeMask[m];
			if (!mask) continue;
		}
		const int4 hdr = w.header[m];
		const int count = hdr.z;
		if (count <= 0) continue;

		const int a = hdr.x, b = hdr.y, flags = hdr.w;
		V va, vb;
		if (kHasRobots && (flags & (kRobotA | kRobotB)))
		{
			const int4 rhdr = w.robotHeader[m];
			va = (flags & kRobotA) ? linkSpatialVelocity(w.art, rhdr.x, rhdr.y, w.rvel + w.dofOffsets[rhdr.x], 1) : w.velocity[a];
			vb = (flags & kRobotB) ? linkSpatialVelocity(w.art, rhdr.z, rhdr.w, w.rvel + w.dofOffsets[rhdr.z], 1) : w.velocity[b];
		}
		else
		{
			va = w.velocity[a];
			vb = w.velocity[b];
		}

		const F n = w.n[m];
		const F t = w.t[m];
		const F s = b4_cuCross3(n, t);

		F forceSum = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		F torqueA = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		F torqueB = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		unsigned int newMask = 0u;

		for (int k = 0; k < count; ++k)
		{
			const unsigned int pmask = phase == Hessian ? ((mask >> (4 * k)) & 0xFu) : 0xFu;
			if (phase == Hessian && !pmask) continue;

			const size_t slot = (size_t)k * stride + (size_t)m;
			const F ra = w.ra[slot];
			const F rb = w.rb[slot];
			const float mu = ra.w;
			const float weight = rb.w;

			const F vrel = (va.linear - vb.linear) + b4_cuCross3(va.angular, ra) - b4_cuCross3(vb.angular, rb);
			F f = project(n, t, s, mu, vrel);

			if (phase == Gradient)
			{
				const F gap = f + w.bias[slot];
				w.gap[slot] = gap;
				unsigned int km = 0u;
				for (int j = 0; j < 4; ++j)
				{
					if (gap.s[j] < 0.f)
					{
						km |= (1u << j);
						f.s[j] = weight * gap.s[j];
					}
					else
					{
						f.s[j] = 0.f;
					}
				}
				newMask |= (km << (4 * k));
				if (!km) continue;
			}
			else
			{
				for (int j = 0; j < 4; ++j)
					f.s[j] = (pmask & (1u << j)) ? (weight * f.s[j]) : 0.f;
			}

			const F force = n * (f.x + f.y + f.z + f.w) + t * (mu * (f.x - f.y)) + s * (mu * (f.z - f.w));
			forceSum += force;
			torqueA += b4_cuCross3(ra, force);
			torqueB += b4_cuCross3(rb, force);
		}

		if (phase == Gradient)
		{
			w.activeMask[m] = newMask;
			if (!newMask) continue;
		}
		wrenches[m] = {forceSum.x, forceSum.y, forceSum.z,
					   torqueA.x, torqueA.y, torqueA.z,
					   torqueB.x, torqueB.y, torqueB.z};
	}
}

template <int phase, bool kHasRobots>
inline void computeManifoldWrenchesCpu(const Work& w, int nm, ManifoldWrench* wrenches)
{
	cpuRunChunks(nm, kCpuChunk, [&](int c) {
		const int begin = c * kCpuChunk;
		const int end = (begin + kCpuChunk < nm) ? (begin + kCpuChunk) : nm;
		computeManifoldWrenchRangeCpu<phase, kHasRobots>(w, begin, end, wrenches);
	});
}

inline void accumulateBodyWrenches(const Work& w, int i, const int* bOff, const unsigned int* bAdj,
								   const ManifoldWrench* wrenches, V& acc)
{
	const int begin = bOff[i], end = bOff[i + 1];
	for (int k = begin; k < end; ++k)
	{
		const unsigned int e = bAdj[k];
		const int m = (int)(e >> 1);
		if (!w.activeMask[m]) continue;
		const ManifoldWrench& mw = wrenches[m];
		if ((e & 1u) == 0u)
		{
			acc.linear.x += mw.fx; acc.linear.y += mw.fy; acc.linear.z += mw.fz;
			acc.angular.x += mw.tax; acc.angular.y += mw.tay; acc.angular.z += mw.taz;
		}
		else
		{
			acc.linear.x -= mw.fx; acc.linear.y -= mw.fy; acc.linear.z -= mw.fz;
			acc.angular.x -= mw.tbx; acc.angular.y -= mw.tby; acc.angular.z -= mw.tbz;
		}
	}
}

inline void accumulateRobotWrenches(const Work& w, int inst, const int* rOff, const unsigned int* rAdj,
									const ManifoldWrench* wrenches, float* ry)
{
	const int begin = rOff[inst], end = rOff[inst + 1];
	for (int k = begin; k < end; ++k)
	{
		const unsigned int e = rAdj[k];
		const int m = (int)(e >> 1);
		if (!w.activeMask[m]) continue;
		const ManifoldWrench& mw = wrenches[m];
		const int4 rhdr = w.robotHeader[m];
		if ((e & 1u) == 0u)
		{
			scatterLinkWrench(w.art, rhdr.x, rhdr.y,
							  b4_cuMakeFloat4(mw.fx, mw.fy, mw.fz, 0.f),
							  b4_cuMakeFloat4(mw.tax, mw.tay, mw.taz, 0.f), ry);
		}
		else
		{
			scatterLinkWrench(w.art, rhdr.z, rhdr.w,
							  b4_cuMakeFloat4(-mw.fx, -mw.fy, -mw.fz, 0.f),
							  b4_cuMakeFloat4(-mw.tbx, -mw.tby, -mw.tbz, 0.f), ry);
		}
	}
}

void iterateCpu(Work w, int nm, Settings opt, CpuScratch& sc)
{
	const int nb = w.nb;
	const bool hasRobots = w.nr > 0 && w.nd > 0;
	const int bodyChunks = (nb + kCpuChunk - 1) / kCpuChunk;
	const int manChunks = nm > 0 ? (nm + kCpuChunk - 1) / kCpuChunk : 0;
	const int maxChunks = bodyChunks > manChunks ? bodyChunks : manChunks;

	growNoInit(sc.wrenches, (size_t)(nm + w.nj));
	growNoInit(sc.partialsA, (size_t)(maxChunks > 0 ? maxChunks : 1));
	growNoInit(sc.partialsB, (size_t)(maxChunks > 0 ? maxChunks : 1));
	if (hasRobots)
	{
		growNoInit(sc.robotPartialsA, (size_t)w.nr);
		growNoInit(sc.robotPartialsB, (size_t)w.nr);
	}

	ManifoldWrench* wrenches = sc.wrenches.data();
	float* partA = sc.partialsA.data();
	float* partB = sc.partialsB.data();
	const int* bOff = sc.bodyOffsets.data();
	const unsigned int* bAdj = sc.bodyAdj.data();
	const int* rOff = hasRobots ? sc.robotOffsets.data() : nullptr;
	const unsigned int* rAdj = hasRobots ? sc.robotAdj.data() : nullptr;
	State& s = *w.state;

	for (int j = 0; j < opt.iterations; ++j)
	{
		{
			B4_PROFILE("primal_newton::gradient");
			s.norm[0] = 0.f;
			// initGradient: velocity = M^-1 x
			cpuRunChunks(nb, kCpuChunk, [&](int c) {
				const int begin = c * kCpuChunk;
				const int end = (begin + kCpuChunk < nb) ? (begin + kCpuChunk) : nb;
				for (int i = begin; i < end; ++i)
				{
					if (isProxy(w, i))
						w.velocity[i] = {};
					else
						w.velocity[i] = applyInverse(w, i, w.x[i]);
				}
			});
			if (hasRobots)
			{
				cpuRunChunks(w.nr, 1, [&](int inst) {
					const int off = w.dofOffsets[inst];
					solveRobotInverseMass(w.art, inst, w.rx + off, w.rvel + off,
										  w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
				});
			}

			// Pass 1: per-manifold gap, activeMask, and wrench (+ coupled P2P joints)
			if (nm > 0)
			{
				if (hasRobots)
					computeManifoldWrenchesCpu<Gradient, true>(w, nm, wrenches);
				else
					computeManifoldWrenchesCpu<Gradient, false>(w, nm, wrenches);
			}
			if (w.nj > 0) computeP2PWrenchesCpu<Gradient>(w, nm, wrenches);

			// Pass 2: fused gradient gather + initCG + norm reduction
			cpuRunChunks(nb, kCpuChunk, [&](int c) {
				const int begin = c * kCpuChunk;
				const int end = (begin + kCpuChunk < nb) ? (begin + kCpuChunk) : nb;
				float sum = 0.f;
				for (int i = begin; i < end; ++i)
				{
					if (isProxy(w, i))
					{
						w.gradient[i] = w.step[i] = w.residual[i] = w.direction[i] = w.product[i] = w.velocity[i] = {};
						continue;
					}
					V g = w.x[i];
					accumulateBodyWrenches(w, i, bOff, bAdj, wrenches, g);
					w.gradient[i] = g;
					const V r = {-g.linear, -g.angular};
					w.step[i] = {};
					w.residual[i] = w.direction[i] = r;
					const V v = applyInverse(w, i, r);
					w.velocity[i] = v;
					sum += dot(r, v);
				}
				partA[c] = sum;
			});
			float norm = 0.f;
			for (int c = 0; c < bodyChunks; ++c) norm += partA[c];

			if (hasRobots)
			{
				float* rPart = sc.robotPartialsA.data();
				cpuRunChunks(w.nr, 1, [&](int inst) {
					const int off = w.dofOffsets[inst];
					const int n = w.dofOffsets[inst + 1] - off;
					float* rg = w.rgrad + off;
					for (int d = 0; d < n; ++d) rg[d] = w.rx[off + d];
					accumulateRobotWrenches(w, inst, rOff, rAdj, wrenches, rg);
					for (int d = 0; d < n; ++d)
					{
						const float r = -rg[d];
						w.rstep[off + d] = 0.f;
						w.rres[off + d] = w.rdir[off + d] = r;
					}
					solveRobotInverseMass(w.art, inst, w.rres + off, w.rvel + off,
										  w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
					float localNorm = 0.f;
					for (int d = 0; d < n; ++d) localNorm += w.rres[off + d] * w.rvel[off + d];
					rPart[inst] = localNorm;
				});
				for (int inst = 0; inst < w.nr; ++inst) norm += rPart[inst];
			}

			s.norm[0] = norm;
			if (!j) s.initial = norm;
			s.done = norm <= fmaxf(1.e-25f, s.initial * opt.tolerance * opt.tolerance);
			s.threshold = fmaxf(1.e-25f, norm * 1.e-10f);
			s.solved[0] = s.solved[1] = false;
			s.accepted = false;
			s.norm[1] = 0.f;
			s.curvature[0] = s.curvature[1] = 0.f;
			s.linear = s.quadratic = s.deriv = s.hess = s.lo = 0.f;
			s.alpha = s.hi = 1.f;
		}
		if (s.done) break;

		{
			B4_PROFILE("primal_newton::cg");
			// Keep all worker threads in one spin-barrier region across CG iterations (sticky cache affinity).
			static constexpr int kStagesPerCg = 10;
			const int maxItersPerBatch = 65535 / kStagesPerCg;
			struct CgContext
			{
				Work w;
				int nm, bodyChunks, manChunks, dofChunks;
				bool hasRobots;
				ManifoldWrench* wrenches;
				float *partA, *rPart;
				const int *bOff, *rOff;
				const unsigned int *bAdj, *rAdj;
				State* s;
				float alphaCG, betaCG;
			};
			CgContext cg{w, nm, bodyChunks, manChunks, hasRobots ? (w.nd + kCpuChunk - 1) / kCpuChunk : 0,
						 hasRobots, wrenches, partA, hasRobots ? sc.robotPartialsA.data() : nullptr,
						 bOff, rOff, bAdj, rAdj, &s, 0.f, 0.f};

			for (int iterBase = 0; iterBase < opt.cgIterations && !s.solved[0]; iterBase += maxItersPerBatch)
			{
				const int batchIters = (opt.cgIterations - iterBase < maxItersPerBatch)
										   ? (opt.cgIterations - iterBase)
										   : maxItersPerBatch;
				const int numStages = batchIters * kStagesPerCg;
				growNoInit(sc.stageBlocks, (size_t)numStages);
				int* blk = sc.stageBlocks.data();
				for (int k = 0; k < batchIters; ++k)
				{
					const bool hasNext = (iterBase + k + 1) < opt.cgIterations;
					const int base = k * kStagesPerCg;
					blk[base + 0] = manChunks;
					blk[base + 1] = w.nj > 0 ? 1 : 0;  // P2P Hessian wrenches
					blk[base + 2] = bodyChunks;
					blk[base + 3] = hasRobots ? w.nr : 0;
					blk[base + 4] = 1;  // advanceCG
					blk[base + 5] = bodyChunks;
					blk[base + 6] = hasRobots ? w.nr : 0;
					blk[base + 7] = 1;  // checkCG
					blk[base + 8] = hasNext ? bodyChunks : 0;
					blk[base + 9] = (hasNext && hasRobots) ? cg.dofChunks : 0;
				}
				mmp_cpu::Stages stages{
					numStages, blk,
					[](void* raw, int stage, int block) {
						CgContext& c = *static_cast<CgContext*>(raw);
						State& st = *c.s;
						if (st.solved[0]) return;
						const int sub = stage % kStagesPerCg;
						const Work& wk = c.w;
						if (sub == 0)
						{
							const int begin = block * kCpuChunk;
							const int end = (begin + kCpuChunk < c.nm) ? (begin + kCpuChunk) : c.nm;
							if (c.hasRobots)
								computeManifoldWrenchRangeCpu<Hessian, true>(wk, begin, end, c.wrenches);
							else
								computeManifoldWrenchRangeCpu<Hessian, false>(wk, begin, end, c.wrenches);
						}
						else if (sub == 1)
						{
							computeP2PWrenchesCpu<Hessian>(wk, c.nm, c.wrenches);
						}
						else if (sub == 2)
						{
							const int begin = block * kCpuChunk;
							const int end = (begin + kCpuChunk < wk.nb) ? (begin + kCpuChunk) : wk.nb;
							float sum = 0.f;
							for (int i = begin; i < end; ++i)
							{
								if (isProxy(wk, i)) continue;
								V prod = wk.direction[i];
								accumulateBodyWrenches(wk, i, c.bOff, c.bAdj, c.wrenches, prod);
								wk.product[i] = prod;
								sum += dot(wk.velocity[i], prod);
							}
							c.partA[block] = sum;
						}
						else if (sub == 3)
						{
							const int inst = block;
							const int off = wk.dofOffsets[inst];
							const int n = wk.dofOffsets[inst + 1] - off;
							float* rp = wk.rprod + off;
							for (int d = 0; d < n; ++d) rp[d] = wk.rdir[off + d];
							accumulateRobotWrenches(wk, inst, c.rOff, c.rAdj, c.wrenches, rp);
							float localCurv = 0.f;
							for (int d = 0; d < n; ++d) localCurv += wk.rvel[off + d] * rp[d];
							c.rPart[inst] = localCurv;
						}
						else if (sub == 4)
						{
							float curv = 0.f;
							for (int b = 0; b < c.bodyChunks; ++b) curv += c.partA[b];
							if (c.hasRobots)
								for (int inst = 0; inst < wk.nr; ++inst) curv += c.rPart[inst];
							if (!(curv > 0.f))
							{
								st.solved[0] = true;
								return;
							}
							c.alphaCG = st.norm[0] / curv;
							st.norm[1] = st.norm[0];
						}
						else if (sub == 5)
						{
							const int begin = block * kCpuChunk;
							const int end = (begin + kCpuChunk < wk.nb) ? (begin + kCpuChunk) : wk.nb;
							const float a = c.alphaCG;
							float sum = 0.f;
							for (int i = begin; i < end; ++i)
							{
								if (isProxy(wk, i)) continue;
								wk.step[i] = plus(wk.step[i], wk.direction[i], a);
								const V r = plus(wk.residual[i], wk.product[i], -a);
								wk.residual[i] = r;
								sum += dot(r, applyInverse(wk, i, r));
							}
							c.partA[block] = sum;
						}
						else if (sub == 6)
						{
							const int inst = block;
							const int off = wk.dofOffsets[inst];
							const int n = wk.dofOffsets[inst + 1] - off;
							const float a = c.alphaCG;
							for (int d = 0; d < n; ++d)
							{
								wk.rstep[off + d] += a * wk.rdir[off + d];
								wk.rres[off + d] -= a * wk.rprod[off + d];
							}
							solveRobotInverseMass(wk.art, inst, wk.rres + off, wk.rminvr + off,
												  wk.rz + (size_t)inst * wk.maxBodies, wk.maxBodies);
							float localNorm = 0.f;
							for (int d = 0; d < n; ++d) localNorm += wk.rres[off + d] * wk.rminvr[off + d];
							c.rPart[inst] = localNorm;
						}
						else if (sub == 7)
						{
							float newNorm = 0.f;
							for (int b = 0; b < c.bodyChunks; ++b) newNorm += c.partA[b];
							if (c.hasRobots)
								for (int inst = 0; inst < wk.nr; ++inst) newNorm += c.rPart[inst];
							st.norm[0] = newNorm;
							if (newNorm <= st.threshold)
							{
								st.solved[0] = true;
								return;
							}
							c.betaCG = newNorm / st.norm[1];
						}
						else if (sub == 8)
						{
							const int begin = block * kCpuChunk;
							const int end = (begin + kCpuChunk < wk.nb) ? (begin + kCpuChunk) : wk.nb;
							const float beta = c.betaCG;
							for (int i = begin; i < end; ++i)
							{
								if (isProxy(wk, i)) continue;
								const V d = plus(wk.residual[i], wk.direction[i], beta);
								wk.direction[i] = d;
								wk.velocity[i] = applyInverse(wk, i, d);
							}
						}
						else
						{
							const int begin = block * kCpuChunk;
							const int end = (begin + kCpuChunk < wk.nd) ? (begin + kCpuChunk) : wk.nd;
							const float beta = c.betaCG;
							for (int d = begin; d < end; ++d)
							{
								wk.rdir[d] = wk.rres[d] + beta * wk.rdir[d];
								wk.rvel[d] = wk.rminvr[d] + beta * wk.rvel[d];
							}
						}
					},
					&cg};
				mmp_cpu::runStages(stages);
			}
		}

		{
			B4_PROFILE("primal_newton::lineSearch");
			// lineMass + lineSlope + 12 line-search steps + takeStep in one runStages call.
			struct LineContext
			{
				Work w;
				int nm, bodyChunks, manChunks, dofChunks;
				bool hasRobots;
				float *partA, *partB, *rPartA, *rPartB;
				State* s;
			};
			LineContext lc{w, nm, bodyChunks, manChunks, hasRobots ? (w.nd + kCpuChunk - 1) / kCpuChunk : 0,
						   hasRobots, partA, partB,
						   hasRobots ? sc.robotPartialsA.data() : nullptr,
						   hasRobots ? sc.robotPartialsB.data() : nullptr, &s};
			// Stages: 0=lineMass, 1=robotLineMass, 2=sumLineMass, 3=lineSlope,
			//         4..27 = 12 x (evalLine, lineStep), 28=takeStep, 29=robotTakeStep
			int lBlocks[30];
			lBlocks[0] = bodyChunks;
			lBlocks[1] = hasRobots ? w.nr : 0;
			lBlocks[2] = 1;
			lBlocks[3] = manChunks;
			for (int k = 0; k < 12; ++k)
			{
				lBlocks[4 + 2 * k] = manChunks;
				lBlocks[5 + 2 * k] = 1;
			}
			lBlocks[28] = bodyChunks;
			lBlocks[29] = hasRobots ? lc.dofChunks : 0;
			mmp_cpu::Stages lStages{
				30, lBlocks,
				[](void* raw, int stage, int block) {
					LineContext& c = *static_cast<LineContext*>(raw);
					const Work& wk = c.w;
					State& st = *c.s;
					if (stage == 0)
					{
						const int begin = block * kCpuChunk;
						const int end = (begin + kCpuChunk < wk.nb) ? (begin + kCpuChunk) : wk.nb;
						float lin = 0.f, quad = 0.f;
						for (int i = begin; i < end; ++i)
						{
							if (isProxy(wk, i)) continue;
							const V v = applyInverse(wk, i, wk.step[i]);
							wk.velocity[i] = v;
							lin += dot(wk.x[i], v);
							quad += dot(wk.step[i], v);
						}
						c.partA[block] = lin;
						c.partB[block] = quad;
					}
					else if (stage == 1)
					{
						const int inst = block;
						const int off = wk.dofOffsets[inst];
						const int n = wk.dofOffsets[inst + 1] - off;
						solveRobotInverseMass(wk.art, inst, wk.rstep + off, wk.rvel + off,
											  wk.rz + (size_t)inst * wk.maxBodies, wk.maxBodies);
						float rl = 0.f, rq = 0.f;
						for (int d = 0; d < n; ++d)
						{
							const float v = wk.rvel[off + d];
							rl += wk.rx[off + d] * v;
							rq += wk.rstep[off + d] * v;
						}
						c.rPartA[inst] = rl;
						c.rPartB[inst] = rq;
					}
					else if (stage == 2)
					{
						float lin = 0.f, quad = 0.f;
						for (int b = 0; b < c.bodyChunks; ++b) { lin += c.partA[b]; quad += c.partB[b]; }
						if (c.hasRobots)
							for (int inst = 0; inst < wk.nr; ++inst) { lin += c.rPartA[inst]; quad += c.rPartB[inst]; }
						st.linear = lin;
						st.quadratic = quad;
						for (int j = 0; j < wk.nj; ++j)
						{
							P2PData& p = wk.p2p[j];
							if (!p.flags) continue;
							const V va = wk.velocity[p.a];
							const V vb = wk.velocity[p.b];
							p.slope = (va.linear - vb.linear) + b4_cuCross3(va.angular, p.ra) - b4_cuCross3(vb.angular, p.rb);
						}
					}
					else if (stage == 3)
					{
						const int begin = block * kCpuChunk;
						const int end = (begin + kCpuChunk < c.nm) ? (begin + kCpuChunk) : c.nm;
						const size_t stride = (size_t)wk.stride;
						for (int m = begin; m < end; ++m)
						{
							const int4 hdr = wk.header[m];
							const int count = hdr.z;
							if (count <= 0) continue;
							const int a = hdr.x, b = hdr.y, flags = hdr.w;
							V va, vb;
							if (c.hasRobots && (flags & (kRobotA | kRobotB)))
							{
								const int4 rhdr = wk.robotHeader[m];
								va = (flags & kRobotA) ? linkSpatialVelocity(wk.art, rhdr.x, rhdr.y, wk.rvel + wk.dofOffsets[rhdr.x], 1) : wk.velocity[a];
								vb = (flags & kRobotB) ? linkSpatialVelocity(wk.art, rhdr.z, rhdr.w, wk.rvel + wk.dofOffsets[rhdr.z], 1) : wk.velocity[b];
							}
							else
							{
								va = wk.velocity[a];
								vb = wk.velocity[b];
							}
							const F n = wk.n[m];
							const F t = wk.t[m];
							const F scross = b4_cuCross3(n, t);
							for (int pt = 0; pt < count; ++pt)
							{
								const size_t slot = (size_t)pt * stride + (size_t)m;
								const F ra = wk.ra[slot];
								const F rb = wk.rb[slot];
								const F vrel = (va.linear - vb.linear) + b4_cuCross3(va.angular, ra) - b4_cuCross3(vb.angular, rb);
								wk.slope[slot] = project(n, t, scross, ra.w, vrel);
							}
						}
					}
					else if (stage < 28)
					{
						if (st.accepted) return;
						if ((stage & 1) == 0)
						{
							const int begin = block * kCpuChunk;
							const int end = (begin + kCpuChunk < c.nm) ? (begin + kCpuChunk) : c.nm;
							const float alpha = st.alpha;
							const size_t stride = (size_t)wk.stride;
							float gSum = 0.f, hSum = 0.f;
							for (int m = begin; m < end; ++m)
							{
								const F wt = wk.lineWeight[m];
								for (int pt = 0; pt < 4; ++pt)
								{
									const float wpt = wt.s[pt];
									if (wpt == 0.f) break;
									const size_t slot = (size_t)pt * stride + (size_t)m;
									const F gap = wk.gap[slot];
									const F slope = wk.slope[slot];
									float g = 0.f, h = 0.f;
									for (int e = 0; e < 4; ++e)
									{
										const float sl = slope.s[e];
										const float gp = gap.s[e] + alpha * sl;
										if (gp < 0.f) { g += gp * sl; h += sl * sl; }
									}
									gSum += wpt * g;
									hSum += wpt * h;
								}
							}
							c.partA[block] = gSum;
							c.partB[block] = hSum;
						}
						else
						{
							float deriv = 0.f, hess = 0.f;
							for (int b = 0; b < c.manChunks; ++b) { deriv += c.partA[b]; hess += c.partB[b]; }
							const float alpha = st.alpha;
							for (int j = 0; j < wk.nj; ++j)
							{
								const P2PData& p = wk.p2p[j];
								if (!p.flags) continue;
								for (int d = 0; d < 3; ++d)
								{
									const float wkD = p.weight.s[d];
									const float sl = p.slope.s[d];
									const float gp = p.gap.s[d] + alpha * sl;
									deriv += wkD * gp * sl;
									hess += wkD * sl * sl;
								}
							}
							const float g = st.linear + st.alpha * st.quadratic + deriv;
							if ((st.alpha == 1.f && g <= 0.f) || fabsf(g) <= 1.e-6f * st.quadratic)
							{
								st.accepted = true;
								return;
							}
							if (g > 0.f) st.hi = st.alpha; else st.lo = st.alpha;
							float aNext = st.alpha - g / fmaxf(1.e-30f, st.quadratic + hess);
							if (!(aNext > st.lo && aNext < st.hi)) aNext = .5f * (st.lo + st.hi);
							st.alpha = (stage == 27) ? st.lo : aNext;
						}
					}
					else if (stage == 28)
					{
						const int begin = block * kCpuChunk;
						const int end = (begin + kCpuChunk < wk.nb) ? (begin + kCpuChunk) : wk.nb;
						const float alphaFinal = st.alpha;
						for (int i = begin; i < end; ++i)
							if (!isProxy(wk, i))
								wk.x[i] = plus(wk.x[i], wk.step[i], alphaFinal);
					}
					else
					{
						const int begin = block * kCpuChunk;
						const int end = (begin + kCpuChunk < wk.nd) ? (begin + kCpuChunk) : wk.nd;
						const float alphaFinal = st.alpha;
						for (int d = begin; d < end; ++d)
							wk.rx[d] += alphaFinal * wk.rstep[d];
					}
				},
				&lc};
			mmp_cpu::runStages(lStages);
		}
	}

	{
		B4_PROFILE("primal_newton::apply");
		cpuRunChunks(nb, kCpuChunk, [&](int c) {
			const int begin = c * kCpuChunk;
			const int end = (begin + kCpuChunk < nb) ? (begin + kCpuChunk) : nb;
			for (int i = begin; i < end; ++i)
			{
				if (isProxy(w, i) || w.bodies[i].m_invMass <= 0.f) continue;
				const V dv = applyInverse(w, i, w.x[i]);
				w.bodies[i].m_linVel += dv.linear;
				w.bodies[i].m_angVel += dv.angular;
			}
		});
		if (hasRobots)
		{
			cpuRunChunks(w.nr, 1, [&](int inst) {
				const int off = w.dofOffsets[inst];
				const int n = w.dofOffsets[inst + 1] - off;
				solveRobotInverseMass(w.art, inst, w.rx + off, w.rvel + off,
									  w.rz + (size_t)inst * w.maxBodies, w.maxBodies);
				const ArtInstance& r = w.art.instances[inst];
				for (int d = 0; d < n; ++d)
					r.qd[d * r.stride] += w.rvel[off + d];
			});
		}
	}
}
#endif  // B4_CPU

}} // namespace b4_cuda::primal
using namespace b4_cuda::primal;

struct b4_GpuPrimalNewtonSolverCUDA::Data
{
	cudaStream_t stream;
	b4_GpuArticulationsCUDA* articulations = nullptr;
	const b4_cuda::joint::b4_GpuGenericConstraint* p2pJoints = nullptr;
	int numP2P = 0;
	b4_CudaArray<V> vectors, before;
	b4_CudaArray<float> robotVectors, qdBefore;
	b4_CudaArray<spatial::Vec> robotScratch;
	b4_CudaArray<int4> manifoldHeader, robotHeader;
	b4_CudaArray<unsigned int> activeMask;
	b4_CudaArray<F> manifoldFloats;
	b4_CudaArray<P2PData> p2pData;
	b4_CudaArray<State> state;
	b4_CudaGraphRegionCUDA graph;
#ifdef B4_CPU
	CpuScratch cpu;
#else
	b4_CudaArray<int> bodyCounts, bodyOffsets, bodyCursor;
	b4_CudaArray<unsigned int> bodyAdj;
	b4_CudaArray<int> robotCounts, robotOffsets, robotCursor;
	b4_CudaArray<unsigned int> robotAdj;
	b4_CudaArray<float> partialsA, partialsB, robotPartialsA, robotPartialsB;
	b4_CudaArray<unsigned char> scanTemp;
#endif
	explicit Data(cudaStream_t st)
		: stream(st),
		  vectors(st),
		  before(st),
		  robotVectors(st),
		  qdBefore(st),
		  robotScratch(st),
		  manifoldHeader(st),
		  robotHeader(st),
		  activeMask(st),
		  manifoldFloats(st),
		  p2pData(st),
		  state(st)
#ifndef B4_CPU
		  ,
		  bodyCounts(st),
		  bodyOffsets(st),
		  bodyCursor(st),
		  bodyAdj(st),
		  robotCounts(st),
		  robotOffsets(st),
		  robotCursor(st),
		  robotAdj(st),
		  partialsA(st),
		  partialsB(st),
		  robotPartialsA(st),
		  robotPartialsB(st),
		  scanTemp(st)
#endif
	{
	}
};

b4_GpuPrimalNewtonSolverCUDA::b4_GpuPrimalNewtonSolverCUDA(cudaStream_t stream) : m_data(new Data(stream)) {}
b4_GpuPrimalNewtonSolverCUDA::~b4_GpuPrimalNewtonSolverCUDA() { delete m_data; }
void b4_GpuPrimalNewtonSolverCUDA::reset() { m_data->graph.reset(); }
void b4_GpuPrimalNewtonSolverCUDA::setArticulations(b4_GpuArticulationsCUDA* articulations)
{
	if (m_data->articulations != articulations)
	{
		m_data->articulations = articulations;
		reset();
	}
}
void b4_GpuPrimalNewtonSolverCUDA::setPoint2PointJoints(const ::b4_GpuGenericConstraint* joints, int numJoints)
{
	m_data->p2pJoints = joints && numJoints > 0 ? reinterpret_cast<const b4_cuda::joint::b4_GpuGenericConstraint*>(joints) : nullptr;
	m_data->numP2P = (joints && numJoints > 0) ? numJoints : 0;
}
void b4_GpuPrimalNewtonSolverCUDA::setSettings(const Settings& s)
{
	for (auto f : s.solref)
		if (!std::isfinite(f))
		{
			b4_ReportError(B4_ERR_INVALID_ARG, "solref must be finite");
			return;
		}
	for (auto f : s.solimp)
		if (!std::isfinite(f))
		{
			b4_ReportError(B4_ERR_INVALID_ARG, "solimp must be finite");
			return;
		}
	if (!std::isfinite(s.restOffset) || s.restOffset < 0.f)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "primal_newton rest_offset must be finite and nonnegative");
		return;
	}
	if (s.iterations < 1 || s.cgIterations < 1 || !(s.tolerance >= 0.f && s.tolerance < 1.f))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "primal_newton needs positive iteration counts and 0 <= tolerance < 1");
		return;
	}
	if ((s.solref[0] > 0.f) != (s.solref[1] > 0.f))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "solref must be both positive or both nonpositive");
		return;
	}
	const float* p = s.solimp;
	if (p[0]<0 || p[0]>p[1] || p[1]>1 || p[2]<0 || p[3]<=0 || p[3]>=1 || p[4]<1)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "solimp needs 0 <= min <= max <= 1, width >= 0, 0 < midpoint < 1, power >= 1");
		return;
	}
	m_settings = s;
	reset();
}

void b4_GpuPrimalNewtonSolverCUDA::predict(const b4_GpuStepSolverArgsCUDA& a)
{
	B4_PROFILE("primal_newton::predict");
	if (!(a.timeStep > 0.f) || !std::isfinite(a.timeStep) || a.numBodies < 0 ||
		a.numContacts < 0 || a.numContacts > INT_MAX/4 || (a.numContacts && !a.contacts) || a.stream != m_data->stream)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Invalid primal_newton step, contact buffer or stream");
		return;
	}
	auto* b = reinterpret_cast<b4_RigidBodyCL*>(a.bodies);
	auto* in = reinterpret_cast<BodyInertia*>(a.inertias);
	if (a.numBodies && (a.numContacts || m_data->numP2P > 0))
	{
		m_data->before.resize(a.numBodies,false);
		B4_LAUNCH(saveVelocity,1+(a.numBodies-1)/128,128,0,a.stream)(a.numBodies,b,m_data->before.getDeviceBuffer());
	}
	dvi::predict(a.numBodies,b,in,b4_cuMakeFloat4(a.gravity[0],a.gravity[1],a.gravity[2]),a.timeStep,a.stream);

	b4_GpuArticulationsCUDA* art = m_data->articulations;
	if (art && !art->empty())
	{
		const int totalDofs = art->getTotalDofs();
		if (totalDofs > 0)
		{
			m_data->qdBefore.resize(totalDofs, false);
			const ArtTables tbl = art->getTables();
			if (tbl.numInstances > 0)
				B4_LAUNCH(saveRobotVelocity, 1 + (tbl.numInstances - 1) / 64, 64, 0, a.stream)(
					tbl, art->getDofOffsetsGpu(), m_data->qdBefore.getDeviceBuffer());
		}
		//	(a contact's response walks its link's chain on the stack, at most kMaxChain degrees of freedom: deeper
		//	robots, which the PGS solve takes through its global-rows path, would be cut short here)
		if (art->getTables().maxDepth > articulation::kMaxChain)
		{
			static bool reported = false;
			if (!reported)
			{
				reported = true;
				b4_ReportErrorf(B4_ERR_INVALID_ARG,
								"primal_newton: robots deeper than %d bodies are not supported (use the PGS solver)",
								(int)articulation::kMaxChain);
			}
		}
		art->beginPrimalStep(a.timeStep, a.gravity, a.stream);
	}
}

void b4_GpuPrimalNewtonSolverCUDA::solveVelocities(const b4_GpuStepSolverArgsCUDA& a)
{
	auto& d = *m_data;
	const int nj = (d.p2pJoints && d.numP2P > 0) ? d.numP2P : 0;
	if ((!a.numContacts && !nj) || !a.numBodies) return;
	if (a.numContacts < 0 || a.numContacts > INT_MAX/4 || (a.numContacts && !a.contacts) || a.numBodies < 0 ||
		!(a.timeStep > 0.f) || !std::isfinite(a.timeStep) || a.stream != d.stream || int(d.before.size()) != a.numBodies)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Invalid primal_newton velocity solve, call predict first");
		return;
	}
	const size_t n = (size_t)a.numBodies;
	const int nmCap = a.numContacts;
#ifdef B4_CPU
	int nmActual = (nmCap > 0 && a.gNumContacts) ? *a.gNumContacts : nmCap;
	if (nmActual < 0) nmActual = 0;
	if (nmActual > nmCap) nmActual = nmCap;
	if (nmActual == 0 && nj == 0) return;
	const int nm = nmActual;
#else
	const int nm = nmCap;
#endif
	const int totalSlots = nm + nj;
	const int stride = (totalSlots + 31) & ~31;

	d.vectors.resize(7 * n, false);
	if (nm > 0) d.manifoldHeader.resize((size_t)nm, false);
	d.activeMask.resize((size_t)totalSlots, false);
	d.manifoldFloats.resize((size_t)kFloatPlanes * (size_t)stride, false);
	if (nj > 0) d.p2pData.resize((size_t)nj, false);
	d.state.resize(1, false);
	d.vectors.fillZeroAsync(n);
	d.state.fillZeroAsync(1);
	V* v = d.vectors.getDeviceBuffer();
	F* mf = d.manifoldFloats.getDeviceBuffer();
	const size_t st = (size_t)stride;

	Work w{};
	w.nb = a.numBodies;
	w.nm = nm;
	w.nj = nj;
	w.stride = stride;
	w.numContacts = nm > 0 ? a.gNumContacts : nullptr;
	w.x = v; w.velocity = v + n; w.gradient = v + 2*n; w.residual = v + 3*n;
	w.direction = v + 4*n; w.product = v + 5*n; w.step = v + 6*n;
	w.state = d.state.getDeviceBuffer();
	w.header = nm > 0 ? d.manifoldHeader.getDeviceBuffer() : nullptr;
	w.activeMask = d.activeMask.getDeviceBuffer();
	w.n = mf;
	w.t = mf + st;
	w.ra = mf + 2 * st;
	w.rb = mf + 6 * st;
	w.bias = mf + 10 * st;
	w.gap = mf + 14 * st;
	w.slope = mf + 18 * st;
	w.lineWeight = mf + 22 * st;
	w.p2p = nj > 0 ? d.p2pData.getDeviceBuffer() : nullptr;
	w.bodies = reinterpret_cast<b4_RigidBodyCL*>(a.bodies);
	w.inertia = reinterpret_cast<const BodyInertia*>(a.inertias);

	b4_GpuArticulationsCUDA* art = d.articulations;
	if (art && !art->empty() && art->getTotalDofs() > 0)
	{
		const ArtTables tbl = art->getTables();
		const int nd = art->getTotalDofs();
		const int maxBodies = tbl.robot.maxBodies > 0 ? tbl.robot.maxBodies : 1;
		d.robotVectors.resize(8 * (size_t)nd, false);
		d.robotVectors.fillZeroAsync(nd);
		d.robotScratch.resize((size_t)tbl.numInstances * maxBodies, false);
		if (nm > 0) d.robotHeader.resize((size_t)nm, false);
		float* rv = d.robotVectors.getDeviceBuffer();
		w.nr = tbl.numInstances;
		w.nd = nd;
		w.maxBodies = maxBodies;
		w.art = tbl;
		w.robotHeader = nm > 0 ? d.robotHeader.getDeviceBuffer() : nullptr;
		w.dofOffsets = art->getDofOffsetsGpu();
		w.rx = rv;
		w.rvel = rv + nd;
		w.rgrad = rv + 2 * nd;
		w.rres = rv + 3 * nd;
		w.rdir = rv + 4 * nd;
		w.rprod = rv + 5 * nd;
		w.rstep = rv + 6 * nd;
		w.rminvr = rv + 7 * nd;
		w.rz = d.robotScratch.getDeviceBuffer();
	}

	const auto* contacts = reinterpret_cast<const b4_cuContact4Data*>(a.contacts);
#ifdef B4_CPU
	{
		B4_PROFILE("primal_newton::prepare");
		prepareCpu(w, nm, contacts, d.p2pJoints, a.timeStep, d.before.getDeviceBuffer(),
				   w.nd > 0 ? d.qdBefore.getDeviceBuffer() : nullptr, m_settings, d.cpu);
	}
	{
		B4_PROFILE("primal_newton::iterate");
		iterateCpu(w, nm, m_settings, d.cpu);
	}
#else
	const bool hasRobots = w.nr > 0 && w.nd > 0;
	const int nbBlk = 1 + (a.numBodies - 1) / kBlock;
	const int nmBlk = nm > 0 ? 1 + (nm - 1) / kBlock : 0;
	const int njBlk = nj > 0 ? 1 + (nj - 1) / 64 : 0;
	const int maxPartials = nbBlk > nmBlk ? nbBlk : nmBlk;
	const int nrBlk = hasRobots ? 1 + (w.nr - 1) / kRobotBlock : 0;
	const int ndBlk = hasRobots ? 1 + (w.nd - 1) / kBlock : 0;

	w.wForce = mf + 23 * st;
	w.wTorqueA = mf + 24 * st;
	w.wTorqueB = mf + 25 * st;
	w.nbBlk = nbBlk;
	w.nrBlk = nrBlk;
	w.ndBlk = ndBlk;

	d.bodyCounts.resize(n + 1, false);
	d.bodyOffsets.resize(n + 1, false);
	d.bodyCursor.resize(n + 1, false);
	d.bodyAdj.resize(2 * (size_t)totalSlots, false);
	d.partialsA.resize((size_t)maxPartials, false);
	d.partialsB.resize((size_t)maxPartials, false);
	w.bodyCounts = d.bodyCounts.getDeviceBuffer();
	w.bodyOffsets = d.bodyOffsets.getDeviceBuffer();
	w.bodyCursor = d.bodyCursor.getDeviceBuffer();
	w.bodyAdj = d.bodyAdj.getDeviceBuffer();
	w.partialsA = d.partialsA.getDeviceBuffer();
	w.partialsB = d.partialsB.getDeviceBuffer();

	size_t scanBytes = 0;
	B4_CUDA_CHECK(cub::DeviceScan::ExclusiveSum(nullptr, scanBytes, w.bodyCounts, w.bodyOffsets, a.numBodies + 1, a.stream));
	if (hasRobots)
	{
		d.robotCounts.resize((size_t)w.nr + 1, false);
		d.robotOffsets.resize((size_t)w.nr + 1, false);
		d.robotCursor.resize((size_t)w.nr + 1, false);
		if (nm > 0) d.robotAdj.resize(2 * (size_t)nm, false);
		const int maxRPartials = nrBlk > ndBlk ? nrBlk : ndBlk;
		d.robotPartialsA.resize((size_t)maxRPartials, false);
		d.robotPartialsB.resize((size_t)maxRPartials, false);
		w.robotCounts = d.robotCounts.getDeviceBuffer();
		w.robotOffsets = d.robotOffsets.getDeviceBuffer();
		w.robotCursor = d.robotCursor.getDeviceBuffer();
		w.robotAdj = nm > 0 ? d.robotAdj.getDeviceBuffer() : nullptr;
		w.robotPartialsA = d.robotPartialsA.getDeviceBuffer();
		w.robotPartialsB = d.robotPartialsB.getDeviceBuffer();
		size_t rScanBytes = 0;
		B4_CUDA_CHECK(cub::DeviceScan::ExclusiveSum(nullptr, rScanBytes, w.robotCounts, w.robotOffsets, w.nr + 1, a.stream));
		if (rScanBytes > scanBytes) scanBytes = rScanBytes;
	}
	if (scanBytes < 1) scanBytes = 1;
	d.scanTemp.resize(scanBytes, false);

	{
		B4_PROFILE("primal_newton::prepare");
		d.bodyCounts.fillZeroAsync(n + 1);
		if (hasRobots) d.robotCounts.fillZeroAsync((size_t)w.nr + 1);
		if (nmBlk > 0)
		{
			if (hasRobots)
				B4_LAUNCH((prepareKernel<true>), nmBlk, kBlock, 0, a.stream)(
					w, contacts, a.timeStep, d.before.getDeviceBuffer(), d.qdBefore.getDeviceBuffer(), m_settings);
			else
				B4_LAUNCH((prepareKernel<false>), nmBlk, kBlock, 0, a.stream)(
					w, contacts, a.timeStep, d.before.getDeviceBuffer(), nullptr, m_settings);
		}
		if (njBlk > 0)
			B4_LAUNCH(prepareP2PKernel, njBlk, 64, 0, a.stream)(
				w, d.p2pJoints, a.timeStep, d.before.getDeviceBuffer(), m_settings);

		size_t tmpSize = d.scanTemp.size();
		B4_CUDA_CHECK(cub::DeviceScan::ExclusiveSum(d.scanTemp.getDeviceBuffer(), tmpSize, w.bodyCounts, w.bodyOffsets,
													a.numBodies + 1, a.stream));
		B4_CUDA_CHECK(cudaMemcpyAsync(w.bodyCursor, w.bodyOffsets, (n + 1) * sizeof(int), cudaMemcpyDeviceToDevice, a.stream));
		if (hasRobots)
		{
			tmpSize = d.scanTemp.size();
			B4_CUDA_CHECK(cub::DeviceScan::ExclusiveSum(d.scanTemp.getDeviceBuffer(), tmpSize, w.robotCounts, w.robotOffsets,
														w.nr + 1, a.stream));
			B4_CUDA_CHECK(cudaMemcpyAsync(w.robotCursor, w.robotOffsets, ((size_t)w.nr + 1) * sizeof(int),
										  cudaMemcpyDeviceToDevice, a.stream));
		}

		if (nmBlk > 0)
		{
			if (hasRobots)
				B4_LAUNCH((fillAdjKernel<true>), nmBlk, kBlock, 0, a.stream)(w);
			else
				B4_LAUNCH((fillAdjKernel<false>), nmBlk, kBlock, 0, a.stream)(w);
		}
		if (njBlk > 0)
			B4_LAUNCH(fillP2PAdjKernel, njBlk, 64, 0, a.stream)(w);

		B4_LAUNCH(sortAdjKernel, nbBlk, kBlock, 0, a.stream)(a.numBodies, w.bodyOffsets, w.bodyAdj);
		if (hasRobots)
			B4_LAUNCH(sortAdjKernel, nrBlk, kRobotBlock, 0, a.stream)(w.nr, w.robotOffsets, w.robotAdj);
	}
	// Cache only the iterative part. Geometry, dt, gravity, material, CSR
	// adjacency, and contact-buffer changes are built outside the graph.
	unsigned long long key = 1469598103934665603ULL;
	auto mix = [&](size_t x) { key = (key ^ x)*1099511628211ULL; };
	mix(n); mix((size_t)nm); mix((size_t)nj); mix((size_t)stride); mix(size_t(w.numContacts));
	mix(size_t(v)); mix(size_t(w.state)); mix(size_t(w.header)); mix(size_t(w.activeMask));
	mix(size_t(mf)); mix(size_t(w.p2p)); mix(size_t(w.bodies)); mix(size_t(w.inertia));
	mix(size_t(w.bodyOffsets)); mix(size_t(w.bodyAdj));
	mix(size_t(w.partialsA)); mix(size_t(w.partialsB));
	mix(size_t(w.nr)); mix(size_t(w.nd)); mix(size_t(w.maxBodies));
	mix(size_t(w.robotHeader)); mix(size_t(w.robotOffsets)); mix(size_t(w.robotAdj));
	mix(size_t(w.robotPartialsA)); mix(size_t(w.robotPartialsB));
	mix(size_t(w.rx)); mix(size_t(w.rz)); mix(size_t(w.dofOffsets));
	mix(size_t(w.art.instances)); mix(size_t(w.art.bodyLinks));
	cudaStreamCaptureStatus capture;
	B4_CUDA_CHECK(cudaStreamIsCapturing(a.stream,&capture));
	const bool profiling = b4_HasCustomProfileZoneFunc() != 0;
	bool cache = capture == cudaStreamCaptureStatusNone && !profiling && !std::getenv("B4_DISABLE_SOLVER_GRAPHS");
	if (art && !art->empty() && !art->capturable())
		cache = false;
	{
		B4_PROFILE("primal_newton::iterate");
		d.graph.runCached(a.stream,cache,key,[&] { iterateCuda(w,m_settings,a.stream); });
	}
#endif
}

void b4_GpuPrimalNewtonSolverCUDA::solveAndIntegrate(const b4_GpuStepSolverArgsCUDA& a)
{
	B4_PROFILE("primal_newton");
	predict(a);
	solveVelocities(a);
	{
		B4_PROFILE("primal_newton::integrate");
		dvi::advancePoses(a.numBodies,reinterpret_cast<b4_RigidBodyCL*>(a.bodies),a.timeStep,a.angularDamping,a.stream);
		b4_GpuArticulationsCUDA* art = m_data->articulations;
		if (art && !art->empty())
			art->finishPrimalStep(a.timeStep, a.gravity, a.bodies, a.stream);
	}
}
