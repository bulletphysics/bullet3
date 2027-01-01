// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*
CUDA port of b4_OpenCL/BroadphaseCollision/b4_GpuSapBroadphase.cpp
Originally written by Erwin Coumans.
*/
#include "bullet4/broadphase/gpu_sap_broadphase_cuda.h"

#include "bullet4/common/array.h"
#include "bullet4/common/sort.h"
#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <iterator>

#include "bullet4/broadphase/kernels/sap_kernels_cuda.h"
#include "bullet4/parallel/radix_sort32_cuda.h"
#include "bullet4/parallel/kernels/copy_kernels_cuda.h"
#include "bullet4/common/vector3.h"
#include "bullet4/geometry/aabb_util.h"
#include "bullet4/common/logging.h"
#ifdef B4_CPU
#include "bullet4/cpu/cpu_launch_clamp.h"
//	Native parallel CPU SAP sweep handles up to this many AABBs without fiber-switched GPU kernels
static const long long kCpuSerialSapAabbs = 32768;
#endif

#define B4_SAP_WG_SIZE 64

static int b4_SapBlocks(int n, int wgSize = B4_SAP_WG_SIZE) { return (n + wgSize - 1) / wgSize; }

b4_GpuSapBroadphaseCUDA::b4_GpuSapBroadphaseCUDA(cudaStream_t stream, b4_GpuSapKernelType kernelType)
	: m_stream(stream),
	  m_pairCount(stream),
	  m_bestAxisGpu(stream),
	  m_variancePartials(stream),
	  m_variancePartials2(stream),
	  m_varianceSizedFor(-1),
	  m_allAabbsGPU(stream),
	  m_sum(stream),
	  m_sum2(stream),
	  m_smallAabbsMappingGPU(stream),
	  m_largeAabbsMappingGPU(stream),
	  m_overlappingPairs(stream),
	  m_gpuSmallSortData(stream),
	  m_gpuSmallSortedAabbs(stream),
	  m_smallMaxExtentGpu(stream),
	  m_kernelType(kernelType),
	  m_candidates(stream),
	  m_smallIndexOf(stream),
	  m_numPairs(stream)
{
	m_sorter = new b4_RadixSort32CUDA(stream);
	m_numPairs.resizeAndZeroAsync(1);
}

b4_GpuSapBroadphaseCUDA::~b4_GpuSapBroadphaseCUDA()
{
	delete m_sorter;
}

void b4_GpuSapBroadphaseCUDA::pollPairCount()
{
	m_pairCounts.poll([this](const PairCounts& c) {
		m_pairHighWater = std::max(m_pairHighWater, c.count);
		if (c.count > c.capacity)
			m_droppedPairs += c.count - c.capacity;
	});
}

long long b4_GpuSapBroadphaseCUDA::getDroppedPairs()
{
	B4_CUDA_CHECK(cudaStreamSynchronize(m_stream));
	pollPairCount();
	long long dropped = m_droppedPairs;
	m_pairCounts.peek([&](const PairCounts& c) { dropped += std::max(c.count - c.capacity, 0); });
	return dropped;
}

int b4_GpuSapBroadphaseCUDA::pairCapacity(int maxPairs) const
{
	if (m_deviceOnlyPairs)
		return m_devicePairCapacity > 0 ? std::min(maxPairs, m_devicePairCapacity) : maxPairs;
	//	coarse steps, so that the launches (and a graph of them) stay the same
	const int granularity = 4096;
	return std::min(maxPairs, ((2 * m_pairHighWater) / granularity + 1) * granularity);
}

void b4_GpuSapBroadphaseCUDA::setPairs(int numPairs)
{
	if (m_numPairs.size() != 1)
		m_numPairs.resizeAndZeroAsync(1);
	if (m_pairCount.size() == 1)
		b4_cuda::ClampCount(m_pairCount.getDeviceBuffer(), numPairs, m_numPairs.getDeviceBuffer(), m_stream, m_deviceOnlyPairs);
	else
		m_numPairs.copyFromHostPointer(&numPairs, 1, 0, true);
	m_overlappingPairs.resize(numPairs);
}

int b4_GpuSapBroadphaseCUDA::readNumOverlap()
{
	if (m_countExact)
		return getNumOverlap();
	int n = 0;
	B4_CUDA_CHECK(cudaMemcpyAsync(&n, m_numPairs.getDeviceBuffer(), sizeof(int), cudaMemcpyDeviceToHost, m_stream));
	B4_CUDA_CHECK(cudaStreamSynchronize(m_stream));
	return n;
}

/// conservative test for overlap between two aabbs
static bool TestAabbAgainstAabb2(const b4_Vector3& aabbMin1, const b4_Vector3& aabbMax1, const b4_Vector3& aabbMin2,
								 const b4_Vector3& aabbMax2)
{
	bool overlap = true;
	overlap = (aabbMin1.getX() > aabbMax2.getX() || aabbMax1.getX() < aabbMin2.getX()) ? false : overlap;
	overlap = (aabbMin1.getZ() > aabbMax2.getZ() || aabbMax1.getZ() < aabbMin2.getZ()) ? false : overlap;
	overlap = (aabbMin1.getY() > aabbMax2.getY() || aabbMax1.getY() < aabbMin2.getY()) ? false : overlap;
	return overlap;
}

void b4_GpuSapBroadphaseCUDA::calculateOverlappingPairsHost(int maxPairs)
{
	b4_Assert(m_allAabbsCPU.size() == (int)m_allAabbsGPU.size());
	m_allAabbsGPU.copyToHost(m_allAabbsCPU);

	int axis = 0;
	{
		b4_Vector3 s = b4_MakeVector3(0, 0, 0), s2 = b4_MakeVector3(0, 0, 0);
		int numRigidBodies = m_smallAabbsMappingCPU.size();

		for (int i = 0; i < numRigidBodies; i++)
		{
			b4_SapAabbCUDA aabb = this->m_allAabbsCPU[m_smallAabbsMappingCPU[i]];

			b4_Vector3 maxAabb = b4_MakeVector3(aabb.m_max[0], aabb.m_max[1], aabb.m_max[2]);
			b4_Vector3 minAabb = b4_MakeVector3(aabb.m_min[0], aabb.m_min[1], aabb.m_min[2]);
			b4_Vector3 centerAabb = (maxAabb + minAabb) * 0.5f;

			s += centerAabb;
			s2 += centerAabb * centerAabb;
		}
		b4_Vector3 v = s2 - (s * s) / (float)numRigidBodies;

		if (v[1] > v[0])
			axis = 1;
		if (v[2] > v[axis])
			axis = 2;
	}

	b4_AlignedObjectArray<b4_cuInt4> hostPairs;

	{
		int numSmallAabbs = m_smallAabbsMappingCPU.size();
		for (int i = 0; i < numSmallAabbs; i++)
		{
			b4_SapAabbCUDA smallAabbi = m_allAabbsCPU[m_smallAabbsMappingCPU[i]];

			for (int j = i + 1; j < numSmallAabbs; j++)
			{
				b4_SapAabbCUDA smallAabbj = m_allAabbsCPU[m_smallAabbsMappingCPU[j]];

				if (TestAabbAgainstAabb2((b4_Vector3&)smallAabbi.m_min, (b4_Vector3&)smallAabbi.m_max,
										 (b4_Vector3&)smallAabbj.m_min, (b4_Vector3&)smallAabbj.m_max))
				{
					b4_cuInt4 pair;
					int a = smallAabbi.m_minIndices[3];
					int b = smallAabbj.m_minIndices[3];
					if (a <= b)
					{
						pair.x = a;  //store the original index in the unsorted aabb array
						pair.y = b;
					}
					else
					{
						pair.x = b;  //store the original index in the unsorted aabb array
						pair.y = a;
					}
					hostPairs.push_back(pair);
				}
			}

			int numLargeAabbs = m_largeAabbsMappingCPU.size();

			for (int j = 0; j < numLargeAabbs; j++)
			{
				b4_SapAabbCUDA largeAabbj = m_allAabbsCPU[m_largeAabbsMappingCPU[j]];
				if (TestAabbAgainstAabb2((b4_Vector3&)smallAabbi.m_min, (b4_Vector3&)smallAabbi.m_max,
										 (b4_Vector3&)largeAabbj.m_min, (b4_Vector3&)largeAabbj.m_max))
				{
					b4_cuInt4 pair;
					int a = largeAabbj.m_minIndices[3];
					int b = smallAabbi.m_minIndices[3];
					if (a <= b)
					{
						pair.x = a;
						pair.y = b;  //store the original index in the unsorted aabb array
					}
					else
					{
						pair.x = b;
						pair.y = a;  //store the original index in the unsorted aabb array
					}

					hostPairs.push_back(pair);
				}
			}
		}
	}

	if (hostPairs.size() > maxPairs)
	{
		hostPairs.resize(maxPairs);
	}

	if (hostPairs.size())
	{
		m_overlappingPairs.copyFromHost(hostPairs);
	}
	else
	{
		m_overlappingPairs.resize(0);
	}
	//	(the count on the device too)
	m_pairCount.resize(0);
	m_countExact = true;
	setPairs(hostPairs.size());
}

void b4_GpuSapBroadphaseCUDA::reset()
{
	m_allAabbsGPU.resize(0);
	m_allAabbsCPU.resize(0);

	m_smallAabbsMappingGPU.resize(0);
	m_smallAabbsMappingCPU.resize(0);

	m_pairCount.resize(0);

	m_largeAabbsMappingGPU.resize(0);
	m_largeAabbsMappingCPU.resize(0);

	m_candidates.resize(0);
	m_smallIndexOf.resize(0);
	m_numCandidates = 0;
	m_numSmallCandidates = 0;
	m_pairFilter = {};
	++m_proxyVersion;
}

void b4_GpuSapBroadphaseCUDA::setCandidatePairs(b4_Span<const b4_cuInt2> bodyPairs)
{
	//	the proxies' AABB indices by their userPtr
	int maxUser = -1;
	for (int i = 0; i < m_allAabbsCPU.size(); ++i)
		maxUser = std::max(maxUser, m_allAabbsCPU[i].m_minIndices[3]);
	b4_Array<int> aabbOf((size_t)(maxUser + 1), -1);
	for (int i = 0; i < m_allAabbsCPU.size(); ++i)
		if (m_allAabbsCPU[i].m_minIndices[3] >= 0)
			aabbOf[(size_t)m_allAabbsCPU[i].m_minIndices[3]] = i;
	//	each AABB's place in the small AABBs (the sweep's tie-break), -1 for a large one
	b4_Array<int> smallIndexOf((size_t)m_allAabbsCPU.size(), -1);
	for (int i = 0; i < m_smallAabbsMappingCPU.size(); ++i)
		smallIndexOf[(size_t)m_smallAabbsMappingCPU[i]] = i;
	b4_Array<b4_cuInt2> candidates, largeSmall;
	candidates.reserve(bodyPairs.size());
	for (const b4_cuInt2& p : bodyPairs)
	{
		if (p.x < 0 || p.y < 0 || p.x > maxUser || p.y > maxUser || aabbOf[(size_t)p.x] < 0 || aabbOf[(size_t)p.y] < 0)
			continue;
		b4_cuInt2 c;
		c.x = aabbOf[(size_t)p.x];
		c.y = aabbOf[(size_t)p.y];
		const bool smallX = smallIndexOf[(size_t)c.x] >= 0, smallY = smallIndexOf[(size_t)c.y] >= 0;
		if (smallX && smallY)
			candidates.push_back(c);
		else if (smallX || smallY)
			largeSmall.push_back(c);  // the sweep leaves pairs of two large AABBs out
	}
	m_numSmallCandidates = (int)candidates.size();
	candidates.reserve(candidates.size() + largeSmall.size());
	for (const b4_cuInt2& c : largeSmall)
		candidates.push_back(c);
	m_numCandidates = (int)candidates.size();
	m_candidates.resize(m_numCandidates);
	m_smallIndexOf.resize(smallIndexOf.size());
	if (m_numCandidates)
	{
		m_candidates.copyFromHostPointer(candidates.data(), candidates.size());
		m_smallIndexOf.copyFromHostPointer(smallIndexOf.data(), smallIndexOf.size());
	}
}

void b4_GpuSapBroadphaseCUDA::calculateCandidatePairs(int maxPairs)
{
	B4_PROFILE("GPU candidate pairs");
	//	room for the pairs and their count as in calculateOverlappingPairs
	if (!m_overlappingPairs.getDeviceBuffer())
		m_overlappingPairs.reserveAddressSpace(maxPairs);
	int pairRoom = maxPairs;
	if (m_overlappingPairs.hasAddressSpace())
	{
		m_overlappingPairs.reserve(pairCapacity(maxPairs), false);
		pairRoom = (int)std::min<size_t>(maxPairs, m_overlappingPairs.capacity());
	}
	m_overlappingPairs.resize(pairRoom);
	m_pairCount.resizeAndZeroAsync(1);
	int* pairCount = m_pairCount.getDeviceBuffer();
	//	the sweep axis, which orients the pairs of two small AABBs as the sweep would
	const int* gAxis = m_numSmallCandidates ? computeBestAxis() : 0;
	b4_cuda::computePairsFromCandidates((const b4_cuda::btAabbCL*)m_allAabbsGPU.getDeviceBuffer(),
										 m_candidates.getDeviceBuffer(), m_numCandidates, m_numSmallCandidates,
										 m_smallIndexOf.getDeviceBuffer(), gAxis,
										 m_overlappingPairs.getDeviceBuffer(), pairCount, pairRoom, m_stream, m_pairFilter);
	int numPairs = 0;
	if (!m_deviceOnlyPairs && (m_exactCounts || m_firstPairCount.needed()))
	{
		numPairs = m_pairCount.at(0);
		if (numPairs > pairRoom && pairRoom < maxPairs)
		{
			m_pairHighWater = std::max(m_pairHighWater, std::min(numPairs, maxPairs));
			calculateCandidatePairs(maxPairs);
			return;
		}
		if (numPairs > maxPairs)
		{
			b4_Error("Error running out of pairs: numPairs = %d, maxPairs = %d.\n", numPairs, maxPairs);
			numPairs = maxPairs;
		}
		m_pairHighWater = std::max(m_pairHighWater, numPairs);
		m_firstPairCount.read(numPairs);
	}
	if (m_deviceOnlyPairs || !m_exactCounts)
		numPairs = pairCapacity(maxPairs);
	using AsyncCounts = b4_AsyncCountsCUDA<PairCounts>;
	if (!m_deviceOnlyPairs)
		m_pairCounts.issue(m_stream, {AsyncCounts::field(offsetof(PairCounts, count), pairCount),
									  AsyncCounts::value(offsetof(PairCounts, capacity), numPairs)});
	m_countExact = !m_deviceOnlyPairs && m_exactCounts;
	setPairs(numPairs);
}

const int* b4_GpuSapBroadphaseCUDA::computeBestAxis()
{
	const int numSmallAabbs = m_smallAabbsMappingCPU.size();
	if (numSmallAabbs)
	{
		B4_PROFILE("GPU compute best variance axis");
		//	Resizing is meant to happen only when the body count changes, but the
		//	original test compared a scratch buffer size - which it had just set to
		//	numSmallAabbs + 128 - against numSmallAabbs + 1, so it never matched
		//	and the block ran every step, including two synchronous
		//	copyFromHostPointer calls. At 4096 boxes that was 40% of the host time
		//	in a step. (The original's own "//slow?" comments suggest as much.)
		if (m_varianceSizedFor != numSmallAabbs)
		{
			m_sum.resize(numSmallAabbs);
			m_sum2.resize(numSmallAabbs);
			m_varianceSizedFor = numSmallAabbs;
		}
		if (m_bestAxisGpu.size() != 1)
			m_bestAxisGpu.resizeAndZeroAsync(1);

		b4_cuda::prepareSumVarianceKernel(
			b4_SapBlocks(numSmallAabbs), B4_SAP_WG_SIZE, (const b4_cuda::btAabbCL*)m_allAabbsGPU.getDeviceBuffer(),
			m_smallAabbsMappingGPU.getDeviceBuffer(), (b4_cuFloat4*)m_sum.getDeviceBuffer(),
			(b4_cuFloat4*)m_sum2.getDeviceBuffer(), numSmallAabbs, m_stream);

		//	Only the two totals are wanted, so this is a reduction, not a scan.
		//	It used to run b4_PrefixScanFloat4CUDA and read the last element; that
		//	scan's top-level pass keeps the per-block sums in a fixed
		//	__shared__ float4[2048], which caps it at 524 288 elements and writes
		//	off the end of shared memory past that - 82^3 = 551 368 boxes died
		//	with an illegal memory access on a card that was 94% free.
		//
		//	Two passes: over the data, then over the partials. The second is a
		//	single block with a grid-stride loop, so there is no ceiling.
		const int reduceBlocks = b4_SapBlocks(numSmallAabbs);
		m_variancePartials.resize(reduceBlocks);
		m_variancePartials2.resize(reduceBlocks);

		b4_cuda::reduceVarianceSumsKernel(reduceBlocks, B4_SAP_WG_SIZE, (const b4_cuFloat4*)m_sum.getDeviceBuffer(),
										 (const b4_cuFloat4*)m_sum2.getDeviceBuffer(), numSmallAabbs,
										 (b4_cuFloat4*)m_variancePartials.getDeviceBuffer(),
										 (b4_cuFloat4*)m_variancePartials2.getDeviceBuffer(), m_stream);
		b4_cuda::reduceVarianceSumsKernel(1, B4_SAP_WG_SIZE,
										 (const b4_cuFloat4*)m_variancePartials.getDeviceBuffer(),
										 (const b4_cuFloat4*)m_variancePartials2.getDeviceBuffer(), reduceBlocks,
										 (b4_cuFloat4*)m_variancePartials.getDeviceBuffer(),
										 (b4_cuFloat4*)m_variancePartials2.getDeviceBuffer(), m_stream);

		b4_cuda::selectBestVarianceAxisKernel((const b4_cuFloat4*)m_variancePartials.getDeviceBuffer(),
											 (const b4_cuFloat4*)m_variancePartials2.getDeviceBuffer(),
											 numSmallAabbs, m_bestAxisGpu.getDeviceBuffer(), m_stream);
		return m_bestAxisGpu.getDeviceBuffer();
	}
	return 0;
}

void b4_GpuSapBroadphaseCUDA::calculateOverlappingPairs(int maxPairs)
{
	if (m_kernelType == B4_GPU_SAP_KERNEL_BRUTE_FORCE_CPU)
	{
		calculateOverlappingPairsHost(maxPairs);
		return;
	}

	B4_PROFILE("GPU 1-axis SAP calculateOverlappingPairs");
	if (!m_deviceOnlyPairs) pollPairCount();
	if (m_numCandidates > 0)
	{
		calculateCandidatePairs(maxPairs);
		return;
	}

#ifdef B4_CPU
	//	The CPU engine: the sweep by one thread - the axis of the largest variance of the small AABBs' centres, their
	//	sort by the minimum along it (ties in their order), the large AABBs against them, then the sweep - the pairs
	//	the kernels find, oriented as they orient them. As kernels, the variance's reductions and the radix sort are
	//	blocks of fibers that switch at every barrier (a quarter of a millisecond a step for a robot on a course of
	//	80 boxes, where the work is a microsecond). For thousands of AABBs the kernels on all the threads are faster
	//	(64,000 boxes on 32 threads: 70 ms a frame against 168); set_cpu_options(broadphase=...) chooses either
	//	(see mmpCpuSerial).
	if (mmpCpuSerial(mmp_cpu::kCpuBroadphase, (long long)m_smallAabbsMappingCPU.size() + m_largeAabbsMappingGPU.size(),
					 kCpuSerialSapAabbs))
	{
		using b4_cuda::btAabbCL;
		const int numSmall = m_smallAabbsMappingCPU.size(), numLarge = m_largeAabbsMappingGPU.size();
		const btAabbCL* all = (const btAabbCL*)m_allAabbsGPU.getDeviceBuffer();
		const int* smallMapping = m_smallAabbsMappingGPU.getDeviceBuffer();
		int axis = 0;
		if (numSmall)
		{
			b4_cuFloat4 sum = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f), sum2 = sum;
			for (int i = 0; i < numSmall; ++i)
			{
				const btAabbCL& b = all[smallMapping[i]];
				const float c[3] = {(b.m_max.x + b.m_min.x) * 0.5f, (b.m_max.y + b.m_min.y) * 0.5f,
									(b.m_max.z + b.m_min.z) * 0.5f};
				sum.x += c[0];
				sum.y += c[1];
				sum.z += c[2];
				sum2.x += c[0] * c[0];
				sum2.y += c[1] * c[1];
				sum2.z += c[2] * c[2];
			}
			const float inv = 1.0f / (float)numSmall;
			const float vx = sum2.x - (sum.x * sum.x) * inv, vy = sum2.y - (sum.y * sum.y) * inv,
						vz = sum2.z - (sum.z * sum.z) * inv;
			float best = vx;
			if (vy > vx)
			{
				axis = 1;
				best = vy;
			}
			if (vz > best)
				axis = 2;
			if (m_bestAxisGpu.size() != 1)
				m_bestAxisGpu.resize(1);
			*m_bestAxisGpu.getDeviceBuffer() = axis;
		}
		//	(FloatFlip's keys: the order of the floats, -0 before +0)
		//	4-pass 8-bit LSD radix sort on 32-bit float-flipped keys preserves index order on ties
		//	(100% identical to sorting (key << 32 | idx)) and is ~3x faster than comparison sort.
		struct SapKey
		{
			unsigned int key;
			unsigned int idx;
		};
		static thread_local b4_Array<SapKey> keysA, keysB;
		keysA.resizeNoInit((size_t)numSmall);
		keysB.resizeNoInit((size_t)numSmall);
		for (int i = 0; i < numSmall; ++i)
		{
			unsigned int f;
			const float m = all[smallMapping[i]].m_minElems[axis];
			memcpy(&f, &m, sizeof(f));
			f ^= (unsigned int)(-(int)(f >> 31)) | 0x80000000u;
			keysA[(size_t)i] = SapKey{f, (unsigned int)i};
		}
		if (numSmall > 1)
		{
			unsigned int counts[4][256];
			memset(counts, 0, sizeof(counts));
			for (int i = 0; i < numSmall; ++i)
			{
				const unsigned int k = keysA[(size_t)i].key;
				counts[0][k & 0xffu]++;
				counts[1][(k >> 8) & 0xffu]++;
				counts[2][(k >> 16) & 0xffu]++;
				counts[3][(k >> 24) & 0xffu]++;
			}
			SapKey* src = keysA.data();
			SapKey* dst = keysB.data();
			for (int pass = 0; pass < 4; ++pass)
			{
				unsigned int* c = counts[pass];
				// Skip pass if all keys share the same byte
				bool singleBucket = false;
				unsigned int sum = 0;
				for (int b = 0; b < 256; ++b)
				{
					const unsigned int n = c[b];
					if (n == (unsigned int)numSmall)
					{
						singleBucket = true;
						break;
					}
					c[b] = sum;
					sum += n;
				}
				if (singleBucket)
					continue;
				const int shift = pass * 8;
				for (int i = 0; i < numSmall; ++i)
				{
					const unsigned int bucket = (src[i].key >> shift) & 0xffu;
					dst[c[bucket]++] = src[i];
				}
				SapKey* tmp = src;
				src = dst;
				dst = tmp;
			}
			if (src != keysA.data())
				memcpy(keysA.data(), src, (size_t)numSmall * sizeof(SapKey));
		}
		m_gpuSmallSortedAabbs.resize(numSmall);
		btAabbCL* sorted = (btAabbCL*)m_gpuSmallSortedAabbs.getDeviceBuffer();
		for (int i = 0; i < numSmall; ++i)
			sorted[i] = all[smallMapping[keysA[(size_t)i].idx]];
		if (!m_overlappingPairs.getDeviceBuffer())
			m_overlappingPairs.reserveAddressSpace(maxPairs);
		int pairRoom = maxPairs;
		if (m_overlappingPairs.hasAddressSpace())
		{
			m_overlappingPairs.reserve(pairCapacity(maxPairs), false);
			pairRoom = (int)std::min<size_t>(maxPairs, m_overlappingPairs.capacity());
		}
		m_overlappingPairs.resize(pairRoom);
		if (m_pairCount.size() != 1)
			m_pairCount.resize(1);
		int* pairCount = m_pairCount.getDeviceBuffer();
		*pairCount = 0;
		b4_cuInt4* pairs = m_overlappingPairs.getDeviceBuffer();
		auto overlap = [](const btAabbCL& a, const btAabbCL& b) {
			return !(a.m_min.x > b.m_max.x || a.m_max.x < b.m_min.x || a.m_min.z > b.m_max.z || a.m_max.z < b.m_min.z ||
					 a.m_min.y > b.m_max.y || a.m_max.y < b.m_min.y);
		};
		auto add = [&](int x, int y) {
			if (!m_pairFilter.allows(x, y)) return;
			const int slot = (*pairCount)++;
			if (slot < pairRoom)
				pairs[slot] = b4_cuInt4{x, y, -1, -1};
		};
		if (numLarge && numSmall)
		{
			const int* largeMapping = m_largeAabbsMappingGPU.getDeviceBuffer();
			if (numLarge <= 4)
			{
				for (int j = 0; j < numSmall; ++j)
					for (int i = 0; i < numLarge; ++i)
					{
						const btAabbCL& a = all[largeMapping[i]];
						const btAabbCL& b = all[smallMapping[j]];
						if (overlap(a, b))
							add(std::min(a.m_minIndices[3], b.m_minIndices[3]), std::max(a.m_minIndices[3], b.m_minIndices[3]));
					}
			}
			else
			{
				m_smallMaxExtentGpu.resize(1);
				*m_smallMaxExtentGpu.getDeviceBuffer() = 0;
				b4_cuda::computePairsLargeSorted(all, largeMapping, numLarge, sorted, numSmall,
												  m_smallMaxExtentGpu.getDeviceBuffer(), pairs, pairCount, axis, pairRoom,
												  m_stream, nullptr, m_pairFilter);
			}
		}
		const int axis1 = (axis + 1) % 3;
		const int axis2 = (axis + 2) % 3;
		if (numSmall >= 256 && mmp_cpu::hardwareThreads() > 1)
		{
			static constexpr int kSapChunk = 64;
			const size_t numChunks = (size_t)(numSmall + kSapChunk - 1) / kSapChunk;
			static thread_local b4_Array<b4_Array<b4_cuInt4>> chunkPairs;
			if (chunkPairs.size() < numChunks)
				chunkPairs.resize(numChunks);
			struct SapSweepTask
			{
				const btAabbCL* sorted;
				int numSmall;
				int axis, axis1, axis2;
				b4_cuda::SapPairFilter filter;
				b4_Array<b4_cuInt4>* chunkPairs;
			} sweepTask{sorted, numSmall, axis, axis1, axis2, m_pairFilter, chunkPairs.data()};
			mmp_cpu::parallelFor(
				numChunks,
				[](void* ctx, size_t c) {
					const SapSweepTask& t = *static_cast<const SapSweepTask*>(ctx);
					b4_Array<b4_cuInt4>& out = t.chunkPairs[c];
					out.resize(0);
					const int first = (int)c * kSapChunk;
					const int last = std::min(t.numSmall, first + kSapChunk);
					const int ax = t.axis, a1 = t.axis1, a2 = t.axis2;
					for (int i = first; i < last; ++i)
					{
						const btAabbCL& si = t.sorted[i];
						const float maxAx = si.m_maxElems[ax];
						const float min1 = si.m_minElems[a1], max1 = si.m_maxElems[a1];
						const float min2 = si.m_minElems[a2], max2 = si.m_maxElems[a2];
						const int idA = si.m_minIndices[3];
						for (int j = i + 1; j < t.numSmall && maxAx >= t.sorted[j].m_minElems[ax]; ++j)
						{
							const btAabbCL& sj = t.sorted[j];
							if (min1 <= sj.m_maxElems[a1] && max1 >= sj.m_minElems[a1] &&
								min2 <= sj.m_maxElems[a2] && max2 >= sj.m_minElems[a2])
							{
								const int idB = sj.m_minIndices[3];
								if (t.filter.allows(idA, idB))
									out.push_back(b4_cuInt4{idA, idB, -1, -1});
							}
						}
					}
				},
				&sweepTask);
			int cursor = *pairCount;
			for (size_t c = 0; c < numChunks; ++c)
			{
				const int n = (int)chunkPairs[c].size();
				if (n > 0 && cursor < pairRoom)
				{
					const int copyN = std::min(n, pairRoom - cursor);
					memcpy(pairs + cursor, chunkPairs[c].data(), (size_t)copyN * sizeof(b4_cuInt4));
				}
				cursor += n;
			}
			*pairCount = cursor;
		}
		else
		{
			for (int i = 0; i < numSmall; ++i)
			{
				const btAabbCL& si = sorted[i];
				const float maxAx = si.m_maxElems[axis];
				const float min1 = si.m_minElems[axis1], max1 = si.m_maxElems[axis1];
				const float min2 = si.m_minElems[axis2], max2 = si.m_maxElems[axis2];
				const int idA = si.m_minIndices[3];
				for (int j = i + 1; j < numSmall && maxAx >= sorted[j].m_minElems[axis]; ++j)
				{
					const btAabbCL& sj = sorted[j];
					if (min1 <= sj.m_maxElems[axis1] && max1 >= sj.m_minElems[axis1] &&
						min2 <= sj.m_maxElems[axis2] && max2 >= sj.m_minElems[axis2])
						add(idA, sj.m_minIndices[3]);
				}
			}
		}
		int numPairs = *pairCount;
		if (numPairs > pairRoom && pairRoom < maxPairs)
		{
			m_pairHighWater = std::max(m_pairHighWater, std::min(numPairs, maxPairs));
			calculateOverlappingPairs(maxPairs);
			return;
		}
		if (numPairs > maxPairs)
		{
			b4_Error("Error running out of pairs: numPairs = %d, maxPairs = %d.\n", numPairs, maxPairs);
			numPairs = maxPairs;
		}
		m_pairHighWater = std::max(m_pairHighWater, numPairs);
		if (m_deviceOnlyPairs)
			numPairs = pairCapacity(maxPairs);
		m_countExact = !m_deviceOnlyPairs;
		setPairs(numPairs);
		return;
	}
#endif
	//	`axis` stays 0 here; the value the kernels use comes from gAxis, computed on
	//	the device just below. It is only still a host variable because the kernels
	//	keep taking it by value for callers that do not supply gAxis.
	int axis = 0;
	const int* gAxis = 0;

	{
		int numSmallAabbs = m_smallAabbsMappingCPU.size();
		gAxis = computeBestAxis();

		m_gpuSmallSortData.resize(numSmallAabbs);

		if (m_smallAabbsMappingGPU.size())
		{
			B4_PROFILE("flipFloatKernel");
			b4_cuda::flipFloatKernel(b4_SapBlocks(numSmallAabbs), B4_SAP_WG_SIZE,
									(const b4_cuda::btAabbCL*)m_allAabbsGPU.getDeviceBuffer(),
									m_smallAabbsMappingGPU.getDeviceBuffer(),
									(b4_cuInt2*)m_gpuSmallSortData.getDeviceBuffer(), numSmallAabbs, axis, m_stream,
									gAxis);
		}

		if (m_gpuSmallSortData.size())
		{
			B4_PROFILE("gpu radix sort");
			m_sorter->execute(m_gpuSmallSortData);
		}

		m_gpuSmallSortedAabbs.resize(numSmallAabbs);
		if (numSmallAabbs)
		{
			B4_PROFILE("scatterKernel");
			b4_cuda::scatterKernel(b4_SapBlocks(numSmallAabbs), B4_SAP_WG_SIZE,
								  (const b4_cuda::btAabbCL*)m_allAabbsGPU.getDeviceBuffer(),
								  m_smallAabbsMappingGPU.getDeviceBuffer(),
								  (const b4_cuInt2*)m_gpuSmallSortData.getDeviceBuffer(),
								  (b4_cuda::btAabbCL*)m_gpuSmallSortedAabbs.getDeviceBuffer(), numSmallAabbs,
								  m_stream);
		}

		//	The pairs take memory as they need it: an address range of maxPairs with memory
		//	for the capacity the counts so far ask for, and the kernels write as many pairs
		//	as that has room for, counting all. Where the count is read back, a step with
		//	more pairs is run again with room for them (below).
		if (!m_overlappingPairs.getDeviceBuffer())
			m_overlappingPairs.reserveAddressSpace(maxPairs);
		int pairRoom = maxPairs;
		if (m_overlappingPairs.hasAddressSpace())
		{
			m_overlappingPairs.reserve(pairCapacity(maxPairs), false);
			pairRoom = (int)std::min<size_t>(maxPairs, m_overlappingPairs.capacity());
		}
		m_overlappingPairs.resize(pairRoom);

		//	Zeroed on the device: push_back() would synchronise the stream.
		m_pairCount.resizeAndZeroAsync(1);
		int numPairs = 0;

		{
			int numLargeAabbs = m_largeAabbsMappingGPU.size();
			if (numLargeAabbs && numSmallAabbs)
			{
				B4_PROFILE("sap2Kernel");
				if (numLargeAabbs <= 4)
				{
					// A few huge objects (typically ground): parallelize their full
					// cross product rather than assigning only one warp to each.
					const int localX = 4, localY = 64;
					dim3 blocks(1, (numSmallAabbs + localY - 1) / localY);
					dim3 threads(localX, localY);
					b4_cuda::computePairsKernelTwoArrays(
						blocks, threads, (const b4_cuda::btAabbCL*)m_allAabbsGPU.getDeviceBuffer(),
						m_largeAabbsMappingGPU.getDeviceBuffer(), m_smallAabbsMappingGPU.getDeviceBuffer(),
						m_overlappingPairs.getDeviceBuffer(), m_pairCount.getDeviceBuffer(), numLargeAabbs,
						numSmallAabbs, axis, pairRoom, m_stream, gAxis, m_pairFilter);
				}
				else
				{
					// Static anchors are classified as "large" too. Testing all of
					// them against every dynamic body is quadratic for joint grids.
					// Reuse the already sorted small AABBs to sweep only candidates.
					m_smallMaxExtentGpu.resizeAndZeroAsync(1);
					b4_cuda::computePairsLargeSorted(
						(const b4_cuda::btAabbCL*)m_allAabbsGPU.getDeviceBuffer(),
						m_largeAabbsMappingGPU.getDeviceBuffer(), numLargeAabbs,
						(const b4_cuda::btAabbCL*)m_gpuSmallSortedAabbs.getDeviceBuffer(), numSmallAabbs,
						m_smallMaxExtentGpu.getDeviceBuffer(), m_overlappingPairs.getDeviceBuffer(),
						m_pairCount.getDeviceBuffer(), axis, pairRoom, m_stream, gAxis, m_pairFilter);
				}
				//	The count is not read here: the sap pass below appends to the
				//	same counter and reads it once, which is the only read this
				//	function needs.
			}
		}
		if (m_gpuSmallSortedAabbs.size())
		{
			B4_PROFILE("sapKernel");
			const b4_cuda::btAabbCL* aabbs = (const b4_cuda::btAabbCL*)m_gpuSmallSortedAabbs.getDeviceBuffer();
			b4_cuInt4* pairsOut = m_overlappingPairs.getDeviceBuffer();
			int* pairCount = m_pairCount.getDeviceBuffer();
			const int blocks = b4_SapBlocks(numSmallAabbs);

			switch (m_kernelType)
			{
				case B4_GPU_SAP_KERNEL_BRUTE_FORCE_GPU:
					b4_cuda::computePairsKernelBruteForce(blocks, B4_SAP_WG_SIZE, aabbs, pairsOut, pairCount,
														 numSmallAabbs, axis, pairRoom, m_stream, gAxis, m_pairFilter);
					break;
				case B4_GPU_SAP_KERNEL_ORIGINAL:
					b4_cuda::computePairsKernelOriginal(blocks, B4_SAP_WG_SIZE, aabbs, pairsOut, pairCount,
													   numSmallAabbs, axis, pairRoom, m_stream, gAxis, m_pairFilter);
					break;
				case B4_GPU_SAP_KERNEL_BARRIER:
					b4_cuda::computePairsKernelBarrier(blocks, B4_SAP_WG_SIZE, aabbs, pairsOut, pairCount,
													  numSmallAabbs, axis, pairRoom, m_stream, gAxis, m_pairFilter);
					break;
				case B4_GPU_SAP_KERNEL_LOCAL_SHARED_MEMORY:
				default:
					b4_cuda::computePairsKernelLocalSharedMemory(blocks, B4_SAP_WG_SIZE, aabbs, pairsOut, pairCount,
																numSmallAabbs, axis, pairRoom, m_stream, gAxis, m_pairFilter);
					break;
			}
			//	The count stays on the device: with exact counts (and for the first
			//	capacity) it is read back here, waiting for the stream; else the
			//	pairs are a capacity that follows the earlier counts, read back without
			//	waiting, and the consumers read the count, clamped to it, on the device.
			if (!m_deviceOnlyPairs && (m_exactCounts || m_firstPairCount.needed()))
			{
				numPairs = m_pairCount.at(0);
				if (numPairs > pairRoom && pairRoom < maxPairs)
				{
					//	More than there was room for: again, with room for them.
					m_pairHighWater = std::max(m_pairHighWater, std::min(numPairs, maxPairs));
					calculateOverlappingPairs(maxPairs);
					return;
				}
				if (numPairs > maxPairs)
				{
					b4_Error("Error running out of pairs: numPairs = %d, maxPairs = %d.\n", numPairs, maxPairs);
					numPairs = maxPairs;
				}
				m_pairHighWater = std::max(m_pairHighWater, numPairs);
				m_firstPairCount.read(numPairs);
			}
			if (m_deviceOnlyPairs || !m_exactCounts)
				numPairs = pairCapacity(maxPairs);
			using AsyncCounts = b4_AsyncCountsCUDA<PairCounts>;
			if (!m_deviceOnlyPairs) m_pairCounts.issue(m_stream, {AsyncCounts::field(offsetof(PairCounts, count), pairCount),
										  AsyncCounts::value(offsetof(PairCounts, capacity), numPairs)});
		}

		m_countExact = !m_deviceOnlyPairs && (m_exactCounts || !m_gpuSmallSortedAabbs.size());
		setPairs(numPairs);
	}
}

void b4_GpuSapBroadphaseCUDA::writeAabbsToGpu()
{
	m_smallAabbsMappingGPU.copyFromHost(m_smallAabbsMappingCPU);
	m_largeAabbsMappingGPU.copyFromHost(m_largeAabbsMappingCPU);

	m_allAabbsGPU.copyFromHost(m_allAabbsCPU);  //might not be necessary, the 'setupGpuAabbsFull' already takes care of this
}

void b4_GpuSapBroadphaseCUDA::createLargeProxy(const b4_Vector3& aabbMin, const b4_Vector3& aabbMax, int userPtr,
											  int collisionFilterGroup, int collisionFilterMask)
{
	++m_proxyVersion;
	int index = userPtr;
	b4_SapAabbCUDA aabb;
	for (int i = 0; i < 4; i++)
	{
		aabb.m_min[i] = aabbMin[i];
		aabb.m_max[i] = aabbMax[i];
	}
	aabb.m_minIndices[3] = index;
	aabb.m_signedMaxIndices[3] = m_allAabbsCPU.size();
	m_largeAabbsMappingCPU.push_back(m_allAabbsCPU.size());

	m_allAabbsCPU.push_back(aabb);
}

void b4_GpuSapBroadphaseCUDA::createProxy(const b4_Vector3& aabbMin, const b4_Vector3& aabbMax, int userPtr,
										 int collisionFilterGroup, int collisionFilterMask)
{
	++m_proxyVersion;
	int index = userPtr;
	b4_SapAabbCUDA aabb;
	for (int i = 0; i < 4; i++)
	{
		aabb.m_min[i] = aabbMin[i];
		aabb.m_max[i] = aabbMax[i];
	}
	aabb.m_minIndices[3] = index;
	aabb.m_signedMaxIndices[3] = m_allAabbsCPU.size();
	m_smallAabbsMappingCPU.push_back(m_allAabbsCPU.size());

	m_allAabbsCPU.push_back(aabb);
}

b4_SapAabbCUDA* b4_GpuSapBroadphaseCUDA::getAabbBufferWS() { return m_allAabbsGPU.getDeviceBuffer(); }

int b4_GpuSapBroadphaseCUDA::getNumOverlap() { return m_overlappingPairs.size(); }

b4_cuInt4* b4_GpuSapBroadphaseCUDA::getOverlappingPairBuffer() { return m_overlappingPairs.getDeviceBuffer(); }

b4_CudaArray<b4_cuInt4>& b4_GpuSapBroadphaseCUDA::getOverlappingPairsGPU() { return m_overlappingPairs; }

b4_CudaArray<int>& b4_GpuSapBroadphaseCUDA::getSmallAabbIndicesGPU() { return m_smallAabbsMappingGPU; }

b4_CudaArray<int>& b4_GpuSapBroadphaseCUDA::getLargeAabbIndicesGPU() { return m_largeAabbsMappingGPU; }
