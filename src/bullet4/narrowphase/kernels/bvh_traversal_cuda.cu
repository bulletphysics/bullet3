// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*
CUDA port of bullet4/collision/NarrowPhaseCollision/kernels/bvhTraversal.cl
Written by Erwin Coumans.
*/
#ifdef B4_CPU
#include "bullet4/common/array.h"
#include "bullet4/cpu/cpu_launch_clamp.h"
#include <algorithm>
#include <cstring>
#endif
#include "bvh_traversal_cuda.h"
#include "bullet4/shared/launch.h"

namespace b4_cuda
{
using namespace bvh;

namespace
{
__device__ int b4_cuGetTriangleIndex(const btQuantizedBvhNode* rootNode)
{
	unsigned int x = 0;
	unsigned int y = (~(x & 0)) << (31 - B4_BVH_MAX_NUM_PARTS_IN_BITS);
	// Get only the lower bits where the triangle index is stored
	return (rootNode->m_escapeIndexOrTriangleIndex & ~(y));
}

__device__ int isLeaf(const btQuantizedBvhNode* rootNode)
{
	//skipindex is negative (internal node), triangleindex >=0 (leafnode)
	return (rootNode->m_escapeIndexOrTriangleIndex >= 0) ? 1 : 0;
}

__device__ int b4_cuGetEscapeIndex(const btQuantizedBvhNode* rootNode)
{
	return -rootNode->m_escapeIndexOrTriangleIndex;
}

__device__ int testQuantizedAabbAgainstQuantizedAabb(const unsigned short int* aabbMin1,
													 const unsigned short int* aabbMax1,
													 const unsigned short int* aabbMin2,
													 const unsigned short int* aabbMax2)
{
	if (aabbMin1[0] > aabbMax2[0]) return 0;
	if (aabbMax1[0] < aabbMin2[0]) return 0;
	if (aabbMin1[1] > aabbMax2[1]) return 0;
	if (aabbMax1[1] < aabbMin2[1]) return 0;
	if (aabbMin1[2] > aabbMax2[2]) return 0;
	if (aabbMax1[2] < aabbMin2[2]) return 0;
	return 1;
}

__device__ void quantizeWithClamp(unsigned short* out, b4_cuFloat4 point2, int isMax, b4_cuFloat4 bvhAabbMin,
								  b4_cuFloat4 bvhAabbMax, b4_cuFloat4 bvhQuantization)
{
	b4_cuFloat4 clampedPoint = max(point2, bvhAabbMin);
	clampedPoint = min(clampedPoint, bvhAabbMax);

	b4_cuFloat4 v = (clampedPoint - bvhAabbMin) * bvhQuantization;
	if (isMax)
	{
		out[0] = (unsigned short)(((unsigned short)(v.x + 1.f) | 1));
		out[1] = (unsigned short)(((unsigned short)(v.y + 1.f) | 1));
		out[2] = (unsigned short)(((unsigned short)(v.z + 1.f) | 1));
	}
	else
	{
		out[0] = (unsigned short)(((unsigned short)(v.x) & 0xfffe));
		out[1] = (unsigned short)(((unsigned short)(v.y) & 0xfffe));
		out[2] = (unsigned short)(((unsigned short)(v.z) & 0xfffe));
	}
}

// work-in-progress
__global__ void bvhTraversalKernelImpl(const b4_cuInt4* pairs, const BodyData* rigidBodies,
									   const btCollidableGpu* collidables, btAabbCL* aabbs, b4_cuInt4* concavePairsOut,
									   volatile int* numConcavePairsOut, const btBvhSubtreeInfo* subtreeHeadersRoot,
									   const btQuantizedBvhNode* quantizedNodesRoot, const b4_cuBvhInfo* bvhInfos,
									   int numPairs, int maxNumConcavePairsCapacity, const int* gNumPairs, int midphase,
									   b4_cuSpeculative spec)
{
	B4_CU_SPECULATIVE_FROM_DEVICE(spec);
	//	Launch grids are sized from a reserved capacity so they stay fixed
	//	across steps (a CUDA graph bakes them in); the real count comes from
	//	device memory. See b4_CudaGraphRegionCUDA.
	if (gNumPairs)
		numPairs = *gNumPairs;

	int id = get_global_id(0);
	if (id >= numPairs)
		return;

	int bodyIndexA = pairs[id].x;
	int bodyIndexB = pairs[id].y;
	B4_CU_SPECULATIVE_FOR_PAIR(spec, bodyIndexA, bodyIndexB);
	int collidableIndexA = rigidBodies[bodyIndexA].m_collidableIdx;
	int collidableIndexB = rigidBodies[bodyIndexB].m_collidableIdx;

	//once the broadphase avoids static-static pairs, we can remove this test
	if ((rigidBodies[bodyIndexA].m_invMass == 0) && (rigidBodies[bodyIndexB].m_invMass == 0))
	{
		return;
	}

	//	A compound against a triangle mesh, whichever comes first in the pair: see
	//	b4_CompoundMidphase.h. The pairs put the mesh first, as the concave stages
	//	expect, then the triangle and the child's index in the shared child array.
	const int shapeTypeA = collidables[collidableIndexA].m_shapeType;
	const int shapeTypeB = collidables[collidableIndexB].m_shapeType;
	const bool meshFirst = shapeTypeA == B4_BVH_SHAPE_CONCAVE_TRIMESH && shapeTypeB == B4_BVH_SHAPE_COMPOUND_OF_CONVEX_HULLS;
	const bool meshSecond = shapeTypeB == B4_BVH_SHAPE_CONCAVE_TRIMESH && shapeTypeA == B4_BVH_SHAPE_COMPOUND_OF_CONVEX_HULLS;
	if (midphase != B4_COMPOUND_MIDPHASE_LEGACY && (meshFirst || meshSecond))
	{
		//	B4_COMPOUND_MIDPHASE_BVH runs in compoundMidphaseKernel, a warp per pair;
		//	this is the flat one: the triangles under the whole compound's box, as in
		//	the legacy midphase, and then each child's box against each of theirs.
		if (midphase != B4_COMPOUND_MIDPHASE_FLAT)
			return;
		const int meshBody = meshFirst ? bodyIndexA : bodyIndexB;
		const int compoundBody = meshFirst ? bodyIndexB : bodyIndexA;
		const btCollidableGpu mesh = collidables[meshFirst ? collidableIndexA : collidableIndexB];
		const btCollidableGpu compound = collidables[meshFirst ? collidableIndexB : collidableIndexA];
		const b4_cuBvhInfo meshInfo = bvhInfos[mesh.m_numChildShapes];  //	m_bvhIndex
		const b4_cuBvhInfo compoundInfo = bvhInfos[compound.blaat2];    //	m_compoundBvhIndex
		const btQuantizedBvhNode* meshNodes = &quantizedNodesRoot[meshInfo.m_nodeOffset];
		const btQuantizedBvhNode* compoundNodes = &quantizedNodesRoot[compoundInfo.m_nodeOffset];
		auto emitPair = [&](int triangle, int child) {
			int pairIdx = atomic_inc((int*)numConcavePairsOut);
			if (pairIdx < maxNumConcavePairsCapacity)
				concavePairsOut[pairIdx] = b4_cuMakeInt4(meshBody, compoundBody, triangle, compound.m_shapeIndex + child);
		};
		//	The compound in the mesh's frame, and the mesh in the compound's.
		const b4_cuMidphaseTransform x =
			b4_cuMidphaseRelative(rigidBodies[meshBody].m_pos, rigidBodies[meshBody].m_quat,
								   rigidBodies[compoundBody].m_pos, rigidBodies[compoundBody].m_quat);
		const b4_cuMidphaseTransform back =
			b4_cuMidphaseRelative(rigidBodies[compoundBody].m_pos, rigidBodies[compoundBody].m_quat,
								   rigidBodies[meshBody].m_pos, rigidBodies[meshBody].m_quat);
		//	(the boxes grown as far as speculative contacts reach: b4_Collidable.h)
		const b4_cuFloat4 reach = b4_cuMakeFloat4(spec.convex, spec.convex, spec.convex, 0.f);
		b4_cuFloat4 centre, half;
		b4_cuMidphaseNodeBox(compoundNodes[0], compoundInfo, &centre, &half);
		b4_cuMidphaseBoxIntoA(x, centre - half, centre + half, &centre, &half);
		half += reach;
		b4_cuMidphaseQuery(meshNodes, meshInfo, 0, centre, half, false, [&](int triangle, int node) {
			b4_cuFloat4 c, h;
			b4_cuMidphaseNodeBox(meshNodes[node], meshInfo, &c, &h);
			b4_cuMidphaseBoxIntoA(back, c - h, c + h, &c, &h);
			h += reach;
			b4_cuMidphaseQuery(compoundNodes, compoundInfo, 0, c, h, true, [&](int child, int) { emitPair(triangle, child); });
		});
		return;
	}

	if (shapeTypeA != B4_BVH_SHAPE_CONCAVE_TRIMESH)
	{
		//	A capsule before the mesh (the broadphase orders a pair by body index): the pair puts the mesh first, as
		//	the concave stages expect.
		if (shapeTypeB != B4_BVH_SHAPE_CONCAVE_TRIMESH || shapeTypeA != B4_BVH_SHAPE_CAPSULE)
			return;
		const int body = bodyIndexA, collidable = collidableIndexA;
		bodyIndexA = bodyIndexB;
		collidableIndexA = collidableIndexB;
		bodyIndexB = body;
		collidableIndexB = collidable;
	}
	const int otherType = collidables[collidableIndexB].m_shapeType;

	if (otherType != B4_BVH_SHAPE_CONVEX_HULL && otherType != B4_BVH_SHAPE_SPHERE &&
		otherType != B4_BVH_SHAPE_COMPOUND_OF_CONVEX_HULLS && otherType != B4_BVH_SHAPE_CAPSULE)
		return;

	b4_cuBvhInfo bvhInfo = bvhInfos[collidables[collidableIndexA].m_numChildShapes];

	if (midphase != B4_COMPOUND_MIDPHASE_LEGACY)
	{
		//	A convex shape, a sphere or a capsule (a compound has returned above). The tree is
		//	walked from its root rather than subtree header by subtree header - for
		//	a mesh at the origin, the same triangles in the same order - because a
		//	large mesh has hundreds of headers, and one thread testing each in turn
		//	is most of this kernel's time. The body's world box is carried into the
		//	mesh's frame, so a mesh that is not at the origin works too.
		const b4_cuMidphaseTransform x =
			b4_cuMidphaseRelative(rigidBodies[bodyIndexA].m_pos, rigidBodies[bodyIndexA].m_quat,
								   b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f), b4_cuMakeFloat4(0.f, 0.f, 0.f, 1.f));
		b4_cuFloat4 centre, half;
		b4_cuMidphaseBoxIntoA(x, aabbs[bodyIndexB].m_min, aabbs[bodyIndexB].m_max, &centre, &half);
		int localTris[64];
		int localCount = 0;
		auto flushLocal = [&]() {
			if (localCount <= 0)
				return;
			int base = atomic_add((int*)numConcavePairsOut, localCount);
			for (int k = 0; k < localCount; ++k)
			{
				if (base + k < maxNumConcavePairsCapacity)
					concavePairsOut[base + k] = b4_cuMakeInt4(bodyIndexA, bodyIndexB, localTris[k], 0);
			}
			localCount = 0;
		};
		b4_cuMidphaseQuery(&quantizedNodesRoot[bvhInfo.m_nodeOffset], bvhInfo, 0, centre, half, false,
							[&](int triangle, int) {
								localTris[localCount++] = triangle;
								if (localCount == 64)
									flushLocal();
							});
		flushLocal();
		return;
	}

	b4_cuFloat4 bvhAabbMin = bvhInfo.m_aabbMin;
	b4_cuFloat4 bvhAabbMax = bvhInfo.m_aabbMax;
	b4_cuFloat4 bvhQuantization = bvhInfo.m_quantization;
	int numSubtreeHeaders = bvhInfo.m_numSubTrees;
	const btBvhSubtreeInfo* subtreeHeaders = &subtreeHeadersRoot[bvhInfo.m_subTreeOffset];
	const btQuantizedBvhNode* quantizedNodes = &quantizedNodesRoot[bvhInfo.m_nodeOffset];

	//	The tree is in the mesh's frame: the body's world box is carried into it, unless the mesh is at the origin
	//	(Bullet3's case, which used the world box as it is - so a mesh body anywhere else got no pairs).
	b4_cuFloat4 queryMin = aabbs[bodyIndexB].m_min, queryMax = aabbs[bodyIndexB].m_max;
	{
		const b4_cuFloat4 meshPos = rigidBodies[bodyIndexA].m_pos, meshOrn = rigidBodies[bodyIndexA].m_quat;
		if (meshPos.x != 0.f || meshPos.y != 0.f || meshPos.z != 0.f || meshOrn.x != 0.f || meshOrn.y != 0.f ||
			meshOrn.z != 0.f)
		{
			const b4_cuMidphaseTransform x =
				b4_cuMidphaseRelative(meshPos, meshOrn, b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f),
									   b4_cuMakeFloat4(0.f, 0.f, 0.f, 1.f));
			b4_cuFloat4 centre, half;
			b4_cuMidphaseBoxIntoA(x, queryMin, queryMax, &centre, &half);
			queryMin = centre - half;
			queryMax = centre + half;
		}
	}
	unsigned short int quantizedQueryAabbMin[3];
	unsigned short int quantizedQueryAabbMax[3];
	quantizeWithClamp(quantizedQueryAabbMin, queryMin, false, bvhAabbMin, bvhAabbMax, bvhQuantization);
	quantizeWithClamp(quantizedQueryAabbMax, queryMax, true, bvhAabbMin, bvhAabbMax, bvhQuantization);

	for (int i = 0; i < numSubtreeHeaders; i++)
	{
		btBvhSubtreeInfo subtree = subtreeHeaders[i];

		int overlap = testQuantizedAabbAgainstQuantizedAabb(quantizedQueryAabbMin, quantizedQueryAabbMax,
															subtree.m_quantizedAabbMin, subtree.m_quantizedAabbMax);
		if (overlap != 0)
		{
			int startNodeIndex = subtree.m_rootNodeIndex;
			int endNodeIndex = subtree.m_rootNodeIndex + subtree.m_subtreeSize;
			int curIndex = startNodeIndex;
			int escapeIndex;
			int b4_cuIsLeafNode;
			int aabbOverlap;
			while (curIndex < endNodeIndex)
			{
				btQuantizedBvhNode rootNode = quantizedNodes[curIndex];
				aabbOverlap = testQuantizedAabbAgainstQuantizedAabb(quantizedQueryAabbMin, quantizedQueryAabbMax,
																	rootNode.m_quantizedAabbMin,
																	rootNode.m_quantizedAabbMax);
				b4_cuIsLeafNode = isLeaf(&rootNode);
				if (aabbOverlap)
				{
					if (b4_cuIsLeafNode)
					{
						int triangleIndex = b4_cuGetTriangleIndex(&rootNode);
						if (otherType == B4_BVH_SHAPE_COMPOUND_OF_CONVEX_HULLS)
						{
							int numChildrenB = collidables[collidableIndexB].m_numChildShapes;
							int pairIdx = atomic_add((int*)numConcavePairsOut, numChildrenB);
							for (int b = 0; b < numChildrenB; b++)
							{
								if ((pairIdx + b) < maxNumConcavePairsCapacity)
								{
									int childShapeIndexB = collidables[collidableIndexB].m_shapeIndex + b;
									b4_cuInt4 newPair = b4_cuMakeInt4(bodyIndexA, bodyIndexB, triangleIndex,
																childShapeIndexB);
									concavePairsOut[pairIdx + b] = newPair;
								}
							}
						}
						else
						{
							int pairIdx = atomic_inc((int*)numConcavePairsOut);
							if (pairIdx < maxNumConcavePairsCapacity)
							{
								b4_cuInt4 newPair = b4_cuMakeInt4(bodyIndexA, bodyIndexB, triangleIndex, 0);
								concavePairsOut[pairIdx] = newPair;
							}
						}
					}
					curIndex++;
				}
				else
				{
					if (b4_cuIsLeafNode)
					{
						curIndex++;
					}
					else
					{
						escapeIndex = b4_cuGetEscapeIndex(&rootNode);
						curIndex += escapeIndex;
					}
				}
			}
		}
	}
}

}  // namespace

void bvhTraversalKernel(int blocks, int blockSize, const b4_cuInt4* pairs, const BodyData* rigidBodies,
						const btCollidableGpu* collidables, btAabbCL* aabbs, b4_cuInt4* concavePairsOut,
						int* numConcavePairsOut, const btBvhSubtreeInfo* subtreeHeadersRoot,
						const btQuantizedBvhNode* quantizedNodesRoot, const b4_cuBvhInfo* bvhInfos, int numPairs,
						int maxNumConcavePairsCapacity, cudaStream_t stream, const int* gNumPairs, int midphase,
						b4_cuSpeculative spec)
{
#ifdef B4_CPU
	const int actualPairs = gNumPairs ? std::min(*gNumPairs, numPairs) : numPairs;
	if (actualPairs <= 0)
		return;
	//	Zero-atomic, deterministic chunked CPU BVH traversal for non-legacy midphase:
	//	eliminates global atomic_inc contention across CPU cores while preserving exact pair order.
	if (midphase != B4_COMPOUND_MIDPHASE_LEGACY)
	{
		B4_CU_SPECULATIVE_FROM_DEVICE(spec);
		static constexpr int kChunk = 64;
		const size_t numChunks = (size_t)(actualPairs + kChunk - 1) / kChunk;
		struct BvhChunkScratch
		{
			b4_Array<b4_Array<b4_cuInt4>> chunks;
			b4_Array<int> offsets;
		};
		static thread_local BvhChunkScratch scratch;
		if (scratch.chunks.size() < numChunks)
			scratch.chunks.resize(numChunks);
		scratch.offsets.resize(numChunks);
		struct BvhCpuTask
		{
			const b4_cuInt4* pairs;
			const BodyData* rigidBodies;
			const btCollidableGpu* collidables;
			const btAabbCL* aabbs;
			const btQuantizedBvhNode* quantizedNodesRoot;
			const b4_cuBvhInfo* bvhInfos;
			int actualPairs;
			int midphase;
			b4_cuSpeculative spec;
			b4_Array<b4_cuInt4>* chunks;
		} task{pairs, rigidBodies, collidables, aabbs, quantizedNodesRoot, bvhInfos, actualPairs, midphase, spec,
			   scratch.chunks.data()};

		auto runChunk = [](void* ctx, size_t c) {
			const BvhCpuTask& t = *static_cast<const BvhCpuTask*>(ctx);
			b4_Array<b4_cuInt4>& out = t.chunks[c];
			out.resize(0);
			const int first = (int)c * kChunk;
			const int last = std::min(t.actualPairs, first + kChunk);
			for (int id = first; id < last; ++id)
			{
				int bodyIndexA = t.pairs[id].x;
				int bodyIndexB = t.pairs[id].y;
				b4_cuSpeculative pspec = t.spec;
				B4_CU_SPECULATIVE_FOR_PAIR(pspec, bodyIndexA, bodyIndexB);
				const BodyData& rbA = t.rigidBodies[bodyIndexA];
				const BodyData& rbB = t.rigidBodies[bodyIndexB];
				if (rbA.m_invMass == 0 && rbB.m_invMass == 0)
					continue;
				int collidableIndexA = rbA.m_collidableIdx;
				int collidableIndexB = rbB.m_collidableIdx;
				const int shapeTypeA = t.collidables[collidableIndexA].m_shapeType;
				const int shapeTypeB = t.collidables[collidableIndexB].m_shapeType;
				const bool meshFirst = shapeTypeA == B4_BVH_SHAPE_CONCAVE_TRIMESH &&
									   shapeTypeB == B4_BVH_SHAPE_COMPOUND_OF_CONVEX_HULLS;
				const bool meshSecond = shapeTypeB == B4_BVH_SHAPE_CONCAVE_TRIMESH &&
										shapeTypeA == B4_BVH_SHAPE_COMPOUND_OF_CONVEX_HULLS;
				if (meshFirst || meshSecond)
				{
					if (t.midphase != B4_COMPOUND_MIDPHASE_FLAT)
						continue;
					const int meshBody = meshFirst ? bodyIndexA : bodyIndexB;
					const int compoundBody = meshFirst ? bodyIndexB : bodyIndexA;
					const btCollidableGpu mesh = t.collidables[meshFirst ? collidableIndexA : collidableIndexB];
					const btCollidableGpu compound = t.collidables[meshFirst ? collidableIndexB : collidableIndexA];
					const b4_cuBvhInfo meshInfo = t.bvhInfos[mesh.m_numChildShapes];
					const b4_cuBvhInfo compoundInfo = t.bvhInfos[compound.blaat2];
					const btQuantizedBvhNode* meshNodes = &t.quantizedNodesRoot[meshInfo.m_nodeOffset];
					const btQuantizedBvhNode* compoundNodes = &t.quantizedNodesRoot[compoundInfo.m_nodeOffset];
					const b4_cuMidphaseTransform x = b4_cuMidphaseRelative(
						t.rigidBodies[meshBody].m_pos, t.rigidBodies[meshBody].m_quat,
						t.rigidBodies[compoundBody].m_pos, t.rigidBodies[compoundBody].m_quat);
					const b4_cuMidphaseTransform back = b4_cuMidphaseRelative(
						t.rigidBodies[compoundBody].m_pos, t.rigidBodies[compoundBody].m_quat,
						t.rigidBodies[meshBody].m_pos, t.rigidBodies[meshBody].m_quat);
					const b4_cuFloat4 reach = b4_cuMakeFloat4(pspec.convex, pspec.convex, pspec.convex, 0.f);
					b4_cuFloat4 centre, half;
					b4_cuMidphaseNodeBox(compoundNodes[0], compoundInfo, &centre, &half);
					b4_cuMidphaseBoxIntoA(x, centre - half, centre + half, &centre, &half);
					half += reach;
					b4_cuMidphaseQuery(meshNodes, meshInfo, 0, centre, half, false, [&](int triangle, int node) {
						b4_cuFloat4 mc, mh;
						b4_cuMidphaseNodeBox(meshNodes[node], meshInfo, &mc, &mh);
						b4_cuMidphaseBoxIntoA(back, mc - mh, mc + mh, &mc, &mh);
						mh += reach;
						b4_cuMidphaseQuery(compoundNodes, compoundInfo, 0, mc, mh, true, [&](int child, int) {
							out.push_back(b4_cuMakeInt4(meshBody, compoundBody, triangle, compound.m_shapeIndex + child));
						});
					});
					continue;
				}
				if (shapeTypeA != B4_BVH_SHAPE_CONCAVE_TRIMESH)
				{
					if (shapeTypeB != B4_BVH_SHAPE_CONCAVE_TRIMESH || shapeTypeA != B4_BVH_SHAPE_CAPSULE)
						continue;
					const int body = bodyIndexA, collidable = collidableIndexA;
					bodyIndexA = bodyIndexB;
					collidableIndexA = collidableIndexB;
					bodyIndexB = body;
					collidableIndexB = collidable;
				}
				const int otherType = t.collidables[collidableIndexB].m_shapeType;
				if (otherType != B4_BVH_SHAPE_CONVEX_HULL && otherType != B4_BVH_SHAPE_SPHERE &&
					otherType != B4_BVH_SHAPE_COMPOUND_OF_CONVEX_HULLS && otherType != B4_BVH_SHAPE_CAPSULE)
					continue;
				const b4_cuBvhInfo bvhInfo = t.bvhInfos[t.collidables[collidableIndexA].m_numChildShapes];
				const b4_cuMidphaseTransform x = b4_cuMidphaseRelative(
					t.rigidBodies[bodyIndexA].m_pos, t.rigidBodies[bodyIndexA].m_quat,
					b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f), b4_cuMakeFloat4(0.f, 0.f, 0.f, 1.f));
				b4_cuFloat4 centre, half;
				b4_cuMidphaseBoxIntoA(x, t.aabbs[bodyIndexB].m_min, t.aabbs[bodyIndexB].m_max, &centre, &half);
				b4_cuMidphaseQuery(&t.quantizedNodesRoot[bvhInfo.m_nodeOffset], bvhInfo, 0, centre, half, false,
									[&](int triangle, int) {
										out.push_back(b4_cuMakeInt4(bodyIndexA, bodyIndexB, triangle, 0));
									});
			}
		};

		if (numChunks > 1 && mmp_cpu::hardwareThreads() > 1)
			mmp_cpu::parallelFor(numChunks, runChunk, &task);
		else
			for (size_t c = 0; c < numChunks; ++c)
				runChunk(&task, c);

		const int base = *numConcavePairsOut;
		int total = 0;
		for (size_t c = 0; c < numChunks; ++c)
		{
			scratch.offsets[c] = base + total;
			total += (int)scratch.chunks[c].size();
		}
		*numConcavePairsOut = base + total;
		for (size_t c = 0; c < numChunks; ++c)
		{
			const int n = (int)scratch.chunks[c].size();
			if (n <= 0)
				continue;
			const int dst = scratch.offsets[c];
			if (dst >= maxNumConcavePairsCapacity)
				break;
			const int copyN = std::min(n, maxNumConcavePairsCapacity - dst);
			std::memcpy(concavePairsOut + dst, scratch.chunks[c].data(), (size_t)copyN * sizeof(b4_cuInt4));
		}
		return;
	}
	blocks = mmpCpuBlocksFor(blocks, blockSize, gNumPairs, numPairs);  // (cpu/b4_CpuLaunchClamp.h)
	if (blocks <= 0)
		return;
	B4_CPU_THREAD_LIMIT(mmpCpuItems(gNumPairs, numPairs));
#endif
	B4_LAUNCH(bvhTraversalKernelImpl, blocks, blockSize, 0, stream)(
		pairs, rigidBodies, collidables, aabbs, concavePairsOut, numConcavePairsOut, subtreeHeadersRoot,
		quantizedNodesRoot, bvhInfos, numPairs, maxNumConcavePairsCapacity, gNumPairs, midphase, spec);
}

}  // namespace b4_cuda
