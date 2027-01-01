// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*
Bullet 4 — Native CPU Dynamic AABB BVH Tree implementation.
See dynamic_aabb_tree.h for design overview.
*/
#include "bullet4/broadphase/dynamic_aabb_tree.h"

#include "bullet4/common/job_system.h"

#ifdef B4_CPU
#include <cuda_runtime.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#if (defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)) && !defined(B4_CPU_DISABLE_SIMD)
#include <emmintrin.h>
#define B4_DBVH_SSE2 1
#else
#define B4_DBVH_SSE2 0
#endif

namespace
{
constexpr int kStackCap = 512;
constexpr int kCrossSeedsMax = 128;
constexpr int kParallelBuildMinLeaves = 1024;

inline bool isLeaf(const b4_DbvhNode& n) { return (n.flagIndex & b4_DynamicAabbTree::kLeafBit) != 0; }
inline bool isMoved(const b4_DbvhNode& n) { return (n.flagIndex & b4_DynamicAabbTree::kMovedBit) != 0; }
inline int leftChild(const b4_DbvhNode& n) { return int(n.flagIndex & b4_DynamicAabbTree::kIndexMask); }
inline int proxyIdOf(const b4_DbvhNode& n) { return int(n.flagIndex & b4_DynamicAabbTree::kIndexMask); }

inline b4_DbvhNode makeEmptyNode()
{
	const float inf = std::numeric_limits<float>::infinity();
	b4_DbvhNode n;
	n.min[0] = n.min[1] = n.min[2] = inf;
	n.flagIndex = b4_DynamicAabbTree::kEmptyNode;
	n.max[0] = n.max[1] = n.max[2] = -inf;
	n.userData = -1;
	return n;
}

inline bool overlapNodes(const b4_DbvhNode& a, const b4_DbvhNode& b)
{
#if B4_DBVH_SSE2
	const __m128 aMin = _mm_load_ps(a.min);
	const __m128 aMax = _mm_load_ps(a.max);
	const __m128 bMin = _mm_load_ps(b.min);
	const __m128 bMax = _mm_load_ps(b.max);
	const __m128 cmp = _mm_and_ps(_mm_cmple_ps(aMin, bMax), _mm_cmple_ps(bMin, aMax));
	return (_mm_movemask_ps(cmp) & 0x7) == 0x7;
#else
	return !(a.min[0] > b.max[0] || a.max[0] < b.min[0] || a.min[1] > b.max[1] || a.max[1] < b.min[1] ||
			 a.min[2] > b.max[2] || a.max[2] < b.min[2]);
#endif
}

inline void unionInto(b4_DbvhNode& dst, const b4_DbvhNode& a, const b4_DbvhNode& b)
{
#if B4_DBVH_SSE2
	const uint32_t f = dst.flagIndex;
	const int32_t u = dst.userData;
	_mm_store_ps(dst.min, _mm_min_ps(_mm_load_ps(a.min), _mm_load_ps(b.min)));
	_mm_store_ps(dst.max, _mm_max_ps(_mm_load_ps(a.max), _mm_load_ps(b.max)));
	dst.flagIndex = f;
	dst.userData = u;
#else
	dst.min[0] = a.min[0] < b.min[0] ? a.min[0] : b.min[0];
	dst.min[1] = a.min[1] < b.min[1] ? a.min[1] : b.min[1];
	dst.min[2] = a.min[2] < b.min[2] ? a.min[2] : b.min[2];
	dst.max[0] = a.max[0] > b.max[0] ? a.max[0] : b.max[0];
	dst.max[1] = a.max[1] > b.max[1] ? a.max[1] : b.max[1];
	dst.max[2] = a.max[2] > b.max[2] ? a.max[2] : b.max[2];
#endif
}

inline float surfaceArea(const b4_DbvhNode& a)
{
	const float dx = a.max[0] - a.min[0];
	const float dy = a.max[1] - a.min[1];
	const float dz = a.max[2] - a.min[2];
	return 2.0f * (dx * dy + dy * dz + dz * dx);
}

inline float unionSurfaceArea(const b4_DbvhNode& a, const b4_DbvhNode& b)
{
	const float dx = (a.max[0] > b.max[0] ? a.max[0] : b.max[0]) - (a.min[0] < b.min[0] ? a.min[0] : b.min[0]);
	const float dy = (a.max[1] > b.max[1] ? a.max[1] : b.max[1]) - (a.min[1] < b.min[1] ? a.min[1] : b.min[1]);
	const float dz = (a.max[2] > b.max[2] ? a.max[2] : b.max[2]) - (a.min[2] < b.min[2] ? a.min[2] : b.min[2]);
	return 2.0f * (dx * dy + dy * dz + dz * dx);
}

inline int workerCount()
{
#ifdef B4_CPU
	return mmp_cpu::hardwareThreads();
#else
	if (b4_JobSystem* js = b4_GetJobSystem()) return js->getWorkerCount();
	return 1;
#endif
}

inline void runParallel(size_t count, void (*task)(void*, size_t), void* ctx)
{
	if (count <= 1 || workerCount() <= 1)
	{
		for (size_t i = 0; i < count; ++i) task(ctx, i);
		return;
	}
#ifdef B4_CPU
	mmp_cpu::parallelFor(count, task, ctx);
#else
	if (b4_JobSystem* js = b4_GetJobSystem())
	{
		struct Adapter
		{
			void (*fn)(void*, size_t);
			void* ctx;
		} ad{task, ctx};
		js->parallelFor(
			int(count), 1,
			[](int s, int e, int, void* raw) {
				const Adapter* a = static_cast<const Adapter*>(raw);
				for (int i = s; i < e; ++i) a->fn(a->ctx, size_t(i));
			},
			&ad);
		return;
	}
	for (size_t i = 0; i < count; ++i) task(ctx, i);
#endif
}

// --- Centroid mean split along longest spread axis (fast, deterministic, zero extra buffers) ---

int partitionMean(int32_t* indices, const float* centroids, int count)
{
	if (count <= 2) return count / 2;

	float cMin[3] = {1e30f, 1e30f, 1e30f};
	float cMax[3] = {-1e30f, -1e30f, -1e30f};
	double sum[3] = {0.0, 0.0, 0.0};
	for (int i = 0; i < count; ++i)
	{
		const float* c = centroids + size_t(indices[i]) * 3;
		for (int a = 0; a < 3; ++a)
		{
			if (c[a] < cMin[a]) cMin[a] = c[a];
			if (c[a] > cMax[a]) cMax[a] = c[a];
			sum[a] += double(c[a]);
		}
	}

	int axis = 0;
	float bestSpan = cMax[0] - cMin[0];
	if (cMax[1] - cMin[1] > bestSpan)
	{
		axis = 1;
		bestSpan = cMax[1] - cMin[1];
	}
	if (cMax[2] - cMin[2] > bestSpan)
	{
		axis = 2;
		bestSpan = cMax[2] - cMin[2];
	}
	if (bestSpan <= 0.0f) return count / 2;

	const float pivot = float(sum[axis] / double(count));
	int lo = 0, hi = count - 1;
	while (lo <= hi)
	{
		while (lo <= hi && centroids[size_t(indices[lo]) * 3 + axis] < pivot) ++lo;
		while (lo <= hi && centroids[size_t(indices[hi]) * 3 + axis] >= pivot) --hi;
		if (lo < hi)
		{
			const int32_t tmp = indices[lo];
			indices[lo] = indices[hi];
			indices[hi] = tmp;
			++lo;
			--hi;
		}
	}
	if (lo == 0 || lo == count) return count / 2;
	return lo;
}

// Compute total descendant nodes owned by a slice of build items:
// 2 * (itemCount - 1) newly created internal/leaf child pairs + any intact subtree descendants.
int sliceDescendantNodes(const int32_t* indices, const b4_DbvhNode* items, int count)
{
	int desc = 2 * (count - 1);
	for (int i = 0; i < count; ++i)
	{
		const b4_DbvhNode& it = items[indices[i]];
		if (!isLeaf(it)) desc += it.userData;
	}
	return desc;
}

struct RebuildShared
{
	const b4_DbvhNode* oldNodes;
	const int32_t* oldParents;
	const b4_DbvhNode* items;
	const float* centroids;
	int32_t* indices;
	b4_DbvhNode* dstNodes;
	int32_t* dstParents;
	b4_DbvhProxy* proxies;
};

// Emit a single build item (either a leaf or an intact unmoved subtree) into `dstSlot`.
// If it is an intact subtree, copies its `desc` contiguous descendants to `dstChildBase` and
// shifts internal links/parents by `delta = dstChildBase - oldLeft`.
void emitBuildItem(const RebuildShared& s, const b4_DbvhNode& item, int dstSlot, int dstParent, int dstChildBase)
{
	s.dstParents[dstSlot] = dstParent;
	if (isLeaf(item))
	{
		b4_DbvhNode leaf = item;
		leaf.flagIndex &= ~b4_DynamicAabbTree::kMovedBit;
		s.dstNodes[dstSlot] = leaf;
		s.proxies[proxyIdOf(leaf)].node = dstSlot;
		return;
	}

	const int oldLeft = leftChild(item);
	const int desc = item.userData;
	const int delta = dstChildBase - oldLeft;

	b4_DbvhNode root = item;
	root.flagIndex = uint32_t(dstChildBase);
	root.userData = desc;
	s.dstNodes[dstSlot] = root;

	for (int k = 0; k < desc; ++k)
	{
		const int src = oldLeft + k;
		const int dst = dstChildBase + k;
		b4_DbvhNode n = s.oldNodes[src];
		n.flagIndex &= ~b4_DynamicAabbTree::kMovedBit;
		if (isLeaf(n))
		{
			s.proxies[proxyIdOf(n)].node = dst;
		}
		else
		{
			n.flagIndex = uint32_t(leftChild(n) + delta);
		}
		s.dstNodes[dst] = n;
		s.dstParents[dst] = (k < 2) ? dstSlot : (s.oldParents[src] + delta);
	}
}

// Build a DFS-ordered subtree for `indices[start .. start + count)` rooted at `dstSlot`
// with descendants written sequentially starting at `cursor` (exact pre-allocated range).
void buildSubtreeDfs(const RebuildShared& s, int dstSlot, int dstParent, int start, int count, int& cursor)
{
	if (count == 1)
	{
		const b4_DbvhNode& it = s.items[s.indices[start]];
		int childBase = 0;
		if (!isLeaf(it))
		{
			childBase = cursor;
			cursor += it.userData;
		}
		emitBuildItem(s, it, dstSlot, dstParent, childBase);
		return;
	}

	const int pair = cursor;
	cursor += 2;
	const int split = partitionMean(s.indices + start, s.centroids, count);
	const int startCursor = cursor;
	buildSubtreeDfs(s, pair, dstSlot, start, split, cursor);
	buildSubtreeDfs(s, pair + 1, dstSlot, start + split, count - split, cursor);

	b4_DbvhNode& node = s.dstNodes[dstSlot];
	node.flagIndex = uint32_t(pair);
	node.userData = 2 + (cursor - startCursor);
	unionInto(node, s.dstNodes[pair], s.dstNodes[pair + 1]);
	s.dstParents[dstSlot] = dstParent;
}

struct ParallelBuildTask
{
	int dstSlot;
	int dstParent;
	int start;
	int count;
	int childCursor;
};

struct TopNodeRecord
{
	int dstSlot;
	int pair;
	int descNodes;
};

// Recursively split top levels on the main thread until reaching `maxTasks` or small slices,
// pre-computing each leaf task's exact DFS cursor offset so workers write lock-free in place.
void splitTopLevels(const RebuildShared& s, int dstSlot, int dstParent, int start, int count, int depthLeft,
					int& cursor, b4_Array<ParallelBuildTask>& tasks, b4_Array<TopNodeRecord>& topNodes)
{
	if (depthLeft <= 0 || count < kParallelBuildMinLeaves)
	{
		const int desc = sliceDescendantNodes(s.indices + start, s.items, count);
		const int childStart = cursor;
		cursor += desc;
		tasks.push_back(ParallelBuildTask{dstSlot, dstParent, start, count, childStart});
		return;
	}

	const int pair = cursor;
	cursor += 2;
	const int split = partitionMean(s.indices + start, s.centroids, count);
	const int beforeChildren = cursor;

	splitTopLevels(s, pair, dstSlot, start, split, depthLeft - 1, cursor, tasks, topNodes);
	splitTopLevels(s, pair + 1, dstSlot, start + split, count - split, depthLeft - 1, cursor, tasks, topNodes);

	s.dstParents[dstSlot] = dstParent;
	topNodes.push_back(TopNodeRecord{dstSlot, pair, 2 + (cursor - beforeChildren)});
}

// --- Cross-subtree traversal (linear-time O(N) self-collision & cross-tree collision) ---

struct IndexPair
{
	int a, b;
};

struct NodePair
{
	b4_DbvhNode a, b;
};

inline bool testPair(const b4_DbvhNode& a, const b4_DbvhNode& b, bool movedOnly)
{
	if (movedOnly && ((a.flagIndex | b.flagIndex) & b4_DynamicAabbTree::kMovedBit) == 0) return false;
	return overlapNodes(a, b);
}

template <class Filter>
inline void emitPair(int idA, int idB, const Filter& filter, b4_Array<b4_cuInt4>& out)
{
	if (!filter.allows(idA, idB)) return;
	if (idA > idB)
	{
		const int tmp = idA;
		idA = idB;
		idB = tmp;
	}
	out.push_back(b4_cuInt4{idA, idB, -1, -1});
}

template <class Filter>
void collideLeafSubtree(const b4_DbvhNode& leaf, const b4_DbvhNode* nodes, int pair, bool movedOnly,
						const Filter& filter, b4_Array<b4_cuInt4>& out)
{
	const uint32_t leafMoved = leaf.flagIndex & b4_DynamicAabbTree::kMovedBit;
	const int idA = leaf.userData;
	int stack[kStackCap];
	int sp = 0;
	stack[sp++] = pair;

	while (sp > 0)
	{
		const int p = stack[--sp];
		for (int i = 0; i < 2; ++i)
		{
			const b4_DbvhNode& n = nodes[p + i];
			if (movedOnly && ((n.flagIndex | leafMoved) & b4_DynamicAabbTree::kMovedBit) == 0) continue;
			if (!overlapNodes(leaf, n)) continue;
			if (isLeaf(n))
			{
				emitPair(idA, n.userData, filter, out);
			}
			else if (sp < kStackCap)
			{
				stack[sp++] = leftChild(n);
			}
		}
	}
}

template <class Filter>
inline void visitPair(const b4_DbvhNode* nodesA, const b4_DbvhNode* nodesB, const b4_DbvhNode& a, const b4_DbvhNode& b,
					  IndexPair* stack, int& sp, bool movedOnly, const Filter& filter, b4_Array<b4_cuInt4>& out)
{
	if (!testPair(a, b, movedOnly)) return;
	const bool la = isLeaf(a), lb = isLeaf(b);
	if (la && lb)
	{
		emitPair(a.userData, b.userData, filter, out);
	}
	else if (la)
	{
		collideLeafSubtree(a, nodesB, leftChild(b), movedOnly, filter, out);
	}
	else if (lb)
	{
		collideLeafSubtree(b, nodesA, leftChild(a), movedOnly, filter, out);
	}
	else if (sp < kStackCap)
	{
		stack[sp++] = IndexPair{leftChild(a), leftChild(b)};
	}
}

template <class Filter>
void collideCrossSubtrees(const b4_DbvhNode* nodesA, const b4_DbvhNode* nodesB, const b4_DbvhNode& subA,
						  const b4_DbvhNode& subB, bool movedOnly, const Filter& filter, b4_Array<b4_cuInt4>& out)
{
	IndexPair stack[kStackCap];
	int sp = 0;
	visitPair(nodesA, nodesB, subA, subB, stack, sp, movedOnly, filter, out);
	while (sp > 0)
	{
		const IndexPair p = stack[--sp];
		for (int i = 0; i < 2; ++i)
		{
			const b4_DbvhNode& na = nodesA[p.a + i];
			visitPair(nodesA, nodesB, na, nodesB[p.b], stack, sp, movedOnly, filter, out);
			visitPair(nodesA, nodesB, na, nodesB[p.b + 1], stack, sp, movedOnly, filter, out);
		}
	}
}

struct AllowAll
{
	inline bool allows(int, int) const { return true; }
};

int gatherCrossSeeds(const b4_DbvhNode* nodesA, const b4_DbvhNode* nodesB, NodePair* seeds, bool movedOnly)
{
	NodePair queue[2 * kCrossSeedsMax];
	const int mask = 2 * kCrossSeedsMax - 1;
	int head = 0, tail = 0, count = 0;
	const b4_DbvhNode& rA = nodesA[b4_DynamicAabbTree::kRootNode];
	const b4_DbvhNode& rB = nodesB[b4_DynamicAabbTree::kRootNode];
	if (testPair(rA, rB, movedOnly)) queue[tail++ & mask] = NodePair{rA, rB};

	while (head < tail && count + (tail - head) + 3 < kCrossSeedsMax)
	{
		const NodePair p = queue[head++ & mask];
		const bool leafA = isLeaf(p.a);
		const bool leafB = isLeaf(p.b);
		if (leafA && leafB)
		{
			seeds[count++] = p;
			continue;
		}
		if (leafB)
		{
			// Common case: single static ground leaf vs entire dynamic tree -> split dynamic tree for parallelism!
			const int ca = leftChild(p.a);
			for (int i = 0; i < 2; ++i)
				if (testPair(nodesA[ca + i], p.b, movedOnly)) queue[tail++ & mask] = NodePair{nodesA[ca + i], p.b};
			continue;
		}
		if (leafA)
		{
			const int cb = leftChild(p.b);
			for (int j = 0; j < 2; ++j)
				if (testPair(p.a, nodesB[cb + j], movedOnly)) queue[tail++ & mask] = NodePair{p.a, nodesB[cb + j]};
			continue;
		}
		const int ca = leftChild(p.a), cb = leftChild(p.b);
		for (int i = 0; i < 2; ++i)
			for (int j = 0; j < 2; ++j)
				if (testPair(nodesA[ca + i], nodesB[cb + j], movedOnly))
					queue[tail++ & mask] = NodePair{nodesA[ca + i], nodesB[cb + j]};
	}
	while (head < tail) seeds[count++] = queue[head++ & mask];
	return count;
}

int flattenChunks(const b4_Array<b4_Array<b4_cuInt4>>& chunks, size_t numChunks, b4_cuInt4* outPairs, int maxPairs)
{
	int cursor = 0;
	for (size_t c = 0; c < numChunks; ++c)
	{
		const int n = int(chunks[c].size());
		if (n > 0 && cursor < maxPairs)
		{
			const int copyN = (n < maxPairs - cursor) ? n : (maxPairs - cursor);
			std::memcpy(outPairs + cursor, chunks[c].data(), size_t(copyN) * sizeof(b4_cuInt4));
		}
		cursor += n;
	}
	return cursor;
}
}  // namespace

b4_DynamicAabbTree::b4_DynamicAabbTree(int initialCapacity) { reset(initialCapacity); }

void b4_DynamicAabbTree::reset(int initialCapacity)
{
	const int cap = initialCapacity > 16 ? initialCapacity : 16;
	m_nodes.resizeNoInit(size_t(2 * cap));
	m_parents.resizeNoInit(size_t(2 * cap));
	m_nodes[kRootNode] = makeEmptyNode();
	m_nodes[kRootNode + 1] = makeEmptyNode();
	m_parents[kRootNode] = -1;
	m_parents[kRootNode + 1] = -1;
	m_nodeEnd = 2;
	m_pairFreeList = -1;
	m_dfsOrdered = true;
	m_anyLeafMoved = false;

	m_proxies.resizeNoInit(size_t(cap));
	for (int i = 0; i < cap; ++i)
	{
		m_proxies[size_t(i)].node = -1;
		m_proxies[size_t(i)].userData = -1;
		m_proxies[size_t(i)].next = (i + 1 < cap) ? (i + 1) : -1;
	}
	m_proxyFreeList = 0;
	m_proxyCount = 0;
	m_builtInternalArea = 0.0;
	m_curInternalArea = 0.0;
}

int b4_DynamicAabbTree::allocateSiblingPair()
{
	if (m_pairFreeList != -1)
	{
		const int pair = m_pairFreeList;
		m_pairFreeList = m_parents[size_t(pair)];
		return pair;
	}
	if (m_nodeEnd + 2 > int(m_nodes.size()))
	{
		size_t newCap = m_nodes.size() + (m_nodes.size() >> 1);
		newCap += newCap & 1u;
		if (newCap < size_t(m_nodeEnd + 2)) newCap = size_t(m_nodeEnd + 2);
		m_nodes.resizeNoInit(newCap);
		m_parents.resizeNoInit(newCap);
	}
	const int pair = m_nodeEnd;
	m_nodeEnd += 2;
	return pair;
}

void b4_DynamicAabbTree::freeSiblingPair(int pair)
{
	m_nodes[size_t(pair)] = makeEmptyNode();
	m_nodes[size_t(pair + 1)] = makeEmptyNode();
	m_parents[size_t(pair)] = m_pairFreeList;
	m_parents[size_t(pair + 1)] = -1;
	m_pairFreeList = pair;
}

int b4_DynamicAabbTree::allocateProxy()
{
	if (m_proxyFreeList == -1)
	{
		const int oldCap = int(m_proxies.size());
		const int newCap = oldCap + (oldCap > 1 ? oldCap / 2 : 16);
		m_proxies.resizeNoInit(size_t(newCap));
		for (int i = oldCap; i < newCap; ++i)
		{
			m_proxies[size_t(i)].node = -1;
			m_proxies[size_t(i)].userData = -1;
			m_proxies[size_t(i)].next = (i + 1 < newCap) ? (i + 1) : -1;
		}
		m_proxyFreeList = oldCap;
	}
	const int pid = m_proxyFreeList;
	m_proxyFreeList = m_proxies[size_t(pid)].next;
	m_proxies[size_t(pid)].next = -1;
	++m_proxyCount;
	return pid;
}

int b4_DynamicAabbTree::createProxy(const float aabbMin[3], const float aabbMax[3], int userData)
{
	const int pid = allocateProxy();
	b4_DbvhNode leaf;
	leaf.min[0] = aabbMin[0];
	leaf.min[1] = aabbMin[1];
	leaf.min[2] = aabbMin[2];
	leaf.flagIndex = kLeafBit | kMovedBit | uint32_t(pid);
	leaf.max[0] = aabbMax[0];
	leaf.max[1] = aabbMax[1];
	leaf.max[2] = aabbMax[2];
	leaf.userData = userData;

	m_proxies[size_t(pid)].userData = userData;
	m_anyLeafMoved = true;

	if (m_proxyCount == 1)
	{
		m_nodes[kRootNode] = leaf;
		m_parents[kRootNode] = -1;
		m_proxies[size_t(pid)].node = kRootNode;
		m_dfsOrdered = true;
		return pid;
	}

	// Greedy SAH descent from root to pick sibling (fast O(log N); rebuild() optimizes globally).
	int cur = kRootNode;
	while (!isLeaf(m_nodes[size_t(cur)]))
	{
		const int c = leftChild(m_nodes[size_t(cur)]);
		const b4_DbvhNode& n0 = m_nodes[size_t(c)];
		const b4_DbvhNode& n1 = m_nodes[size_t(c + 1)];
		const float cost0 = unionSurfaceArea(n0, leaf) - surfaceArea(n0);
		const float cost1 = unionSurfaceArea(n1, leaf) - surfaceArea(n1);
		cur = (cost0 <= cost1) ? c : (c + 1);
	}

	const int pair = allocateSiblingPair();
	m_nodes[size_t(pair)] = m_nodes[size_t(cur)];
	m_nodes[size_t(pair + 1)] = leaf;
	m_parents[size_t(pair)] = cur;
	m_parents[size_t(pair + 1)] = cur;

	// Update moved sibling's proxy pointer (cur was a leaf).
	m_proxies[size_t(proxyIdOf(m_nodes[size_t(pair)]))].node = pair;
	m_proxies[size_t(pid)].node = pair + 1;

	b4_DbvhNode& parentNode = m_nodes[size_t(cur)];
	parentNode.flagIndex = kMovedBit | uint32_t(pair);
	parentNode.userData = 2;
	unionInto(parentNode, m_nodes[size_t(pair)], m_nodes[size_t(pair + 1)]);

	// Propagate bounds and MOVED bit up to root.
	int p = m_parents[size_t(cur)];
	while (p != -1)
	{
		b4_DbvhNode& pn = m_nodes[size_t(p)];
		const int c = leftChild(pn);
		pn.flagIndex |= kMovedBit;
		unionInto(pn, m_nodes[size_t(c)], m_nodes[size_t(c + 1)]);
		p = m_parents[size_t(p)];
	}
	m_dfsOrdered = false;
	return pid;
}

void b4_DynamicAabbTree::destroyProxy(int proxyId)
{
	const int node = m_proxies[size_t(proxyId)].node;
	m_proxies[size_t(proxyId)].node = -1;
	m_proxies[size_t(proxyId)].userData = -1;
	m_proxies[size_t(proxyId)].next = m_proxyFreeList;
	m_proxyFreeList = proxyId;
	--m_proxyCount;

	if (node == kRootNode)
	{
		m_nodes[kRootNode] = makeEmptyNode();
		m_parents[kRootNode] = -1;
		m_nodeEnd = 2;
		m_pairFreeList = -1;
		m_dfsOrdered = true;
		m_anyLeafMoved = false;
		return;
	}

	const int pair = node & ~1;
	const int sibling = node ^ 1;
	const int parent = m_parents[size_t(node)];

	// Promote sibling into parent slot.
	m_nodes[size_t(parent)] = m_nodes[size_t(sibling)];
	if (isLeaf(m_nodes[size_t(parent)]))
	{
		m_proxies[size_t(proxyIdOf(m_nodes[size_t(parent)]))].node = parent;
	}
	else
	{
		const int c = leftChild(m_nodes[size_t(parent)]);
		m_parents[size_t(c)] = parent;
		m_parents[size_t(c + 1)] = parent;
	}
	freeSiblingPair(pair);

	int p = m_parents[size_t(parent)];
	while (p != -1)
	{
		b4_DbvhNode& pn = m_nodes[size_t(p)];
		const int c = leftChild(pn);
		pn.flagIndex |= kMovedBit;
		unionInto(pn, m_nodes[size_t(c)], m_nodes[size_t(c + 1)]);
		p = m_parents[size_t(p)];
	}
	m_anyLeafMoved = true;
	m_dfsOrdered = false;
}

bool b4_DynamicAabbTree::updateProxy(int proxyId, const float aabbMin[3], const float aabbMax[3])
{
	int idx = m_proxies[size_t(proxyId)].node;
	b4_DbvhNode& leaf = m_nodes[size_t(idx)];
	if (leaf.min[0] == aabbMin[0] && leaf.min[1] == aabbMin[1] && leaf.min[2] == aabbMin[2] &&
		leaf.max[0] == aabbMax[0] && leaf.max[1] == aabbMax[1] && leaf.max[2] == aabbMax[2])
		return false;

	leaf.min[0] = aabbMin[0];
	leaf.min[1] = aabbMin[1];
	leaf.min[2] = aabbMin[2];
	leaf.max[0] = aabbMax[0];
	leaf.max[1] = aabbMax[1];
	leaf.max[2] = aabbMax[2];
	leaf.flagIndex |= kMovedBit;
	m_anyLeafMoved = true;

	idx = m_parents[size_t(idx)];
	while (idx != -1 && (m_nodes[size_t(idx)].flagIndex & kMovedBit) == 0)
	{
		m_nodes[size_t(idx)].flagIndex |= kMovedBit;
		idx = m_parents[size_t(idx)];
	}
	return true;
}

int b4_DynamicAabbTree::updateFromAabbs(const b4_SapAabbCUDA* allAabbs, const int* aabbIndices, const int* proxyIds,
										int count)
{
	if (count <= 0) return 0;

	// Parallel lock-free leaf update: only writes leaf AABB + kMovedBit (refit() propagates
	// kMovedBit up ancestors in one linear backwards pass with zero atomic contention!).
	static constexpr int kChunk = 1024;
	const size_t numChunks = size_t((count + kChunk - 1) / kChunk);
	b4_Array<int> chunkChanged(numChunks, 0);
	struct Ctx
	{
		const b4_SapAabbCUDA* allAabbs;
		const int* aabbIndices;
		const int* proxyIds;
		const b4_DbvhProxy* proxies;
		b4_DbvhNode* nodes;
		int count;
		int* chunkChanged;
	} ctx{allAabbs, aabbIndices, proxyIds, m_proxies.data(), m_nodes.data(), count, chunkChanged.data()};

	auto task = [](void* raw, size_t c) {
		const Ctx& t = *static_cast<const Ctx*>(raw);
		const int first = int(c) * kChunk;
		const int last = (first + kChunk < t.count) ? (first + kChunk) : t.count;
		int changed = 0;
		for (int i = first; i < last; ++i)
		{
			const b4_SapAabbCUDA& src = t.allAabbs[t.aabbIndices[i]];
			b4_DbvhNode& dst = t.nodes[t.proxies[t.proxyIds[i]].node];
			if (dst.min[0] != src.m_min[0] || dst.min[1] != src.m_min[1] || dst.min[2] != src.m_min[2] ||
				dst.max[0] != src.m_max[0] || dst.max[1] != src.m_max[1] || dst.max[2] != src.m_max[2])
			{
				dst.min[0] = src.m_min[0];
				dst.min[1] = src.m_min[1];
				dst.min[2] = src.m_min[2];
				dst.max[0] = src.m_max[0];
				dst.max[1] = src.m_max[1];
				dst.max[2] = src.m_max[2];
				dst.flagIndex |= kMovedBit;
				++changed;
			}
		}
		t.chunkChanged[c] = changed;
	};

	if (count >= 4096 && workerCount() > 1)
		runParallel(numChunks, task, &ctx);
	else
		for (size_t c = 0; c < numChunks; ++c) task(&ctx, c);

	int totalChanged = 0;
	for (size_t c = 0; c < numChunks; ++c) totalChanged += chunkChanged[c];
	if (totalChanged > 0) m_anyLeafMoved = true;
	return totalChanged;
}

void b4_DynamicAabbTree::refitUnorderedRecursive(int nodeIdx)
{
	b4_DbvhNode& n = m_nodes[size_t(nodeIdx)];
	if (isLeaf(n)) return;
	const int c = leftChild(n);
	refitUnorderedRecursive(c);
	refitUnorderedRecursive(c + 1);
	if (((m_nodes[size_t(c)].flagIndex | m_nodes[size_t(c + 1)].flagIndex) & kMovedBit) != 0)
	{
		n.flagIndex |= kMovedBit;
		unionInto(n, m_nodes[size_t(c)], m_nodes[size_t(c + 1)]);
	}
}

void b4_DynamicAabbTree::refit()
{
	if (m_proxyCount <= 1 || !hasMoved()) return;

	if (m_dfsOrdered)
	{
		// Single cache-friendly backwards pass over DFS-ordered sibling pairs.
		// Children always have strictly larger indices than their parent.
		b4_DbvhNode* nodes = m_nodes.data();
		const int32_t* parents = m_parents.data();
		double deltaArea = 0.0;
		for (int pair = m_nodeEnd - 2; pair >= 2; pair -= 2)
		{
			const b4_DbvhNode& c0 = nodes[pair];
			const b4_DbvhNode& c1 = nodes[pair + 1];
			if (((c0.flagIndex | c1.flagIndex) & kMovedBit) != 0)
			{
				b4_DbvhNode& p = nodes[parents[pair]];
				const double prevArea = double(surfaceArea(p));
				p.flagIndex |= kMovedBit;
				unionInto(p, c0, c1);
				deltaArea += double(surfaceArea(p)) - prevArea;
			}
		}
		m_curInternalArea += deltaArea;
	}
	else
	{
		refitUnorderedRecursive(kRootNode);
	}
}

bool b4_DynamicAabbTree::needsRebuild(float areaRatioThreshold) const
{
	if (m_proxyCount < 3 || !m_anyLeafMoved) return false;
	if (!m_dfsOrdered) return true;
	if (m_builtInternalArea <= 0.0) return true;
	return m_curInternalArea > m_builtInternalArea * double(areaRatioThreshold) ||
		   m_curInternalArea < m_builtInternalArea * 0.75;
}

void b4_DynamicAabbTree::clearMoved()
{
	if (m_proxyCount == 0)
	{
		m_anyLeafMoved = false;
		return;
	}
	if (m_dfsOrdered)
	{
		for (int i = 0; i < m_nodeEnd; ++i) m_nodes[size_t(i)].flagIndex &= ~kMovedBit;
	}
	else
	{
		int stack[kStackCap];
		int sp = 0;
		stack[sp++] = kRootNode;
		while (sp > 0)
		{
			b4_DbvhNode& n = m_nodes[size_t(stack[--sp])];
			n.flagIndex &= ~kMovedBit;
			if (!isLeaf(n) && sp + 2 <= kStackCap)
			{
				const int c = leftChild(n);
				stack[sp++] = c;
				stack[sp++] = c + 1;
			}
		}
	}
	m_anyLeafMoved = false;
}

int b4_DynamicAabbTree::rebuild(bool fullBuild)
{
	if (m_proxyCount == 0) return 0;
	if (!fullBuild && m_dfsOrdered && !hasMoved()) return 0;

	// If tree is unordered, rebuild from all real leaves so DFS order & descendantCounts are exact.
	if (!m_dfsOrdered) fullBuild = true;
	if (m_proxyCount == 1)
	{
		m_nodes[kRootNode].flagIndex &= ~kMovedBit;
		m_nodes[kRootNode + 1] = makeEmptyNode();
		m_parents[kRootNode] = -1;
		m_parents[kRootNode + 1] = -1;
		m_nodeEnd = 2;
		m_pairFreeList = -1;
		m_dfsOrdered = true;
		m_anyLeafMoved = false;
		return 1;
	}

	const size_t neededNodes = size_t(2 * m_proxyCount);
	if (m_swapNodes.size() < neededNodes) m_swapNodes.resizeNoInit(neededNodes);
	if (m_swapParents.size() < neededNodes) m_swapParents.resizeNoInit(neededNodes);
	if (m_buildItems.size() < size_t(m_proxyCount))
	{
		m_buildItems.resizeNoInit(size_t(m_proxyCount));
		m_buildIndices.resizeNoInit(size_t(m_proxyCount));
		m_buildCentroids.resizeNoInit(size_t(m_proxyCount) * 3);
	}

	// Gather build items: descend into moved (or all, if fullBuild) internal nodes;
	// keep unmoved subtrees intact as single items carrying their contiguous DFS slice!
	int itemCount = 0;
	b4_DbvhNode* items = m_buildItems.data();
	int32_t* indices = m_buildIndices.data();
	float* centroids = m_buildCentroids.data();

	int stack[kStackCap];
	int sp = 0;
	const b4_DbvhNode& root = m_nodes[kRootNode];
	if (!isLeaf(root) && (fullBuild || isMoved(root)))
	{
		stack[sp++] = leftChild(root);
	}
	else
	{
		items[0] = root;
		indices[0] = 0;
		centroids[0] = 0.5f * (root.min[0] + root.max[0]);
		centroids[1] = 0.5f * (root.min[1] + root.max[1]);
		centroids[2] = 0.5f * (root.min[2] + root.max[2]);
		itemCount = 1;
	}

	while (sp > 0)
	{
		const int pair = stack[--sp];
		for (int i = 0; i < 2; ++i)
		{
			const b4_DbvhNode& n = m_nodes[size_t(pair + i)];
			if (!isLeaf(n) && (fullBuild || isMoved(n)) && sp < kStackCap)
			{
				stack[sp++] = leftChild(n);
				continue;
			}
			const int k = itemCount++;
			items[k] = n;
			indices[k] = k;
			centroids[size_t(k) * 3 + 0] = 0.5f * (n.min[0] + n.max[0]);
			centroids[size_t(k) * 3 + 1] = 0.5f * (n.min[1] + n.max[1]);
			centroids[size_t(k) * 3 + 2] = 0.5f * (n.min[2] + n.max[2]);
		}
	}

	m_swapNodes[kRootNode + 1] = makeEmptyNode();
	m_swapParents[kRootNode + 1] = -1;

	RebuildShared shared{m_nodes.data(), m_parents.data(),   items, centroids,
						 indices,        m_swapNodes.data(), m_swapParents.data(), m_proxies.data()};

	int cursor = 2;
	const int workers = workerCount();
	if (itemCount >= 2 * kParallelBuildMinLeaves && workers > 1)
	{
		// Deterministic parallel top-down rebuild: split top `depth` levels (16-64 tasks),
		// pre-computing exact DFS array ranges so workers write lock-free in place!
		int depth = 4;
		while ((1 << depth) < 2 * workers && depth < 6) ++depth;
		b4_Array<ParallelBuildTask> tasks;
		b4_Array<TopNodeRecord> topNodes;
		tasks.reserve(size_t(1 << depth));
		topNodes.reserve(size_t(1 << depth));
		splitTopLevels(shared, kRootNode, -1, 0, itemCount, depth, cursor, tasks, topNodes);

		struct BuildCtx
		{
			RebuildShared shared;
			const ParallelBuildTask* tasks;
		} bctx{shared, tasks.data()};

		runParallel(
			tasks.size(),
			[](void* raw, size_t idx) {
				const BuildCtx& bc = *static_cast<const BuildCtx*>(raw);
				const ParallelBuildTask& t = bc.tasks[idx];
				int localCursor = t.childCursor;
				buildSubtreeDfs(bc.shared, t.dstSlot, t.dstParent, t.start, t.count, localCursor);
			},
			&bctx);

		// Post-order topNodes already has children before parents: union bottom-up!
		for (size_t i = 0; i < topNodes.size(); ++i)
		{
			const TopNodeRecord& r = topNodes[i];
			b4_DbvhNode& node = m_swapNodes[size_t(r.dstSlot)];
			node.flagIndex = uint32_t(r.pair);
			node.userData = r.descNodes;
			unionInto(node, m_swapNodes[size_t(r.pair)], m_swapNodes[size_t(r.pair + 1)]);
		}
	}
	else
	{
		buildSubtreeDfs(shared, kRootNode, -1, 0, itemCount, cursor);
	}

	// Swap new DFS-ordered arrays in place.
	b4_Array<b4_DbvhNode> tmpNodes = static_cast<b4_Array<b4_DbvhNode>&&>(m_nodes);
	m_nodes = static_cast<b4_Array<b4_DbvhNode>&&>(m_swapNodes);
	m_swapNodes = static_cast<b4_Array<b4_DbvhNode>&&>(tmpNodes);

	b4_Array<int32_t> tmpParents = static_cast<b4_Array<int32_t>&&>(m_parents);
	m_parents = static_cast<b4_Array<int32_t>&&>(m_swapParents);
	m_swapParents = static_cast<b4_Array<int32_t>&&>(tmpParents);

	m_nodeEnd = cursor;
	m_pairFreeList = -1;
	m_dfsOrdered = true;
	m_anyLeafMoved = false;

	// Record baseline internal surface area for deterministic SAH-degradation rebuild gating.
	double totalArea = 0.0;
	const b4_DbvhNode* built = m_nodes.data();
	for (int i = 0; i < m_nodeEnd; ++i)
		if (!isLeaf(built[i])) totalArea += double(surfaceArea(built[i]));
	m_builtInternalArea = totalArea;
	m_curInternalArea = totalArea;
	return itemCount;
}

int b4_DynamicAabbTree::findSelfPairs(b4_cuInt4* outPairs, int maxPairs, bool movedOnly,
									  b4_cuda::SapPairFilter filter) const
{
	if (m_proxyCount < 2) return 0;
	if (movedOnly && !hasMoved()) return 0;

	// Gather sibling pairs whose left & right subtrees must be collided against each other.
	m_siblings.clear();
	m_siblings.reserve(size_t(m_nodeEnd / 2));
	const b4_DbvhNode* nodes = m_nodes.data();
	if (m_dfsOrdered)
	{
		for (int p = 2; p < m_nodeEnd; p += 2)
		{
			if (!movedOnly || ((nodes[p].flagIndex | nodes[p + 1].flagIndex) & kMovedBit) != 0) m_siblings.push_back(p);
		}
	}
	else
	{
		int stack[kStackCap];
		int sp = 0;
		if (!isLeaf(nodes[kRootNode])) stack[sp++] = leftChild(nodes[kRootNode]);
		while (sp > 0)
		{
			const int p = stack[--sp];
			if (!movedOnly || ((nodes[p].flagIndex | nodes[p + 1].flagIndex) & kMovedBit) != 0) m_siblings.push_back(p);
			for (int i = 0; i < 2; ++i)
				if (!isLeaf(nodes[p + i]) && sp < kStackCap) stack[sp++] = leftChild(nodes[p + i]);
		}
	}

	const int numSibs = int(m_siblings.size());
	if (numSibs == 0) return 0;

	static constexpr int kChunk = 64;
	const size_t numChunks = size_t((numSibs + kChunk - 1) / kChunk);
	if (m_chunkPairs.size() < numChunks) m_chunkPairs.resize(numChunks);

	struct SelfCtx
	{
		const b4_DbvhNode* nodes;
		const int32_t* siblings;
		int numSibs;
		bool movedOnly;
		b4_cuda::SapPairFilter filter;
		b4_Array<b4_cuInt4>* chunks;
	} ctx{nodes, m_siblings.data(), numSibs, movedOnly, filter, m_chunkPairs.data()};

	auto runChunk = [](void* raw, size_t c) {
		const SelfCtx& t = *static_cast<const SelfCtx*>(raw);
		b4_Array<b4_cuInt4>& out = t.chunks[c];
		out.clear();
		const int first = int(c) * kChunk;
		const int last = (first + kChunk < t.numSibs) ? (first + kChunk) : t.numSibs;
		if (t.filter.active())
		{
			for (int i = first; i < last; ++i)
			{
				const int p = t.siblings[i];
				collideCrossSubtrees(t.nodes, t.nodes, t.nodes[p], t.nodes[p + 1], t.movedOnly, t.filter, out);
			}
		}
		else
		{
			AllowAll allow;
			for (int i = first; i < last; ++i)
			{
				const int p = t.siblings[i];
				collideCrossSubtrees(t.nodes, t.nodes, t.nodes[p], t.nodes[p + 1], t.movedOnly, allow, out);
			}
		}
	};

	if (numSibs >= 256 && workerCount() > 1)
		runParallel(numChunks, runChunk, &ctx);
	else
		for (size_t c = 0; c < numChunks; ++c) runChunk(&ctx, c);

	return flattenChunks(m_chunkPairs, numChunks, outPairs, maxPairs);
}

int b4_DynamicAabbTree::findCrossPairs(const b4_DynamicAabbTree& treeA, const b4_DynamicAabbTree& treeB,
									   b4_cuInt4* outPairs, int maxPairs, bool movedOnly,
									   b4_cuda::SapPairFilter filter)
{
	if (treeA.m_proxyCount == 0 || treeB.m_proxyCount == 0) return 0;
	if (movedOnly && !treeA.hasMoved() && !treeB.hasMoved()) return 0;

	NodePair seeds[2 * kCrossSeedsMax];
	const int numSeeds = gatherCrossSeeds(treeA.m_nodes.data(), treeB.m_nodes.data(), seeds, movedOnly);
	if (numSeeds == 0) return 0;

	if (treeA.m_chunkPairs.size() < size_t(numSeeds)) treeA.m_chunkPairs.resize(size_t(numSeeds));

	struct CrossCtx
	{
		const b4_DbvhNode* nodesA;
		const b4_DbvhNode* nodesB;
		const NodePair* seeds;
		bool movedOnly;
		b4_cuda::SapPairFilter filter;
		b4_Array<b4_cuInt4>* chunks;
	} ctx{treeA.m_nodes.data(), treeB.m_nodes.data(), seeds, movedOnly, filter, treeA.m_chunkPairs.data()};

	auto runSeed = [](void* raw, size_t s) {
		const CrossCtx& t = *static_cast<const CrossCtx*>(raw);
		b4_Array<b4_cuInt4>& out = t.chunks[s];
		out.clear();
		if (t.filter.active())
			collideCrossSubtrees(t.nodesA, t.nodesB, t.seeds[s].a, t.seeds[s].b, t.movedOnly, t.filter, out);
		else
			collideCrossSubtrees(t.nodesA, t.nodesB, t.seeds[s].a, t.seeds[s].b, t.movedOnly, AllowAll{}, out);
	};

	if (numSeeds > 1 && (treeA.m_proxyCount + treeB.m_proxyCount) >= 512 && workerCount() > 1)
		runParallel(size_t(numSeeds), runSeed, &ctx);
	else
		for (int s = 0; s < numSeeds; ++s) runSeed(&ctx, size_t(s));

	return flattenChunks(treeA.m_chunkPairs, size_t(numSeeds), outPairs, maxPairs);
}

void b4_DynamicAabbTree::queryAabb(const float queryMin[3], const float queryMax[3], QueryCallback cb, void* ctx) const
{
	if (m_proxyCount == 0 || !cb) return;
	b4_DbvhNode q;
	q.min[0] = queryMin[0];
	q.min[1] = queryMin[1];
	q.min[2] = queryMin[2];
	q.flagIndex = 0;
	q.max[0] = queryMax[0];
	q.max[1] = queryMax[1];
	q.max[2] = queryMax[2];
	q.userData = 0;

	const b4_DbvhNode* nodes = m_nodes.data();
	if (!overlapNodes(q, nodes[kRootNode])) return;
	if (isLeaf(nodes[kRootNode]))
	{
		cb(proxyIdOf(nodes[kRootNode]), nodes[kRootNode].userData, ctx);
		return;
	}

	int stack[kStackCap];
	int sp = 0;
	stack[sp++] = leftChild(nodes[kRootNode]);
	while (sp > 0)
	{
		const int pair = stack[--sp];
		for (int i = 0; i < 2; ++i)
		{
			const b4_DbvhNode& n = nodes[pair + i];
			if (!overlapNodes(q, n)) continue;
			if (isLeaf(n))
			{
				if (!cb(proxyIdOf(n), n.userData, ctx)) return;
			}
			else if (sp < kStackCap)
			{
				stack[sp++] = leftChild(n);
			}
		}
	}
}

void b4_DynamicAabbTree::rayCast(const float origin[3], const float dir[3], float maxT, RayCallback cb, void* ctx) const
{
	if (m_proxyCount == 0 || !cb || maxT <= 0.0f) return;
	float invDir[3];
	for (int a = 0; a < 3; ++a)
		invDir[a] = (dir[a] != 0.0f) ? (1.0f / dir[a]) : std::numeric_limits<float>::infinity();

	auto hitAabb = [&](const b4_DbvhNode& n, float curMaxT) -> float {
		float tMin = 0.0f, tMax = curMaxT;
		for (int a = 0; a < 3; ++a)
		{
			if (dir[a] == 0.0f)
			{
				if (origin[a] < n.min[a] || origin[a] > n.max[a]) return -1.0f;
				continue;
			}
			float t0 = (n.min[a] - origin[a]) * invDir[a];
			float t1 = (n.max[a] - origin[a]) * invDir[a];
			if (t0 > t1)
			{
				const float tmp = t0;
				t0 = t1;
				t1 = tmp;
			}
			if (t0 > tMin) tMin = t0;
			if (t1 < tMax) tMax = t1;
			if (tMin > tMax) return -1.0f;
		}
		return tMin;
	};

	const b4_DbvhNode* nodes = m_nodes.data();
	if (hitAabb(nodes[kRootNode], maxT) < 0.0f) return;
	if (isLeaf(nodes[kRootNode]))
	{
		cb(proxyIdOf(nodes[kRootNode]), nodes[kRootNode].userData, ctx);
		return;
	}

	int stack[kStackCap];
	int sp = 0;
	stack[sp++] = leftChild(nodes[kRootNode]);
	while (sp > 0 && maxT > 0.0f)
	{
		const int pair = stack[--sp];
		const float d0 = hitAabb(nodes[pair], maxT);
		const float d1 = hitAabb(nodes[pair + 1], maxT);
		// Visit nearer child first to shrink maxT early.
		const int order[2] = {(d0 <= d1) ? 0 : 1, (d0 <= d1) ? 1 : 0};
		const float dists[2] = {(d0 <= d1) ? d0 : d1, (d0 <= d1) ? d1 : d0};
		for (int k = 1; k >= 0; --k)
		{
			if (dists[k] < 0.0f || dists[k] > maxT) continue;
			const b4_DbvhNode& n = nodes[pair + order[k]];
			if (isLeaf(n))
			{
				maxT = cb(proxyIdOf(n), n.userData, ctx);
				if (maxT <= 0.0f) return;
			}
			else if (sp < kStackCap)
			{
				stack[sp++] = leftChild(n);
			}
		}
	}
}

bool b4_DynamicAabbTree::validate() const
{
	if (m_proxyCount == 0) return m_nodes[kRootNode].flagIndex == kEmptyNode;
	int seenLeaves = 0;
	int stack[kStackCap];
	int sp = 0;
	stack[sp++] = kRootNode;
	while (sp > 0)
	{
		const int idx = stack[--sp];
		const b4_DbvhNode& n = m_nodes[size_t(idx)];
		if (isLeaf(n))
		{
			const int pid = proxyIdOf(n);
			if (pid < 0 || pid >= int(m_proxies.size()) || m_proxies[size_t(pid)].node != idx) return false;
			++seenLeaves;
		}
		else
		{
			const int c = leftChild(n);
			if (c < 2 || c + 1 >= m_nodeEnd) return false;
			if (m_parents[size_t(c)] != idx || m_parents[size_t(c + 1)] != idx) return false;
			for (int i = 0; i < 2; ++i)
			{
				const b4_DbvhNode& ch = m_nodes[size_t(c + i)];
				for (int a = 0; a < 3; ++a)
					if (ch.min[a] < n.min[a] || ch.max[a] > n.max[a]) return false;
			}
			if (sp + 2 > kStackCap) return false;
			stack[sp++] = c;
			stack[sp++] = c + 1;
		}
	}
	return seenLeaves == m_proxyCount;
}
