// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*
CUDA port of bullet4/collision/NarrowPhaseCollision/kernels/satClipHullContacts.cl
Written by Erwin Coumans.

Two mechanical notes:
  * The .cl declares clipFace/clipFaceGlobal, clipFaceAgainstHull(LocalA) and
    findClippingFaces/clipFaces in private and __global flavours that differ
    only in address space. CUDA has one address space, so each pair collapses;
    the names are kept so the kernel bodies stay recognisable.
  * `float2` appears only inside extractManifoldSequential, as a scratch pair;
    a two-float struct stands in for it here.
*/
#ifdef B4_CPU
#include "bullet4/cpu/cpu_launch_clamp.h"
#endif
#include "sat_clip_hull_contacts_cuda.h"
#include "bullet4/collision/narrow_phase/shared/mesh_edge_flag_bits.h"
#include "bullet4/shared/launch.h"
#ifdef B4_CPU
#include "bullet4/common/array.h"
#include "bullet4/cpu/simd8.h"
#include <algorithm>
#include <atomic>
#include <cstdint>
#include "primitive_contacts_cuda.h"  //	(concaveSphereContactCpu, for concaveHullContactsCpu)
#include "sat_gauss_map.h"
#include "support_contacts_cuda.h"
#endif


namespace b4_cuda
{
namespace
{
#define AppendInc(x, out) out = atomic_inc(x)
#define GET_NPOINTS(x) (x).m_worldNormalOnB.w
#define TRIANGLE_NUM_CONVEX_FACES 5
#define max2 max
#define min2 min

typedef unsigned int u32;
typedef b4_cuFloat4 Quaternion;

struct b4_Float2
{
	float x, y;
};
__device__ __forceinline__ b4_Float2 make_MMP_Float2(float x, float y)
{
	b4_Float2 v;
	v.x = x;
	v.y = y;
	return v;
}

__device__ __forceinline__ b4_cuFloat4 cross3(b4_cuFloat4 a, b4_cuFloat4 b) { return cross(a, b); }

__device__ __forceinline__ float dot3F4(b4_cuFloat4 a, b4_cuFloat4 b)
{
	b4_cuFloat4 a1 = b4_cuMakeFloat4(a.x, a.y, a.z, 0.f);
	b4_cuFloat4 b1 = b4_cuMakeFloat4(b.x, b.y, b.z, 0.f);
	return dot(a1, b1);
}

__device__ __forceinline__ b4_cuFloat4 fastNormalize4(b4_cuFloat4 v) { return fast_normalize(v); }

__device__ __forceinline__ Quaternion qtInvert(Quaternion q) { return b4_cuMakeFloat4(-q.x, -q.y, -q.z, q.w); }

__device__ __forceinline__ Quaternion qtMul(Quaternion a, Quaternion b)
{
	Quaternion ans;
	ans = cross3(a, b);
	ans += a.w * b + b.w * a;
	ans.w = a.w * b.w - dot3F4(a, b);
	return ans;
}

__device__ __forceinline__ b4_cuFloat4 qtRotate(Quaternion q, b4_cuFloat4 vec)
{
	Quaternion qInv = qtInvert(q);
	b4_cuFloat4 vcpy = vec;
	vcpy.w = 0.f;
	b4_cuFloat4 out = qtMul(qtMul(q, vcpy), qInv);
	return out;
}

__device__ __forceinline__ b4_cuFloat4 transform(const b4_cuFloat4* p, const b4_cuFloat4* translation,
											  const Quaternion* orientation)
{
	return qtRotate(*orientation, *p) + (*translation);
}

__device__ __forceinline__ b4_cuFloat4 normalize3(const b4_cuFloat4 a)
{
	b4_cuFloat4 n = b4_cuMakeFloat4(a.x, a.y, a.z, 0.f);
	return fastNormalize4(n);
}

__device__ __forceinline__ b4_cuFloat4 lerp3(const b4_cuFloat4 a, const b4_cuFloat4 b, float t)
{
	return b4_cuMakeFloat4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, 0.f);
}

__device__ void trInverse(b4_cuFloat4 translationIn, Quaternion orientationIn, b4_cuFloat4* translationOut,
						  Quaternion* orientationOut)
{
	*orientationOut = qtInvert(orientationIn);
	*translationOut = qtRotate(*orientationOut, -translationIn);
}

__device__ void trMul(b4_cuFloat4 translationA, Quaternion orientationA, b4_cuFloat4 translationB,
					  Quaternion orientationB, b4_cuFloat4* translationOut, Quaternion* orientationOut)
{
	*orientationOut = qtMul(orientationA, orientationB);
	*translationOut = transform(&translationB, &translationA, &orientationA);
}

///	Per-thread scratch in global memory, interleaved (element k of thread t at base[k * stride + t]), so a
///	warp's accesses to an element are coalesced, as in local memory - which the driver would reserve for
///	every thread the GPU can run (see clipCompoundsHullHullKernel).
struct b4_cuStridedFloat4
{
	b4_cuFloat4* base;
	int stride;
	__device__ b4_cuFloat4& operator[](int k) const { return base[(size_t)k * stride]; }
};

// Clips a face to the back of a plane, return the number of vertices out, stored in ppVtxOut
//	(In and Out: pointers or b4_cuStridedFloat4). At most capacity of them: a convex face clipped by the side
//	planes of another gains one vertex per plane, so its scratch holds both faces' vertices (vertexFaceCapacity,
//	twice the largest face's), which rounding on a sliver of a crossing can still exceed.
template <class In, class Out>
__device__ int clipFace(const In pVtxIn, int numVertsIn, b4_cuFloat4 planeNormalWS, float planeEqWS, Out ppVtxOut,
						int capacity)
{
	int ve;
	float ds, de;
	int numVertsOut = 0;
	//double-check next test
	if (numVertsIn < 2)
		return 0;

	b4_cuFloat4 firstVertex = pVtxIn[numVertsIn - 1];
	b4_cuFloat4 endVertex = pVtxIn[0];

	ds = dot3F4(planeNormalWS, firstVertex) + planeEqWS;

	for (ve = 0; ve < numVertsIn; ve++)
	{
		endVertex = pVtxIn[ve];

		de = dot3F4(planeNormalWS, endVertex) + planeEqWS;

		if (ds < 0)
		{
			if (de < 0)
			{
				// Start < 0, end < 0, so output endVertex
				if (numVertsOut < capacity)
					ppVtxOut[numVertsOut++] = endVertex;
			}
			else
			{
				// Start < 0, end >= 0, so output intersection
				if (numVertsOut < capacity)
					ppVtxOut[numVertsOut++] = lerp3(firstVertex, endVertex, (ds * 1.f / (ds - de)));
			}
		}
		else
		{
			if (de < 0)
			{
				// Start >= 0, end < 0 so output intersection and end
				if (numVertsOut < capacity)
					ppVtxOut[numVertsOut++] = lerp3(firstVertex, endVertex, (ds * 1.f / (ds - de)));
				if (numVertsOut < capacity)
					ppVtxOut[numVertsOut++] = endVertex;
			}
		}
		firstVertex = endVertex;
		ds = de;
	}
	return numVertsOut;
}

__device__ __forceinline__ int clipFaceGlobal(const b4_cuFloat4* pVtxIn, int numVertsIn, b4_cuFloat4 planeNormalWS,
											  float planeEqWS, b4_cuFloat4* ppVtxOut, int capacity)
{
	return clipFace(pVtxIn, numVertsIn, planeNormalWS, planeEqWS, ppVtxOut, capacity);
}

//	--- Box3D's contact feature for two overlapping hulls (b3CollideHulls) ---------------------------------------------
//	The separating axis leaves open what the contact is made of: the face of A or of B that realizes it, or an edge of
//	each. Clipping B's face against A's face most anti-parallel to the axis, whatever realized it, measured the depths
//	against a face that need not be the axis's while reporting the axis as the normal: with the axis a face of B, or
//	an edge pair, points came out deeper than the hulls overlap (10 mm with two boxes) and off hull B, one point where
//	Box3D keeps four. Box3D's rule instead (B4_CLIP_BOX3D=0: the original, A's face always the reference):
//	  * a face contact from the face, of A or of B, that separates the hulls more (its separation: the other hull's
//	    deepest vertex below its plane): it is the reference, its plane measures the depths, its normal is the
//	    contact's, and the other hull's face most anti-parallel to it is clipped against its side planes (a face of B
//	    the reference: the clipped points, on A's face, are moved onto B's);
//	  * then, in place of that face contact, one point at the closest points of the edges that support the hulls along
//	    the separating axis (an edge pair's axis), when the axis separates them by more than the face contact's
//	    clipped points and a linear slop (Box3D's B3_LINEAR_SLOP, at most a tenth of the hulls' widths), or when the
//	    face contact clips to nothing and the axis separates them by more than the face (b4_cuUseEdgePoint).
//	clippingFaces.y flag of the hull-hull clip (findClippingFaces): the pair has an edge pair's point, in worldVertsA1's
//	last slot (w its separation), the axis before it (w the slop), the face's separation in worldNormalsA1's w
#define B4_CLIP_EDGE_CANDIDATE 0x20000000
#define B4_CLIP_FEATURE_FACE_A 0
#define B4_CLIP_FEATURE_FACE_B 1

struct b4_cuClipFeature
{
	int kind;			 //	B4_CLIP_FEATURE_FACE_A or _FACE_B: the face contact's reference
	int faceA, faceB;	 //	face contacts: the reference face and the incident face, A's and B's
	b4_cuFloat4 normal;	 //	the contact's normal, from B to A (b4_cuContact4Data::m_worldNormalOnB)
	b4_cuFloat4 edgePoint;	//	the edge pair's point on B, w its separation along the axis (valid: hasEdgePoint)
	bool hasEdgePoint;		//	(the axis separates the hulls more than both faces, and its edges' closest points are on both)
	float edgeSeparation, faceSeparation, slop;
};

//	Box3D's test after the face contact is clipped (numPoints points, the deepest at clipSeparation): whether the edge
//	pair's point takes its place.
__device__ __forceinline__ bool b4_cuUseEdgePoint(const b4_cuClipFeature& f, int numPoints, float clipSeparation)
{
	//	Use the SAT edge axis whenever (a) it strictly separates the hulls while no face does, (b) it beats
	//	every face normal by more than slop (so DAT & speculative contacts never get a deeply overlapping
	//	non-separating face normal), or (c) Box3D's original rule against the clipped face points.
	return f.hasEdgePoint && ((f.edgeSeparation > 0.f && f.faceSeparation <= 0.f) ||
							  (f.edgeSeparation > f.faceSeparation + f.slop) ||
							  (numPoints == 0 && f.edgeSeparation > f.faceSeparation) ||
							  (numPoints > 0 && f.edgeSeparation > clipSeparation + f.slop));
}

__device__ __forceinline__ bool b4_cuClipBox3dEnabled()
{
#ifdef B4_CPU
	static const bool on = !getenv("B4_CLIP_BOX3D") || atoi(getenv("B4_CLIP_BOX3D")) != 0;
	return on;
#else
	return true;
#endif
}

//	The best face of `ref` against the other hull's vertices (Box3D's face query): its index and its separation (the
//	other hull's support below its plane; > 0 apart), worked in the other hull's frame for precision.
__device__ __forceinline__ float b4_cuFaceQuery(const b4_cuConvexPolyhedronData_t* ref, b4_cuFloat4 posR, Quaternion ornR,
												const b4_cuConvexPolyhedronData_t* other, b4_cuFloat4 posO,
												Quaternion ornO, const b4_cuFloat4* vertices,
												const b4_cuGpuFace_t* faces, int* bestFace)
{
	const Quaternion invO = qtInvert(ornO);
	const b4_cuFloat4 dp = posO - posR;
	float best = -FLT_MAX;
	*bestFace = -1;
	for (int f = 0; f < ref->m_numFaces; f++)
	{
		const b4_cuGpuFace_t& face = faces[ref->m_faceOffset + f];
		if (face.m_numIndices < 3)
			continue;
		const b4_cuFloat4 nL = b4_cuMakeFloat4(face.m_plane.x, face.m_plane.y, face.m_plane.z, 0.f);
		const b4_cuFloat4 nW = qtRotate(ornR, nL);
		const b4_cuFloat4 nO = qtRotate(invO, nW);
		const float w = face.m_plane.w + dot3F4(nW, dp);
		float support = FLT_MAX;
		for (int v = 0; v < other->m_numVertices; v++)
			support = fminf(support, dot3F4(nO, vertices[other->m_vertexOffset + v]));
		const float separation = support + w;
		if (separation > best)
		{
			best = separation;
			*bestFace = f;
		}
	}
	return best;
}

//	The face of `hull` most anti-parallel to a world direction (the incident face against a reference face's normal).
__device__ __forceinline__ int b4_cuIncidentFace(const b4_cuConvexPolyhedronData_t* hull, Quaternion orn,
												 b4_cuFloat4 refNormal, const b4_cuGpuFace_t* faces)
{
	int best = -1;
	float dmin = FLT_MAX;
	for (int f = 0; f < hull->m_numFaces; f++)
	{
		const b4_cuGpuFace_t& face = faces[hull->m_faceOffset + f];
		if (face.m_numIndices < 3)
			continue;
		const float d = dot3F4(qtRotate(orn, b4_cuMakeFloat4(face.m_plane.x, face.m_plane.y, face.m_plane.z, 0.f)),
							   refNormal);
		if (d < dmin)
		{
			dmin = d;
			best = f;
		}
	}
	return best;
}

//	The edge of `hull` that supports it along a direction d (in its own frame: the edge whose ends both reach the
//	support within eps, the most perpendicular to d), false if there is none (a vertex supports it).
__device__ __forceinline__ bool b4_cuSupportEdge(const b4_cuConvexPolyhedronData_t* hull, b4_cuFloat4 dLocal,
												 const b4_cuFloat4* vertices, const b4_cuGpuFace_t* faces,
												 const int* indices, b4_cuFloat4* e0, b4_cuFloat4* e1)
{
	float support = -FLT_MAX, low = FLT_MAX;
	for (int v = 0; v < hull->m_numVertices; v++)
	{
		const float d = dot3F4(dLocal, vertices[hull->m_vertexOffset + v]);
		support = fmaxf(support, d);
		low = fminf(low, d);
	}
	//	(relative to the hull's width along d: m_extents is not set for every hull)
	const float eps = 1e-4f * (support - low) + 1e-7f;
	float bestPerp = FLT_MAX;
	bool found = false;
	for (int f = 0; f < hull->m_numFaces; f++)
	{
		const b4_cuGpuFace_t& face = faces[hull->m_faceOffset + f];
		for (int k = 0; k < face.m_numIndices; k++)
		{
			const b4_cuFloat4 a = vertices[hull->m_vertexOffset + indices[face.m_indexOffset + k]];
			const b4_cuFloat4 b =
				vertices[hull->m_vertexOffset + indices[face.m_indexOffset + (k + 1) % face.m_numIndices]];
			if (support - dot3F4(dLocal, a) > eps || support - dot3F4(dLocal, b) > eps)
				continue;
			const b4_cuFloat4 e = b - a;
			const float len2 = dot3F4(e, e);
			if (!(len2 > 1e-20f))
				continue;
			const float perp = fabsf(dot3F4(e, dLocal)) / sqrtf(len2);
			if (perp < bestPerp)
			{
				bestPerp = perp;
				*e0 = a;
				*e1 = b;
				found = true;
			}
		}
	}
	return found;
}

//	Box3D's choice for an overlapping pair whose separating axis is sep (from B to A, as the SAT leaves it).
__device__ b4_cuClipFeature b4_cuChooseClipFeature(b4_cuFloat4 sep, const b4_cuConvexPolyhedronData_t* hullA,
												   b4_cuFloat4 posA, Quaternion ornA,
												   const b4_cuConvexPolyhedronData_t* hullB, b4_cuFloat4 posB,
												   Quaternion ornB, const b4_cuFloat4* vertices,
												   const b4_cuGpuFace_t* faces, const int* indices)
{
	b4_cuClipFeature out;
	out.hasEdgePoint = false;
	sep.w = 0.f;
	posA.w = 0.f;
	posB.w = 0.f;
	int faceQA = -1, faceQB = -1;
	const float sepA = b4_cuFaceQuery(hullA, posA, ornA, hullB, posB, ornB, vertices, faces, &faceQA);
	const float sepB = b4_cuFaceQuery(hullB, posB, ornB, hullA, posA, ornA, vertices, faces, &faceQB);
	//	the separation along the axis: A's lowest point along it above B's highest (relative positions, for precision)
	const b4_cuFloat4 sepInA = qtRotate(qtInvert(ornA), sep), sepInB = qtRotate(qtInvert(ornB), sep);
	float minA = FLT_MAX, maxA = -FLT_MAX, minB = FLT_MAX, maxB = -FLT_MAX;
	for (int v = 0; v < hullA->m_numVertices; v++)
	{
		const float d = dot3F4(sepInA, vertices[hullA->m_vertexOffset + v]);
		minA = fminf(minA, d);
		maxA = fmaxf(maxA, d);
	}
	for (int v = 0; v < hullB->m_numVertices; v++)
	{
		const float d = dot3F4(sepInB, vertices[hullB->m_vertexOffset + v]);
		minB = fminf(minB, d);
		maxB = fmaxf(maxB, d);
	}
	const float axisSeparation = minA - maxB + dot3F4(sep, posA - posB);
	const float faceSeparation = fmaxf(sepA, sepB);
	out.faceSeparation = faceSeparation;
	out.edgeSeparation = axisSeparation;
	//	(the hulls' widths along the axis, from their vertices: m_extents is not set for every hull)
	out.slop = fminf(0.005f, 0.1f * fminf(maxA - minA, maxB - minB));
	//	the face contact: the face that separates the hulls more (Box3D: A's unless B's separates them more)
	if (faceQB >= 0 && (faceQA < 0 || sepB > sepA))
	{
		out.kind = B4_CLIP_FEATURE_FACE_B;
		out.faceB = faceQB;
		const b4_cuGpuFace_t& f = faces[hullB->m_faceOffset + faceQB];
		out.normal = qtRotate(ornB, b4_cuMakeFloat4(f.m_plane.x, f.m_plane.y, f.m_plane.z, 0.f));
		out.faceA = b4_cuIncidentFace(hullA, ornA, out.normal, faces);
	}
	else
	{
		out.kind = B4_CLIP_FEATURE_FACE_A;
		out.faceA = faceQA;
		const b4_cuGpuFace_t& f = faces[hullA->m_faceOffset + (faceQA >= 0 ? faceQA : 0)];
		out.normal = -qtRotate(ornA, b4_cuMakeFloat4(f.m_plane.x, f.m_plane.y, f.m_plane.z, 0.f));
		out.faceB = b4_cuIncidentFace(hullB, ornB, -out.normal, faces);
	}
	out.normal.w = 0.f;
	//	an edge pair: the axis separates the hulls more than both faces (it is no face's)
	if (axisSeparation > faceSeparation + 1e-6f)
	{
		b4_cuFloat4 a0, a1, b0, b1;
		if (b4_cuSupportEdge(hullA, -sepInA, vertices, faces, indices, &a0, &a1) &&
			b4_cuSupportEdge(hullB, sepInB, vertices, faces, indices, &b0, &b1))
		{
			a0 = transform(&a0, &posA, &ornA);
			a1 = transform(&a1, &posA, &ornA);
			b0 = transform(&b0, &posB, &ornB);
			b1 = transform(&b1, &posB, &ornB);
			const b4_cuFloat4 ea = a1 - a0, eb = b1 - b0, r = a0 - b0;
			const float aa = dot3F4(ea, ea), bb = dot3F4(eb, eb), ab = dot3F4(ea, eb);
			const float c = dot3F4(ea, r), f = dot3F4(eb, r);
			const float denom = aa * bb - ab * ab;
			if (denom > 1e-12f * aa * bb)
			{
				//	the lines' closest points, within both edges (b3LineDistance, b3IsWithinSegments)
				const float s = (ab * f - c * bb) / denom, t = (aa * f - ab * c) / denom;
				if (s >= 0.f && s <= 1.f && t >= 0.f && t <= 1.f)
				{
					const b4_cuFloat4 onA = a0 + ea * s, onB = b0 + eb * t;
					out.edgePoint = onB;
					out.edgePoint.w = dot3F4(onA - onB, sep);
					out.hasEdgePoint = true;
				}
			}
		}
		if (!out.hasEdgePoint &&
			((axisSeparation > 0.f && faceSeparation <= 0.f) || (axisSeparation > faceSeparation + out.slop)))
		{
			//	SAT edge axis separates the hulls (or beats every face normal by > slop): keep the true SAT axis
			//	using B's support vertex along sep so speculative contacts & DAT see the real separation.
			int bestV = 0;
			float bestD = -FLT_MAX;
			for (int v = 0; v < hullB->m_numVertices; v++)
			{
				const float d = dot3F4(sepInB, vertices[hullB->m_vertexOffset + v]);
				if (d > bestD)
				{
					bestD = d;
					bestV = v;
				}
			}
			const b4_cuFloat4 onB = transform(&vertices[hullB->m_vertexOffset + bestV], &posB, &ornB);
			out.edgePoint = b4_cuMakeFloat4(onB.x, onB.y, onB.z, axisSeparation);
			out.hasEdgePoint = true;
		}
	}
	return out;
}

//	A face contact of a feature (not an edge one): the reference face's polygon and outward normal, and the incident
//	face's polygon, in the world (refPolygon and incPolygon hold `capacity` points; their counts returned).
__device__ void b4_cuClipFeatureFaces(const b4_cuClipFeature& feature, const b4_cuConvexPolyhedronData_t* hullA,
									  b4_cuFloat4 posA, Quaternion ornA, const b4_cuConvexPolyhedronData_t* hullB,
									  b4_cuFloat4 posB, Quaternion ornB, const b4_cuFloat4* vertices,
									  const b4_cuGpuFace_t* faces, const int* indices, b4_cuFloat4* refPolygon,
									  int* numRef, b4_cuFloat4* refNormal, b4_cuFloat4* incPolygon, int* numInc,
									  int capacity)
{
	const bool refIsB = feature.kind == B4_CLIP_FEATURE_FACE_B;
	const b4_cuConvexPolyhedronData_t* ref = refIsB ? hullB : hullA;
	const b4_cuConvexPolyhedronData_t* inc = refIsB ? hullA : hullB;
	const b4_cuFloat4 posR = refIsB ? posB : posA, posI = refIsB ? posA : posB;
	const Quaternion ornR = refIsB ? ornB : ornA, ornI = refIsB ? ornA : ornB;
	const int refFace = refIsB ? feature.faceB : feature.faceA, incFace = refIsB ? feature.faceA : feature.faceB;
	*numRef = *numInc = 0;
	if (refFace < 0 || incFace < 0)
		return;
	const b4_cuGpuFace_t& fr = faces[ref->m_faceOffset + refFace];
	const b4_cuGpuFace_t& fi = faces[inc->m_faceOffset + incFace];
	*refNormal = qtRotate(ornR, b4_cuMakeFloat4(fr.m_plane.x, fr.m_plane.y, fr.m_plane.z, 0.f));
	refNormal->w = 0.f;
	const int nr = min(fr.m_numIndices, capacity), ni = min(fi.m_numIndices, capacity);
	for (int k = 0; k < nr; k++)
		refPolygon[k] = transform(&vertices[ref->m_vertexOffset + indices[fr.m_indexOffset + k]], &posR, &ornR);
	for (int k = 0; k < ni; k++)
		incPolygon[k] = transform(&vertices[inc->m_vertexOffset + indices[fi.m_indexOffset + k]], &posI, &ornI);
	*numRef = nr;
	*numInc = ni;
}

__device__ int clipFaceAgainstHull(const b4_cuFloat4 separatingNormal, const b4_cuConvexPolyhedronData_t* hullA,
								   const b4_cuFloat4 posA, const Quaternion ornA, b4_cuFloat4* worldVertsB1,
								   int numWorldVertsB1, b4_cuFloat4* worldVertsB2, int capacityWorldVertsB2,
								   const float minDist, float maxDist, const b4_cuFloat4* vertices,
								   const b4_cuGpuFace_t* faces, const int* indices, b4_cuFloat4* contactsOut,
								   int contactCapacity)
{
	int numContactsOut = 0;

	b4_cuFloat4* pVtxIn = worldVertsB1;
	b4_cuFloat4* pVtxOut = worldVertsB2;

	int numVertsIn = numWorldVertsB1;
	int numVertsOut = 0;

	int closestFaceA = -1;
	{
		float dmin = FLT_MAX;
		for (int face = 0; face < hullA->m_numFaces; face++)
		{
			// A face with fewer than 3 indices is one of a triangle's edge planes (see
			// clipHullHullConcaveConvexKernel): a clip plane, not a witness face. Its two
			// side planes are one plane facing both ways, so the face clipped between them
			// is empty or a sliver by rounding alone, and a deep contact can vanish.
			if (faces[hullA->m_faceOffset + face].m_numIndices < 3)
				continue;
			const b4_cuFloat4 Normal =
				b4_cuMakeFloat4(faces[hullA->m_faceOffset + face].m_plane.x, faces[hullA->m_faceOffset + face].m_plane.y,
							 faces[hullA->m_faceOffset + face].m_plane.z, 0.f);
			const b4_cuFloat4 faceANormalWS = qtRotate(ornA, Normal);

			float d = dot3F4(faceANormalWS, separatingNormal);
			if (d < dmin)
			{
				dmin = d;
				closestFaceA = face;
			}
		}
	}
	if (closestFaceA < 0)
		return numContactsOut;

	b4_cuGpuFace_t polyA = faces[hullA->m_faceOffset + closestFaceA];

	// clip polygon to back of planes of all faces of hull A that are adjacent to witness face
	int numVerticesA = polyA.m_numIndices;
	for (int e0 = 0; e0 < numVerticesA; e0++)
	{
		const b4_cuFloat4 a = vertices[hullA->m_vertexOffset + indices[polyA.m_indexOffset + e0]];
		const b4_cuFloat4 b = vertices[hullA->m_vertexOffset + indices[polyA.m_indexOffset + ((e0 + 1) % numVerticesA)]];
		const b4_cuFloat4 edge0 = a - b;
		const b4_cuFloat4 WorldEdge0 = qtRotate(ornA, edge0);
		b4_cuFloat4 planeNormalA = b4_cuMakeFloat4(polyA.m_plane.x, polyA.m_plane.y, polyA.m_plane.z, 0.f);
		b4_cuFloat4 worldPlaneAnormal1 = qtRotate(ornA, planeNormalA);

		b4_cuFloat4 planeNormalWS1 = -cross3(WorldEdge0, worldPlaneAnormal1);
		b4_cuFloat4 worldA1 = transform(&a, &posA, &ornA);
		float planeEqWS1 = -dot3F4(worldA1, planeNormalWS1);

		b4_cuFloat4 planeNormalWS = planeNormalWS1;
		float planeEqWS = planeEqWS1;

		//clip face
		numVertsOut = clipFace(pVtxIn, numVertsIn, planeNormalWS, planeEqWS, pVtxOut, capacityWorldVertsB2);

		b4_cuFloat4* tmp = pVtxOut;
		pVtxOut = pVtxIn;
		pVtxIn = tmp;
		numVertsIn = numVertsOut;
		numVertsOut = 0;
	}

	// only keep points that are behind the witness face
	{
		b4_cuFloat4 localPlaneNormal = b4_cuMakeFloat4(polyA.m_plane.x, polyA.m_plane.y, polyA.m_plane.z, 0.f);
		float localPlaneEq = polyA.m_plane.w;
		b4_cuFloat4 planeNormalWS = qtRotate(ornA, localPlaneNormal);
		float planeEqWS = localPlaneEq - dot3F4(planeNormalWS, posA);
		for (int i = 0; i < numVertsIn; i++)
		{
			float depth = dot3F4(planeNormalWS, pVtxIn[i]) + planeEqWS;
			if (depth <= minDist)
			{
				depth = minDist;
			}

			if (depth <= maxDist && numContactsOut < contactCapacity)
			{
				b4_cuFloat4 pointInWorld = pVtxIn[i];
				contactsOut[numContactsOut++] =
					b4_cuMakeFloat4(pointInWorld.x, pointInWorld.y, pointInWorld.z, depth);
			}
		}
	}

	return numContactsOut;
}

//	Identical to clipFaceAgainstHull apart from address spaces in the .cl.
__device__ __forceinline__ int clipFaceAgainstHullLocalA(
	const b4_cuFloat4 separatingNormal, const b4_cuConvexPolyhedronData_t* hullA, const b4_cuFloat4 posA,
	const Quaternion ornA, b4_cuFloat4* worldVertsB1, int numWorldVertsB1, b4_cuFloat4* worldVertsB2,
	int capacityWorldVertsB2, const float minDist, float maxDist, const b4_cuFloat4* verticesA,
	const b4_cuGpuFace_t* facesA, const int* indicesA, const b4_cuFloat4* verticesB, const b4_cuGpuFace_t* facesB,
	const int* indicesB, b4_cuFloat4* contactsOut, int contactCapacity)
{
	return clipFaceAgainstHull(separatingNormal, hullA, posA, ornA, worldVertsB1, numWorldVertsB1, worldVertsB2,
							   capacityWorldVertsB2, minDist, maxDist, verticesA, facesA, indicesA, contactsOut,
							   contactCapacity);
}

__device__ int clipHullAgainstHull(const b4_cuFloat4 separatingNormal, const b4_cuConvexPolyhedronData_t* hullA,
								   const b4_cuConvexPolyhedronData_t* hullB, const b4_cuFloat4 posA, const Quaternion ornA,
								   const b4_cuFloat4 posB, const Quaternion ornB, b4_cuFloat4* worldVertsB1,
								   b4_cuFloat4* worldVertsB2, int capacityWorldVerts, const float minDist,
								   float maxDist, const b4_cuFloat4* vertices, const b4_cuGpuFace_t* faces,
								   const int* indices, b4_cuFloat4* localContactsOut, int localContactCapacity)
{
	int numContactsOut = 0;
	int numWorldVertsB1 = 0;

	int closestFaceB = -1;
	float dmax = -FLT_MAX;

	{
		for (int face = 0; face < hullB->m_numFaces; face++)
		{
			const b4_cuFloat4 Normal =
				b4_cuMakeFloat4(faces[hullB->m_faceOffset + face].m_plane.x, faces[hullB->m_faceOffset + face].m_plane.y,
							 faces[hullB->m_faceOffset + face].m_plane.z, 0.f);
			const b4_cuFloat4 WorldNormal = qtRotate(ornB, Normal);
			float d = dot3F4(WorldNormal, separatingNormal);
			if (d > dmax)
			{
				dmax = d;
				closestFaceB = face;
			}
		}
	}

	{
		const b4_cuGpuFace_t polyB = faces[hullB->m_faceOffset + closestFaceB];
		const int numVertices = min(polyB.m_numIndices, capacityWorldVerts);
		for (int e0 = 0; e0 < numVertices; e0++)
		{
			const b4_cuFloat4 b = vertices[hullB->m_vertexOffset + indices[polyB.m_indexOffset + e0]];
			worldVertsB1[numWorldVertsB1++] = transform(&b, &posB, &ornB);
		}
	}

	if (closestFaceB >= 0)
	{
		numContactsOut = clipFaceAgainstHull(separatingNormal, hullA, posA, ornA, worldVertsB1, numWorldVertsB1,
											 worldVertsB2, capacityWorldVerts, minDist, maxDist, vertices, faces,
											 indices, localContactsOut, localContactCapacity);
	}

	return numContactsOut;
}

__device__ int clipHullAgainstHullLocalA(const b4_cuFloat4 separatingNormal, const b4_cuConvexPolyhedronData_t* hullA,
										 const b4_cuConvexPolyhedronData_t* hullB, const b4_cuFloat4 posA,
										 const Quaternion ornA, const b4_cuFloat4 posB, const Quaternion ornB,
										 b4_cuFloat4* worldVertsB1, b4_cuFloat4* worldVertsB2, int capacityWorldVerts,
										 const float minDist, float maxDist, const b4_cuFloat4* verticesA,
										 const b4_cuGpuFace_t* facesA, const int* indicesA, const b4_cuFloat4* verticesB,
										 const b4_cuGpuFace_t* facesB, const int* indicesB, b4_cuFloat4* localContactsOut,
										 int localContactCapacity)
{
	int numContactsOut = 0;
	int numWorldVertsB1 = 0;

	int closestFaceB = -1;
	float dmax = -FLT_MAX;

	{
		for (int face = 0; face < hullB->m_numFaces; face++)
		{
			const b4_cuFloat4 Normal = b4_cuMakeFloat4(facesB[hullB->m_faceOffset + face].m_plane.x,
												 facesB[hullB->m_faceOffset + face].m_plane.y,
												 facesB[hullB->m_faceOffset + face].m_plane.z, 0.f);
			const b4_cuFloat4 WorldNormal = qtRotate(ornB, Normal);
			float d = dot3F4(WorldNormal, separatingNormal);
			if (d > dmax)
			{
				dmax = d;
				closestFaceB = face;
			}
		}
	}

	{
		const b4_cuGpuFace_t polyB = facesB[hullB->m_faceOffset + closestFaceB];
		const int numVertices = min(polyB.m_numIndices, capacityWorldVerts);
		for (int e0 = 0; e0 < numVertices; e0++)
		{
			const b4_cuFloat4 b = verticesB[hullB->m_vertexOffset + indicesB[polyB.m_indexOffset + e0]];
			worldVertsB1[numWorldVertsB1++] = transform(&b, &posB, &ornB);
		}
	}

	if (closestFaceB >= 0)
	{
		numContactsOut = clipFaceAgainstHullLocalA(separatingNormal, hullA, posA, ornA, worldVertsB1,
												   numWorldVertsB1, worldVertsB2, capacityWorldVerts, minDist,
												   maxDist, verticesA, facesA, indicesA, verticesB, facesB, indicesB,
												   localContactsOut, localContactCapacity);
	}

	return numContactsOut;
}

#define PARALLEL_SUM(v, n) \
	for (int j = 1; j < n; j++) v[0] += v[j];
#define PARALLEL_DO(execution, n)          \
	for (int ie = 0; ie < n; ie++)         \
	{                                      \
		execution;                         \
	}
#define REDUCE_MIN(v, n)                                                     \
	{                                                                        \
		int i = 0;                                                           \
		for (int offset = 0; offset < n; offset++)                           \
			v[i] = (v[i].y < v[i + offset].y) ? v[i] : v[i + offset];         \
	}

__device__ int extractManifoldSequentialGlobal(const b4_cuFloat4* p, int nPoints, b4_cuFloat4 nearNormal,
											   b4_cuInt4* contactIdx)
{
	if (nPoints == 0)
		return 0;

	if (nPoints <= 4)
		return nPoints;

	//	(all of them: the clipped face is in scratch of twice the largest face's vertices, vertexFaceCapacity - the
	//	first 64 only were taken, all there were while faces had at most 32)
	int numPen = 0;
	for (int i = 0; i < nPoints; i++)
		if (p[i].w <= 0.f)
			numPen++;

	//	Do not let separated speculative points (p[i].w > 0) evict real penetrating support points (p[i].w <= 0).
	if (numPen > 0 && numPen < 4)
	{
		int out[4] = {-1, -1, -1, -1};
		int count = 0;
		for (int i = 0; i < nPoints && count < 4; i++)
			if (p[i].w <= 0.f)
				out[count++] = i;
		//	Fill remaining slots with the closest separated points.
		while (count < 4)
		{
			int best = -1;
			float bestW = FLT_MAX;
			for (int i = 0; i < nPoints; i++)
			{
				if (p[i].w <= 0.f)
					continue;
				bool used = false;
				for (int j = 0; j < count; j++)
					if (out[j] == i)
						used = true;
				if (!used && p[i].w < bestW)
				{
					bestW = p[i].w;
					best = i;
				}
			}
			if (best < 0)
				break;
			out[count++] = best;
		}
		contactIdx[0] = b4_cuMakeInt4(out[0], out[1], out[2], out[3]);
		return count;
	}

	const bool penOnly = numPen >= 4;
	b4_cuFloat4 center = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	int activeCount = 0;
	int firstActive = 0;
	for (int i = 0; i < nPoints; i++)
	{
		if (penOnly && p[i].w > 0.f)
			continue;
		if (activeCount == 0)
			firstActive = i;
		center += p[i];
		activeCount++;
	}
	center /= (float)activeCount;

	//	sample 4 directions

	b4_cuFloat4 aVector = p[firstActive] - center;
	b4_cuFloat4 u = cross3(nearNormal, aVector);
	b4_cuFloat4 v = cross3(nearNormal, u);
	u = normalize3(u);
	v = normalize3(v);

	//keep point with deepest penetration
	float minW = FLT_MAX;

	int minIndex = firstActive;

	b4_cuFloat4 maxDots;
	maxDots.x = FLT_MAX;
	maxDots.y = FLT_MAX;
	maxDots.z = FLT_MAX;
	maxDots.w = FLT_MAX;
	contactIdx[0] = b4_cuMakeInt4(firstActive, firstActive, firstActive, firstActive);

	//	idx, distance
	for (int ie = 0; ie < nPoints; ie++)
	{
		if (penOnly && p[ie].w > 0.f)
			continue;
		if (p[ie].w < minW)
		{
			minW = p[ie].w;
			minIndex = ie;
		}
		float f;
		b4_cuFloat4 r = p[ie] - center;
		f = dot3F4(u, r);
		if (f < maxDots.x)
		{
			maxDots.x = f;
			contactIdx[0].x = ie;
		}

		f = dot3F4(-u, r);
		if (f < maxDots.y)
		{
			maxDots.y = f;
			contactIdx[0].y = ie;
		}

		f = dot3F4(v, r);
		if (f < maxDots.z)
		{
			maxDots.z = f;
			contactIdx[0].z = ie;
		}

		f = dot3F4(-v, r);
		if (f < maxDots.w)
		{
			maxDots.w = f;
			contactIdx[0].w = ie;
		}
	}

	if (contactIdx[0].x != minIndex && contactIdx[0].y != minIndex && contactIdx[0].z != minIndex &&
		contactIdx[0].w != minIndex)
	{
		//replace the first contact with minimum (todo: replace contact with least penetration)
		contactIdx[0].x = minIndex;
	}

	return 4;
}

//	(P: a pointer or b4_cuStridedFloat4.) The center is the points' sum in order, and each of the four
//	directions' extreme the largest of the points' dots packed with their index as an int, as the .cl's
//	reductions over arrays of the points, which kept 2.5 KB on the stack; its smallest depth went unused.
//	The index takes the low 8 bits, as there, while there are at most 256 points - 64 were all there could be with
//	faces of at most 32 vertices - and as many more as more points need.
template <class P>
__device__ int extractManifoldSequential(const P p, int nPoints, b4_cuFloat4 nearNormal, int* contactIdx)
{
	if (nPoints == 0) return 0;

	if (nPoints <= 4)
	{
		for (int i = 0; i < nPoints; i++)
			contactIdx[i] = i;
		return nPoints;
	}

	int numPen = 0;
	for (int i = 0; i < nPoints; i++)
		if (p[i].w <= 0.f)
			numPen++;

	if (numPen > 0 && numPen < 4)
	{
		int count = 0;
		for (int i = 0; i < nPoints && count < 4; i++)
			if (p[i].w <= 0.f)
				contactIdx[count++] = i;
		while (count < 4)
		{
			int best = -1;
			float bestW = FLT_MAX;
			for (int i = 0; i < nPoints; i++)
			{
				if (p[i].w <= 0.f)
					continue;
				bool used = false;
				for (int j = 0; j < count; j++)
					if (contactIdx[j] == i)
						used = true;
				if (!used && p[i].w < bestW)
				{
					bestW = p[i].w;
					best = i;
				}
			}
			if (best < 0)
				break;
			contactIdx[count++] = best;
		}
		return count;
	}

	const bool penOnly = numPen >= 4;
	unsigned indexMask = 0xff;
	while ((unsigned)(nPoints - 1) > indexMask)
		indexMask = (indexMask << 1) | 1u;

	b4_cuFloat4 center = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	int activeCount = 0;
	int firstActive = 0;
	for (int i = 0; i < nPoints; i++)
	{
		if (penOnly && p[i].w > 0.f)
			continue;
		if (activeCount == 0)
			firstActive = i;
		center += p[i];
		activeCount++;
	}
	center = center / (float)activeCount;

	b4_cuFloat4 aVector = p[firstActive] - center;
	b4_cuFloat4 u = cross3(nearNormal, aVector);
	b4_cuFloat4 v = cross3(nearNormal, u);
	u = normalize3(u);
	v = normalize3(v);

	//	idx, distance
	b4_cuInt4 best;
	bool first = true;
	for (int ie = 0; ie < nPoints; ie++)
	{
		if (penOnly && p[ie].w > 0.f)
			continue;
		const b4_cuFloat4 r = p[ie] - center;
		b4_cuInt4 a;
		a.x = (as_uint(dot3F4(u, r)) & ~indexMask) | (indexMask & ie);
		a.y = (as_uint(dot3F4(-u, r)) & ~indexMask) | (indexMask & ie);
		a.z = (as_uint(dot3F4(v, r)) & ~indexMask) | (indexMask & ie);
		a.w = (as_uint(dot3F4(-v, r)) & ~indexMask) | (indexMask & ie);
		if (first)
		{
			best = a;
			first = false;
		}
		best.x = (best.x > a.x) ? best.x : a.x;
		best.y = (best.y > a.y) ? best.y : a.y;
		best.z = (best.z > a.z) ? best.z : a.z;
		best.w = (best.w > a.w) ? best.w : a.w;
	}

	contactIdx[0] = (int)(best.x & indexMask);
	contactIdx[1] = (int)(best.y & indexMask);
	contactIdx[2] = (int)(best.z & indexMask);
	contactIdx[3] = (int)(best.w & indexMask);
	return 4;
}

__global__ void extractManifoldAndAddContactKernelImpl(const b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
													   const b4_cuFloat4* closestPointsWorld,
													   const b4_cuFloat4* separatingNormalsWorld,
													   const int* contactCounts, const int* contactOffsets,
													   struct b4_cuContact4Data* __restrict__ contactsOut,
													   volatile int* nContactsOut, int contactCapacity,
													   int numPairs, int pairIndex)
{
	int idx = get_global_id(0);

	if (idx < numPairs)
	{
		b4_cuFloat4 normal = separatingNormalsWorld[idx];
		int nPoints = min(contactCounts[idx], 64);  //	(as the .cl's array; not a kernel of the pipeline)
		const b4_cuFloat4* pointsIn = &closestPointsWorld[contactOffsets[idx]];
		b4_cuFloat4 localPoints[64];
		for (int i = 0; i < nPoints; i++)
		{
			localPoints[i] = pointsIn[i];
		}

		int contactIdx[4];
		contactIdx[0] = -1;
		contactIdx[1] = -1;
		contactIdx[2] = -1;
		contactIdx[3] = -1;

		int nContacts = extractManifoldSequential(localPoints, nPoints, normal, contactIdx);

		int dstIdx;
		AppendInc((int*)nContactsOut, dstIdx);
		if (dstIdx < contactCapacity)
		{
			struct b4_cuContact4Data* c = contactsOut + dstIdx;
			c->m_worldNormalOnB = -normal;
			c->m_restituitionCoeffCmp = (0.f * 0xffff);
			c->m_frictionCoeffCmp = (0.7f * 0xffff);
			c->m_batchIdx = idx;
			int bodyA = pairs[pairIndex].x;
			int bodyB = pairs[pairIndex].y;
			c->m_bodyAPtrAndSignBit = rigidBodies[bodyA].m_invMass == 0 ? -bodyA : bodyA;
			c->m_bodyBPtrAndSignBit = rigidBodies[bodyB].m_invMass == 0 ? -bodyB : bodyB;
			c->m_childIndexA = -1;
			c->m_childIndexB = -1;
			for (int i = 0; i < nContacts; i++)
			{
				c->m_worldPosB[i] = localPoints[contactIdx[i]];
			}
			GET_NPOINTS(*c) = nContacts;
		}
	}
}

__global__ void clipHullHullKernelImpl(b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
									   const b4_cuCollidable_t* collidables,
									   const b4_cuConvexPolyhedronData_t* convexShapes, const b4_cuFloat4* vertices,
									   const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces, const int* indices,
									   const b4_cuFloat4* separatingNormals, const int* hasSeparatingAxis,
									   struct b4_cuContact4Data* __restrict__ globalContactsOut,
									   volatile int* nGlobalContactsOut, int numPairs, int contactCapacity)
{
	int i = get_global_id(0);
	int pairIndex = i;

	b4_cuFloat4 worldVertsB1[64];
	b4_cuFloat4 worldVertsB2[64];
	int capacityWorldVerts = 64;

	b4_cuFloat4 localContactsOut[64];
	int localContactCapacity = 64;

	float minDist = -1e30f;
	float maxDist = 0.02f;

	if (i < numPairs)
	{
		int bodyIndexA = pairs[i].x;
		int bodyIndexB = pairs[i].y;

		int collidableIndexA = rigidBodies[bodyIndexA].m_collidableIdx;
		int collidableIndexB = rigidBodies[bodyIndexB].m_collidableIdx;

		if (hasSeparatingAxis[i])
		{
			int shapeIndexA = collidables[collidableIndexA].m_shapeIndex;
			int shapeIndexB = collidables[collidableIndexB].m_shapeIndex;

			int numLocalContactsOut = clipHullAgainstHull(
				separatingNormals[i], &convexShapes[shapeIndexA], &convexShapes[shapeIndexB],
				rigidBodies[bodyIndexA].m_pos, rigidBodies[bodyIndexA].m_quat, rigidBodies[bodyIndexB].m_pos,
				rigidBodies[bodyIndexB].m_quat, worldVertsB1, worldVertsB2, capacityWorldVerts, minDist, maxDist,
				vertices, faces, indices, localContactsOut, localContactCapacity);

			if (numLocalContactsOut > 0)
			{
				b4_cuFloat4 normal = -separatingNormals[i];
				int nPoints = numLocalContactsOut;
				b4_cuFloat4* pointsIn = localContactsOut;
				int contactIdx[4];

				contactIdx[0] = -1;
				contactIdx[1] = -1;
				contactIdx[2] = -1;
				contactIdx[3] = -1;

				int nReducedContacts = extractManifoldSequential(pointsIn, nPoints, normal, contactIdx);

				int slotIndex = pairs[pairIndex].z;

				int dstIdx = slotIndex;
				if (dstIdx < 0)
				{
					AppendInc((int*)nGlobalContactsOut, dstIdx);
				}

				if (dstIdx < contactCapacity)
				{
					pairs[pairIndex].z = dstIdx;

					struct b4_cuContact4Data* c = globalContactsOut + dstIdx;
					c->m_worldNormalOnB = -normal;
					c->m_restituitionCoeffCmp = (0.f * 0xffff);
					c->m_frictionCoeffCmp = (0.7f * 0xffff);
					c->m_batchIdx = pairIndex;
					int bodyA = pairs[pairIndex].x;
					int bodyB = pairs[pairIndex].y;
					c->m_bodyAPtrAndSignBit = rigidBodies[bodyA].m_invMass == 0 ? -bodyA : bodyA;
					c->m_bodyBPtrAndSignBit = rigidBodies[bodyB].m_invMass == 0 ? -bodyB : bodyB;
					c->m_childIndexA = -1;
					c->m_childIndexB = -1;

					for (int j = 0; j < nReducedContacts; j++)
					{
						c->m_worldPosB[j] = pointsIn[contactIdx[j]];
					}
					GET_NPOINTS(*c) = nReducedContacts;
				}
			}  //		if (numContactsOut>0)
		}      //		if (hasSeparatingAxis[i])
	}          //	if (i<numPairs)
}

//	clipFaceAgainstHull with the buffers' type a template, and the contacts compacted in place into the
//	buffer of the clipped face, which it returns (contacts).
template <class Buf>
__device__ int clipFaceAgainstHullInPlace(const b4_cuFloat4 separatingNormal, const b4_cuConvexPolyhedronData_t* hullA,
										  const b4_cuFloat4 posA, const Quaternion ornA, Buf worldVertsB1,
										  int numWorldVertsB1, Buf worldVertsB2, int capacity, const float minDist,
										  float maxDist, const b4_cuFloat4* vertices, const b4_cuGpuFace_t* faces,
										  const int* indices, Buf& contacts)
{
	Buf pVtxIn = worldVertsB1;
	Buf pVtxOut = worldVertsB2;
	int numVertsIn = numWorldVertsB1;
	contacts = pVtxIn;

	int closestFaceA = -1;
	{
		float dmin = FLT_MAX;
		for (int face = 0; face < hullA->m_numFaces; face++)
		{
			//	(a triangle's edge planes are no witness faces, see clipFaceAgainstHull)
			if (faces[hullA->m_faceOffset + face].m_numIndices < 3)
				continue;
			const b4_cuFloat4 Normal =
				b4_cuMakeFloat4(faces[hullA->m_faceOffset + face].m_plane.x, faces[hullA->m_faceOffset + face].m_plane.y,
							 faces[hullA->m_faceOffset + face].m_plane.z, 0.f);
			const b4_cuFloat4 faceANormalWS = qtRotate(ornA, Normal);
			float d = dot3F4(faceANormalWS, separatingNormal);
			if (d < dmin)
			{
				dmin = d;
				closestFaceA = face;
			}
		}
	}
	if (closestFaceA < 0)
		return 0;

	b4_cuGpuFace_t polyA = faces[hullA->m_faceOffset + closestFaceA];

	// clip polygon to back of planes of all faces of hull A that are adjacent to witness face
	int numVerticesA = polyA.m_numIndices;
	for (int e0 = 0; e0 < numVerticesA; e0++)
	{
		const b4_cuFloat4 a = vertices[hullA->m_vertexOffset + indices[polyA.m_indexOffset + e0]];
		const b4_cuFloat4 b = vertices[hullA->m_vertexOffset + indices[polyA.m_indexOffset + ((e0 + 1) % numVerticesA)]];
		const b4_cuFloat4 edge0 = a - b;
		const b4_cuFloat4 WorldEdge0 = qtRotate(ornA, edge0);
		b4_cuFloat4 planeNormalA = b4_cuMakeFloat4(polyA.m_plane.x, polyA.m_plane.y, polyA.m_plane.z, 0.f);
		b4_cuFloat4 worldPlaneAnormal1 = qtRotate(ornA, planeNormalA);
		b4_cuFloat4 planeNormalWS = -cross3(WorldEdge0, worldPlaneAnormal1);
		b4_cuFloat4 worldA1 = transform(&a, &posA, &ornA);
		float planeEqWS = -dot3F4(worldA1, planeNormalWS);

		const int numVertsOut = clipFace(pVtxIn, numVertsIn, planeNormalWS, planeEqWS, pVtxOut, capacity);
		Buf tmp = pVtxOut;
		pVtxOut = pVtxIn;
		pVtxIn = tmp;
		numVertsIn = numVertsOut;
	}

	// only keep points that are behind the witness face (in place: each is written at most where it was read)
	int numContactsOut = 0;
	{
		b4_cuFloat4 localPlaneNormal = b4_cuMakeFloat4(polyA.m_plane.x, polyA.m_plane.y, polyA.m_plane.z, 0.f);
		float localPlaneEq = polyA.m_plane.w;
		b4_cuFloat4 planeNormalWS = qtRotate(ornA, localPlaneNormal);
		float planeEqWS = localPlaneEq - dot3F4(planeNormalWS, posA);
		for (int i = 0; i < numVertsIn; i++)
		{
			const b4_cuFloat4 pointInWorld = pVtxIn[i];
			float depth = dot3F4(planeNormalWS, pointInWorld) + planeEqWS;
			if (depth <= minDist)
				depth = minDist;
			if (depth <= maxDist)
				pVtxIn[numContactsOut++] = b4_cuMakeFloat4(pointInWorld.x, pointInWorld.y, pointInWorld.z, depth);
		}
	}
	contacts = pVtxIn;
	return numContactsOut;
}

//	An incident polygon (in, world) clipped in place against the side planes of a reference face of `ref`, the points
//	behind that face kept with their depths below it (onto it if projectOntoRef: the reference is hull B's).
template <class Buf>
__device__ int clipIncidentInPlace(const b4_cuConvexPolyhedronData_t* ref, int refFace, b4_cuFloat4 posR,
								   Quaternion ornR, Buf in, int numIn, Buf scratch, int capacity, float minDist,
								   float maxDist, bool projectOntoRef, const b4_cuFloat4* vertices,
								   const b4_cuGpuFace_t* faces, const int* indices, Buf& contacts)
{
	const b4_cuGpuFace_t poly = faces[ref->m_faceOffset + refFace];
	const b4_cuFloat4 nR = qtRotate(ornR, b4_cuMakeFloat4(poly.m_plane.x, poly.m_plane.y, poly.m_plane.z, 0.f));
	Buf pIn = in;
	Buf pOut = scratch;
	for (int e0 = 0; e0 < poly.m_numIndices; e0++)
	{
		const b4_cuFloat4 a = vertices[ref->m_vertexOffset + indices[poly.m_indexOffset + e0]];
		const b4_cuFloat4 b = vertices[ref->m_vertexOffset + indices[poly.m_indexOffset + (e0 + 1) % poly.m_numIndices]];
		const b4_cuFloat4 planeNormal = -cross3(qtRotate(ornR, a - b), nR);
		const b4_cuFloat4 worldA = transform(&a, &posR, &ornR);
		numIn = clipFace(pIn, numIn, planeNormal, -dot3F4(worldA, planeNormal), pOut, capacity);
		Buf t = pOut;
		pOut = pIn;
		pIn = t;
	}
	const float planeEq = poly.m_plane.w - dot3F4(nR, posR);
	int count = 0;
	for (int i = 0; i < numIn; i++)
	{
		b4_cuFloat4 p = pIn[i];
		float depth = dot3F4(nR, p) + planeEq;
		if (depth <= minDist)
			depth = minDist;
		if (depth <= maxDist)
		{
			if (projectOntoRef)
				p = p - nR * depth;
			pIn[count++] = b4_cuMakeFloat4(p.x, p.y, p.z, depth);
		}
	}
	contacts = pIn;
	return count;
}

//	clipHullAgainstHull with clipFaceAgainstHullInPlace; normalOut (if not null) the contact's normal, from B to A (Box3D's
//	feature: the reference face's, or the axis for an edge pair's point; B4_CLIP_BOX3D=0: the axis).
template <class Buf>
__device__ int clipHullAgainstHullInPlace(const b4_cuFloat4 separatingNormal, const b4_cuConvexPolyhedronData_t* hullA,
										  const b4_cuConvexPolyhedronData_t* hullB, const b4_cuFloat4 posA,
										  const Quaternion ornA, const b4_cuFloat4 posB, const Quaternion ornB,
										  Buf worldVertsB1, Buf worldVertsB2, int capacity, const float minDist,
										  float maxDist, const b4_cuFloat4* vertices, const b4_cuGpuFace_t* faces,
										  const int* indices, Buf& contacts, b4_cuFloat4* normalOut = nullptr)
{
	if (normalOut)
		*normalOut = separatingNormal;
	if (b4_cuClipBox3dEnabled())
	{
		const b4_cuClipFeature f = b4_cuChooseClipFeature(separatingNormal, hullA, posA, ornA, hullB, posB, ornB,
														  vertices, faces, indices);
		contacts = worldVertsB1;
		int count = 0;
		{
			const bool refIsB = f.kind == B4_CLIP_FEATURE_FACE_B;
			const b4_cuConvexPolyhedronData_t* ref = refIsB ? hullB : hullA;
			const b4_cuConvexPolyhedronData_t* inc = refIsB ? hullA : hullB;
			const int refFace = refIsB ? f.faceB : f.faceA, incFace = refIsB ? f.faceA : f.faceB;
			if (refFace >= 0 && incFace >= 0)
			{
				const b4_cuFloat4 posI = refIsB ? posA : posB;
				const Quaternion ornI = refIsB ? ornA : ornB;
				const b4_cuGpuFace_t polyI = faces[inc->m_faceOffset + incFace];
				const int n = min(polyI.m_numIndices, capacity);
				for (int k = 0; k < n; k++)
				{
					const b4_cuFloat4 v = vertices[inc->m_vertexOffset + indices[polyI.m_indexOffset + k]];
					worldVertsB1[k] = transform(&v, &posI, &ornI);
				}
				count = clipIncidentInPlace(ref, refFace, refIsB ? posB : posA, refIsB ? ornB : ornA, worldVertsB1, n,
											worldVertsB2, capacity, minDist, maxDist, refIsB, vertices, faces, indices,
											contacts);
				if (normalOut)
					*normalOut = f.normal;
			}
		}
		float clipSeparation = FLT_MAX;
		for (int k = 0; k < count; k++)
			clipSeparation = fminf(clipSeparation, contacts[k].w);
		if (b4_cuUseEdgePoint(f, count, clipSeparation))
		{
			worldVertsB1[0] = f.edgePoint;
			contacts = worldVertsB1;
			if (normalOut)
				*normalOut = separatingNormal;
			return 1;
		}
		return count;
	}
	int closestFaceB = -1;
	float dmax = -FLT_MAX;
	for (int face = 0; face < hullB->m_numFaces; face++)
	{
		const b4_cuFloat4 Normal =
			b4_cuMakeFloat4(faces[hullB->m_faceOffset + face].m_plane.x, faces[hullB->m_faceOffset + face].m_plane.y,
						 faces[hullB->m_faceOffset + face].m_plane.z, 0.f);
		const b4_cuFloat4 WorldNormal = qtRotate(ornB, Normal);
		float d = dot3F4(WorldNormal, separatingNormal);
		if (d > dmax)
		{
			dmax = d;
			closestFaceB = face;
		}
	}
	contacts = worldVertsB1;
	if (closestFaceB < 0)
		return 0;

	int numWorldVertsB1 = 0;
	const b4_cuGpuFace_t polyB = faces[hullB->m_faceOffset + closestFaceB];
	const int numVertices = min(polyB.m_numIndices, capacity);
	for (int e0 = 0; e0 < numVertices; e0++)
	{
		const b4_cuFloat4 b = vertices[hullB->m_vertexOffset + indices[polyB.m_indexOffset + e0]];
		worldVertsB1[numWorldVertsB1++] = transform(&b, &posB, &ornB);
	}
	return clipFaceAgainstHullInPlace(separatingNormal, hullA, posA, ornA, worldVertsB1, numWorldVertsB1,
									  worldVertsB2, capacity, minDist, maxDist, vertices, faces, indices, contacts);
}

__device__ __forceinline__ void clipCompoundsHullHullKernelOne(int i, 
	const b4_cuInt4* gpuCompoundPairs, const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
	const b4_cuConvexPolyhedronData_t* convexShapes, const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges,
	const b4_cuGpuFace_t* faces, const int* indices, const b4_cuGpuChildShape_t* gpuChildShapes,
	const b4_cuFloat4* gpuCompoundSepNormalsOut, const int* gpuHasCompoundSepNormalsOut,
	struct b4_cuContact4Data* __restrict__ globalContactsOut, volatile int* nGlobalContactsOut, int numCompoundPairs,
	int maxContactCapacity, b4_cuStridedFloat4 worldVertsB1, b4_cuStridedFloat4 worldVertsB2, int vertexCapacity)
{
	
	int pairIndex = i;

	float minDist = -1e30f;
	float maxDist = 0.02f;

	if (i < numCompoundPairs)
	{
		if (gpuHasCompoundSepNormalsOut[i] == 1)
		{
			int bodyIndexA = gpuCompoundPairs[i].x;
			int bodyIndexB = gpuCompoundPairs[i].y;

			int childShapeIndexA = gpuCompoundPairs[i].z;
			int childShapeIndexB = gpuCompoundPairs[i].w;

			int collidableIndexA = -1;
			int collidableIndexB = -1;

			b4_cuFloat4 ornA = rigidBodies[bodyIndexA].m_quat;
			b4_cuFloat4 posA = rigidBodies[bodyIndexA].m_pos;

			b4_cuFloat4 ornB = rigidBodies[bodyIndexB].m_quat;
			b4_cuFloat4 posB = rigidBodies[bodyIndexB].m_pos;

			if (childShapeIndexA >= 0)
			{
				collidableIndexA = gpuChildShapes[childShapeIndexA].m_shapeIndex;
				b4_cuFloat4 childPosA = gpuChildShapes[childShapeIndexA].m_childPosition;
				b4_cuFloat4 childOrnA = gpuChildShapes[childShapeIndexA].m_childOrientation;
				b4_cuFloat4 newPosA = qtRotate(ornA, childPosA) + posA;
				b4_cuFloat4 newOrnA = qtMul(ornA, childOrnA);
				posA = newPosA;
				ornA = newOrnA;
			}
			else
			{
				collidableIndexA = rigidBodies[bodyIndexA].m_collidableIdx;
			}

			if (childShapeIndexB >= 0)
			{
				collidableIndexB = gpuChildShapes[childShapeIndexB].m_shapeIndex;
				b4_cuFloat4 childPosB = gpuChildShapes[childShapeIndexB].m_childPosition;
				b4_cuFloat4 childOrnB = gpuChildShapes[childShapeIndexB].m_childOrientation;
				b4_cuFloat4 newPosB = transform(&childPosB, &posB, &ornB);
				b4_cuFloat4 newOrnB = qtMul(ornB, childOrnB);
				posB = newPosB;
				ornB = newOrnB;
			}
			else
			{
				collidableIndexB = rigidBodies[bodyIndexB].m_collidableIdx;
			}

			int shapeIndexA = collidables[collidableIndexA].m_shapeIndex;
			int shapeIndexB = collidables[collidableIndexB].m_shapeIndex;

			b4_cuStridedFloat4 pointsIn = worldVertsB1;
			b4_cuFloat4 clipNormal;
			int numLocalContactsOut = clipHullAgainstHullInPlace(
				gpuCompoundSepNormalsOut[i], &convexShapes[shapeIndexA], &convexShapes[shapeIndexB], posA, ornA,
				posB, ornB, worldVertsB1, worldVertsB2, vertexCapacity, minDist, maxDist, vertices, faces, indices,
				pointsIn, &clipNormal);

			if (numLocalContactsOut > 0)
			{
				b4_cuFloat4 normal = -clipNormal;
				int nPoints = numLocalContactsOut;
				int contactIdx[4];

				contactIdx[0] = -1;
				contactIdx[1] = -1;
				contactIdx[2] = -1;
				contactIdx[3] = -1;

				int nReducedContacts = extractManifoldSequential(pointsIn, nPoints, normal, contactIdx);

				int dstIdx;
				AppendInc((int*)nGlobalContactsOut, dstIdx);
				if ((dstIdx + nReducedContacts) < maxContactCapacity)
				{
					struct b4_cuContact4Data* c = globalContactsOut + dstIdx;
					c->m_worldNormalOnB = -normal;
					c->m_restituitionCoeffCmp = (0.f * 0xffff);
					c->m_frictionCoeffCmp = (0.7f * 0xffff);
					c->m_batchIdx = pairIndex;
					int bodyA = gpuCompoundPairs[pairIndex].x;
					int bodyB = gpuCompoundPairs[pairIndex].y;
					c->m_bodyAPtrAndSignBit = rigidBodies[bodyA].m_invMass == 0 ? -bodyA : bodyA;
					c->m_bodyBPtrAndSignBit = rigidBodies[bodyB].m_invMass == 0 ? -bodyB : bodyB;
					c->m_childIndexA = childShapeIndexA;
					c->m_childIndexB = childShapeIndexB;
					for (int j = 0; j < nReducedContacts; j++)
					{
						c->m_worldPosB[j] = pointsIn[contactIdx[j]];
					}
					GET_NPOINTS(*c) = nReducedContacts;
				}
			}  //		if (numContactsOut>0)
		}      //		if (gpuHasCompoundSepNormalsOut[i])
	}          //	if (i<numCompoundPairs)
}

//	A grid-stride loop over the device count gCount (at most numCompoundPairs, the
//	buffers' capacity), so that the launch width needs no count from the host.
//	The clipped faces are in scratch (two buffers of vertexCapacity vertices for each
//	thread of the launch, interleaved), not on the stack: 64 vertices there took 5.6 KB
//	a thread, and the driver reserves a kernel's stack for every thread the GPU can run
//	(1.2 GB more on an RTX 5090), from its first launch on.
__global__ void clipCompoundsHullHullKernelImpl(
	const b4_cuInt4* gpuCompoundPairs, const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
	const b4_cuConvexPolyhedronData_t* convexShapes, const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges,
	const b4_cuGpuFace_t* faces, const int* indices, const b4_cuGpuChildShape_t* gpuChildShapes,
	const b4_cuFloat4* gpuCompoundSepNormalsOut, const int* gpuHasCompoundSepNormalsOut,
	struct b4_cuContact4Data* __restrict__ globalContactsOut, volatile int* nGlobalContactsOut, int numCompoundPairs,
	int maxContactCapacity, const int* gCount, b4_cuFloat4* scratchB1, b4_cuFloat4* scratchB2, int vertexCapacity)
{
	const int n = gCount ? min(*gCount, numCompoundPairs) : numCompoundPairs;
	const int threads = gridDim.x * blockDim.x;
	const b4_cuStridedFloat4 b1 = {scratchB1 + get_global_id(0), threads};
	const b4_cuStridedFloat4 b2 = {scratchB2 + get_global_id(0), threads};
	for (int i = get_global_id(0); i < n; i += threads)
		clipCompoundsHullHullKernelOne(i, gpuCompoundPairs, rigidBodies, collidables, convexShapes, vertices, uniqueEdges, faces, indices, gpuChildShapes, gpuCompoundSepNormalsOut, gpuHasCompoundSepNormalsOut, globalContactsOut, nGlobalContactsOut, numCompoundPairs, maxContactCapacity, b1, b2, vertexCapacity);
}

__global__ void sphereSphereCollisionKernelImpl(const b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
												const b4_cuCollidable_t* collidables, const b4_cuFloat4* separatingNormals,
												const int* hasSeparatingAxis,
												struct b4_cuContact4Data* __restrict__ globalContactsOut,
												volatile int* nGlobalContactsOut, int contactCapacity, int numPairs)
{
	int i = get_global_id(0);
	int pairIndex = i;

	if (i < numPairs)
	{
		int bodyIndexA = pairs[i].x;
		int bodyIndexB = pairs[i].y;

		int collidableIndexA = rigidBodies[bodyIndexA].m_collidableIdx;
		int collidableIndexB = rigidBodies[bodyIndexB].m_collidableIdx;

		if (collidables[collidableIndexA].m_shapeType == B4_CU_SHAPE_SPHERE &&
			collidables[collidableIndexB].m_shapeType == B4_CU_SHAPE_SPHERE)
		{
			//sphere-sphere
			float radiusA = collidables[collidableIndexA].m_radius;
			float radiusB = collidables[collidableIndexB].m_radius;
			b4_cuFloat4 posA = rigidBodies[bodyIndexA].m_pos;
			b4_cuFloat4 posB = rigidBodies[bodyIndexB].m_pos;

			b4_cuFloat4 diff = posA - posB;
			float len = length(diff);

			///iff distance positive, don't generate a new contact
			if (len <= (radiusA + radiusB))
			{
				///distance (negative means penetration)
				float dist = len - (radiusA + radiusB);
				b4_cuFloat4 normalOnSurfaceB = b4_cuMakeFloat4(1.f, 0.f, 0.f, 0.f);
				if (len > 0.00001)
				{
					normalOnSurfaceB = diff / len;
				}
				b4_cuFloat4 contactPosB = posB + normalOnSurfaceB * radiusB;
				contactPosB.w = dist;

				int dstIdx;
				AppendInc((int*)nGlobalContactsOut, dstIdx);
				if (dstIdx < contactCapacity)
				{
					struct b4_cuContact4Data* c = &globalContactsOut[dstIdx];
					c->m_worldNormalOnB = -normalOnSurfaceB;
					c->m_restituitionCoeffCmp = (0.f * 0xffff);
					c->m_frictionCoeffCmp = (0.7f * 0xffff);
					c->m_batchIdx = pairIndex;
					int bodyA = pairs[pairIndex].x;
					int bodyB = pairs[pairIndex].y;
					c->m_bodyAPtrAndSignBit = rigidBodies[bodyA].m_invMass == 0 ? -bodyA : bodyA;
					c->m_bodyBPtrAndSignBit = rigidBodies[bodyB].m_invMass == 0 ? -bodyB : bodyB;
					c->m_worldPosB[0] = contactPosB;
					c->m_childIndexA = -1;
					c->m_childIndexB = -1;

					GET_NPOINTS(*c) = 1;
				}  //if (dstIdx < numPairs)
			}      //if ( len <= (radiusA+radiusB))
		}          //B4_CU_SHAPE_SPHERE B4_CU_SHAPE_SPHERE
	}              //if (i<numPairs)
}

__global__ void clipHullHullConcaveConvexKernelImpl(
	b4_cuInt4* concavePairsIn, const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
	const b4_cuConvexPolyhedronData_t* convexShapes, const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges,
	const b4_cuGpuFace_t* faces, const int* indices, const b4_cuGpuChildShape_t* gpuChildShapes,
	const b4_cuFloat4* separatingNormals, struct b4_cuContact4Data* __restrict__ globalContactsOut,
	volatile int* nGlobalContactsOut, int contactCapacity, int numConcavePairs)
{
	int i = get_global_id(0);
	int pairIndex = i;

	b4_cuFloat4 worldVertsB1[64];
	b4_cuFloat4 worldVertsB2[64];
	int capacityWorldVerts = 64;

	b4_cuFloat4 localContactsOut[64];
	int localContactCapacity = 64;

	float minDist = -1e30f;
	float maxDist = 0.02f;

	if (i < numConcavePairs)
	{
		//negative value means that the pair is invalid
		if (concavePairsIn[i].w < 0)
			return;

		int bodyIndexA = concavePairsIn[i].x;
		int bodyIndexB = concavePairsIn[i].y;
		int f = concavePairsIn[i].z;
		int childShapeIndexA = f;

		int collidableIndexA = rigidBodies[bodyIndexA].m_collidableIdx;
		int collidableIndexB = rigidBodies[bodyIndexB].m_collidableIdx;

		int shapeIndexA = collidables[collidableIndexA].m_shapeIndex;
		int shapeIndexB = collidables[collidableIndexB].m_shapeIndex;

		bool overlap = false;

		b4_cuConvexPolyhedronData_t convexPolyhedronA;

		//add 3 vertices of the triangle
		convexPolyhedronA.m_numVertices = 3;
		convexPolyhedronA.m_vertexOffset = 0;
		b4_cuFloat4 localCenter = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);

		b4_cuGpuFace_t face = faces[convexShapes[shapeIndexA].m_faceOffset + f];

		b4_cuFloat4 verticesA[3];
		for (int j = 0; j < 3; j++)
		{
			int index = indices[face.m_indexOffset + j];
			b4_cuFloat4 vert = vertices[convexShapes[shapeIndexA].m_vertexOffset + index];
			verticesA[j] = vert;
			localCenter += vert;
		}

		float dmin = FLT_MAX;

		int localCC = 0;

		//a triangle has 3 unique edges
		convexPolyhedronA.m_numUniqueEdges = 3;
		convexPolyhedronA.m_uniqueEdgesOffset = 0;
		b4_cuFloat4 uniqueEdgesA[3];

		uniqueEdgesA[0] = (verticesA[1] - verticesA[0]);
		uniqueEdgesA[1] = (verticesA[2] - verticesA[1]);
		uniqueEdgesA[2] = (verticesA[0] - verticesA[2]);

		convexPolyhedronA.m_faceOffset = 0;

		b4_cuFloat4 normal = b4_cuMakeFloat4(face.m_plane.x, face.m_plane.y, face.m_plane.z, 0.f);

		b4_cuGpuFace_t facesA[TRIANGLE_NUM_CONVEX_FACES];
		int indicesA[3 + 3 + 2 + 2 + 2];
		int curUsedIndices = 0;
		int fidx = 0;

		//front size of triangle
		{
			facesA[fidx].m_indexOffset = curUsedIndices;
			indicesA[0] = 0;
			indicesA[1] = 1;
			indicesA[2] = 2;
			curUsedIndices += 3;
			float c = face.m_plane.w;
			facesA[fidx].m_plane.x = normal.x;
			facesA[fidx].m_plane.y = normal.y;
			facesA[fidx].m_plane.z = normal.z;
			facesA[fidx].m_plane.w = c;
			facesA[fidx].m_numIndices = 3;
		}
		fidx++;
		//back size of triangle
		{
			facesA[fidx].m_indexOffset = curUsedIndices;
			indicesA[3] = 2;
			indicesA[4] = 1;
			indicesA[5] = 0;
			curUsedIndices += 3;
			float c = dot3F4(normal, verticesA[0]);
			float c1 = -face.m_plane.w;
			facesA[fidx].m_plane.x = -normal.x;
			facesA[fidx].m_plane.y = -normal.y;
			facesA[fidx].m_plane.z = -normal.z;
			facesA[fidx].m_plane.w = c;
			facesA[fidx].m_numIndices = 3;
		}
		fidx++;

		bool addEdgePlanes = true;
		if (addEdgePlanes)
		{
			int numVertices = 3;
			int prevVertex = numVertices - 1;
			for (int j = 0; j < numVertices; j++)
			{
				b4_cuFloat4 v0 = verticesA[j];
				b4_cuFloat4 v1 = verticesA[prevVertex];

				b4_cuFloat4 edgeNormal = normalize(cross(normal, v1 - v0));
				float c = -dot3F4(edgeNormal, v0);

				facesA[fidx].m_numIndices = 2;
				facesA[fidx].m_indexOffset = curUsedIndices;
				indicesA[curUsedIndices++] = j;
				indicesA[curUsedIndices++] = prevVertex;

				facesA[fidx].m_plane.x = edgeNormal.x;
				facesA[fidx].m_plane.y = edgeNormal.y;
				facesA[fidx].m_plane.z = edgeNormal.z;
				facesA[fidx].m_plane.w = c;
				fidx++;
				prevVertex = j;
			}
		}
		convexPolyhedronA.m_numFaces = TRIANGLE_NUM_CONVEX_FACES;
		convexPolyhedronA.m_localCenter = localCenter * (1.f / 3.f);

		b4_cuFloat4 posA = rigidBodies[bodyIndexA].m_pos;
		posA.w = 0.f;
		b4_cuFloat4 posB = rigidBodies[bodyIndexB].m_pos;
		posB.w = 0.f;
		b4_cuFloat4 ornA = rigidBodies[bodyIndexA].m_quat;
		b4_cuFloat4 ornB = rigidBodies[bodyIndexB].m_quat;

		b4_cuFloat4 sepAxis = separatingNormals[i];

		int shapeTypeB = collidables[collidableIndexB].m_shapeType;
		int childShapeIndexB = -1;
		if (shapeTypeB == B4_CU_SHAPE_COMPOUND_OF_CONVEX_HULLS)
		{
			///////////////////
			///compound shape support

			childShapeIndexB = concavePairsIn[pairIndex].w;
			int childColIndexB = gpuChildShapes[childShapeIndexB].m_shapeIndex;
			shapeIndexB = collidables[childColIndexB].m_shapeIndex;
			b4_cuFloat4 childPosB = gpuChildShapes[childShapeIndexB].m_childPosition;
			b4_cuFloat4 childOrnB = gpuChildShapes[childShapeIndexB].m_childOrientation;
			b4_cuFloat4 newPosB = transform(&childPosB, &posB, &ornB);
			b4_cuFloat4 newOrnB = qtMul(ornB, childOrnB);
			posB = newPosB;
			ornB = newOrnB;
		}

		//	The .cl passes `&verticesA` etc, relying on OpenCL's permissive
		//	pointer conversion; in C++ the arrays decay directly.
		int numLocalContactsOut = clipHullAgainstHullLocalA(
			sepAxis, &convexPolyhedronA, &convexShapes[shapeIndexB], posA, ornA, posB, ornB, worldVertsB1,
			worldVertsB2, capacityWorldVerts, minDist, maxDist, verticesA, facesA, indicesA, vertices, faces,
			indices, localContactsOut, localContactCapacity);

		if (numLocalContactsOut > 0)
		{
			b4_cuFloat4 normal2 = -separatingNormals[i];
			int nPoints = numLocalContactsOut;
			b4_cuFloat4* pointsIn = localContactsOut;
			int contactIdx[4];

			contactIdx[0] = -1;
			contactIdx[1] = -1;
			contactIdx[2] = -1;
			contactIdx[3] = -1;

			int nReducedContacts = extractManifoldSequential(pointsIn, nPoints, normal2, contactIdx);

			int dstIdx;
			AppendInc((int*)nGlobalContactsOut, dstIdx);
			if (dstIdx < contactCapacity)
			{
				struct b4_cuContact4Data* c = globalContactsOut + dstIdx;
				c->m_worldNormalOnB = -normal2;
				c->m_restituitionCoeffCmp = (0.f * 0xffff);
				c->m_frictionCoeffCmp = (0.7f * 0xffff);
				c->m_batchIdx = pairIndex;
				int bodyA = concavePairsIn[pairIndex].x;
				int bodyB = concavePairsIn[pairIndex].y;
				c->m_bodyAPtrAndSignBit = rigidBodies[bodyA].m_invMass == 0 ? -bodyA : bodyA;
				c->m_bodyBPtrAndSignBit = rigidBodies[bodyB].m_invMass == 0 ? -bodyB : bodyB;
				c->m_childIndexA = childShapeIndexA;
				c->m_childIndexB = childShapeIndexB;
				for (int j = 0; j < nReducedContacts; j++)
				{
					c->m_worldPosB[j] = pointsIn[contactIdx[j]];
				}
				GET_NPOINTS(*c) = nReducedContacts;
			}
		}  //		if (numContactsOut>0)
	}      //	if (i<numPairs)
}

__device__ int findClippingFaces(const b4_cuFloat4 separatingNormal, const b4_cuConvexPolyhedronData_t* hullA,
								 const b4_cuConvexPolyhedronData_t* hullB, const b4_cuFloat4 posA, const Quaternion ornA,
								 const b4_cuFloat4 posB, const Quaternion ornB, b4_cuFloat4* worldVertsA1,
								 b4_cuFloat4* worldNormalsA1, b4_cuFloat4* worldVertsB1, int capacityWorldVerts,
								 const float minDist, float maxDist, const b4_cuFloat4* vertices,
								 const b4_cuGpuFace_t* faces, const int* indices, b4_cuInt4* clippingFaces, int pairIndex,
								 b4_cuFloat4* normalOut)
{
	int numContactsOut = 0;
	int numWorldVertsB1 = 0;

	if (b4_cuClipBox3dEnabled())
	{
		//	Box3D's contact feature (b4_cuChooseClipFeature): the reference face of A or of B (flagged
		//	B4_CLIP_HULL_REFERENCE: clipFacesAndFindContactsKernel then moves the points onto it), or an edge pair's point
		const b4_cuClipFeature f = b4_cuChooseClipFeature(separatingNormal, hullA, posA, ornA, hullB, posB, ornB,
														  vertices, faces, indices);
		*normalOut = f.normal;
		b4_cuFloat4* refPolygon = &worldVertsA1[pairIndex * capacityWorldVerts];
		b4_cuFloat4* incPolygon = &worldVertsB1[pairIndex * capacityWorldVerts];
		b4_cuFloat4 refNormal = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		int nr = 0, ni = 0;
		//	(the reference polygon leaves worldVertsA1's last two slots to the fallback point and axis)
		b4_cuClipFeatureFaces(f, hullA, posA, ornA, hullB, posB, ornB, vertices, faces, indices, refPolygon, &nr,
							  &refNormal, incPolygon, &ni, capacityWorldVerts - 2);
		//	(its w: the face's separation, for clipFacesAndFindContactsKernel's choice of the edge pair's point)
		refNormal.w = f.faceSeparation;
		worldNormalsA1[pairIndex] = refNormal;
		const bool refIsB = f.kind == B4_CLIP_FEATURE_FACE_B;
		const int x = nr > 0 ? (refIsB ? (f.faceB | B4_CLIP_HULL_REFERENCE) : f.faceA) : -1;
		int y = refIsB ? f.faceA : f.faceB;
		if (y >= 0 && f.hasEdgePoint && capacityWorldVerts >= 4)
		{
			refPolygon[capacityWorldVerts - 1] = f.edgePoint;
			b4_cuFloat4 axis = separatingNormal;
			axis.w = f.slop;
			refPolygon[capacityWorldVerts - 2] = axis;
			y |= B4_CLIP_EDGE_CANDIDATE;
		}
		clippingFaces[pairIndex] = b4_cuMakeInt4(x, y, nr, ni);
		return 0;
	}

	int closestFaceB = -1;
	float dmax = -FLT_MAX;

	{
		for (int face = 0; face < hullB->m_numFaces; face++)
		{
			const b4_cuFloat4 Normal =
				b4_cuMakeFloat4(faces[hullB->m_faceOffset + face].m_plane.x, faces[hullB->m_faceOffset + face].m_plane.y,
							 faces[hullB->m_faceOffset + face].m_plane.z, 0.f);
			const b4_cuFloat4 WorldNormal = qtRotate(ornB, Normal);
			float d = dot3F4(WorldNormal, separatingNormal);
			if (d > dmax)
			{
				dmax = d;
				closestFaceB = face;
			}
		}
	}

	{
		const b4_cuGpuFace_t polyB = faces[hullB->m_faceOffset + closestFaceB];
		const int numVertices = min(polyB.m_numIndices, capacityWorldVerts);
		for (int e0 = 0; e0 < numVertices; e0++)
		{
			const b4_cuFloat4 b = vertices[hullB->m_vertexOffset + indices[polyB.m_indexOffset + e0]];
			worldVertsB1[pairIndex * capacityWorldVerts + numWorldVertsB1++] = transform(&b, &posB, &ornB);
		}
	}

	int closestFaceA = -1;
	{
		float dmin = FLT_MAX;
		for (int face = 0; face < hullA->m_numFaces; face++)
		{
			const b4_cuFloat4 Normal =
				b4_cuMakeFloat4(faces[hullA->m_faceOffset + face].m_plane.x, faces[hullA->m_faceOffset + face].m_plane.y,
							 faces[hullA->m_faceOffset + face].m_plane.z, 0.f);
			const b4_cuFloat4 faceANormalWS = qtRotate(ornA, Normal);

			float d = dot3F4(faceANormalWS, separatingNormal);
			if (d < dmin)
			{
				dmin = d;
				closestFaceA = face;
				worldNormalsA1[pairIndex] = faceANormalWS;
			}
		}
	}

	int numVerticesA = min(faces[hullA->m_faceOffset + closestFaceA].m_numIndices, capacityWorldVerts);
	for (int e0 = 0; e0 < numVerticesA; e0++)
	{
		const b4_cuFloat4 a =
			vertices[hullA->m_vertexOffset + indices[faces[hullA->m_faceOffset + closestFaceA].m_indexOffset + e0]];
		worldVertsA1[pairIndex * capacityWorldVerts + e0] = transform(&a, &posA, &ornA);
	}

	clippingFaces[pairIndex].x = closestFaceA;
	clippingFaces[pairIndex].y = closestFaceB;
	clippingFaces[pairIndex].z = numVerticesA;
	clippingFaces[pairIndex].w = numWorldVertsB1;

	return numContactsOut;
}

__global__ void findClippingFacesKernelImpl(const b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
											const b4_cuCollidable_t* collidables,
											const b4_cuConvexPolyhedronData_t* convexShapes, const b4_cuFloat4* vertices,
											const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces,
											const int* indices, const b4_cuFloat4* separatingNormals,
											const int* hasSeparatingAxis, b4_cuInt4* clippingFacesOut,
											b4_cuFloat4* worldVertsA1, b4_cuFloat4* worldNormalsA1, b4_cuFloat4* worldVertsB1,
											int capacityWorldVerts, int numPairs, const int* gNumPairs)
{
	//	Launch grids are sized from a reserved capacity so they stay fixed
	//	across steps (a CUDA graph bakes them in); the real count comes from
	//	device memory. See b4_CudaGraphRegionCUDA.
	if (gNumPairs)
		numPairs = *gNumPairs;

	int i = get_global_id(0);
	int pairIndex = i;

	float minDist = -1e30f;
	float maxDist = 0.02f;

	if (i < numPairs)
	{
		if (hasSeparatingAxis[i] == 1)
		{
			int bodyIndexA = pairs[i].x;
			int bodyIndexB = pairs[i].y;

			int collidableIndexA = rigidBodies[bodyIndexA].m_collidableIdx;
			int collidableIndexB = rigidBodies[bodyIndexB].m_collidableIdx;

			int shapeIndexA = collidables[collidableIndexA].m_shapeIndex;
			int shapeIndexB = collidables[collidableIndexB].m_shapeIndex;

			int numLocalContactsOut = findClippingFaces(
				separatingNormals[i], &convexShapes[shapeIndexA], &convexShapes[shapeIndexB],
				rigidBodies[bodyIndexA].m_pos, rigidBodies[bodyIndexA].m_quat, rigidBodies[bodyIndexB].m_pos,
				rigidBodies[bodyIndexB].m_quat, worldVertsA1, worldNormalsA1, worldVertsB1, capacityWorldVerts,
				minDist, maxDist, vertices, faces, indices, clippingFacesOut, i,
				const_cast<b4_cuFloat4*>(&separatingNormals[i]));
		}  //		if (hasSeparatingAxis[i])
	}      //	if (i<numPairs)
}

__global__ void clipFacesAndFindContactsKernelImpl(const b4_cuFloat4* separatingNormals, const int* hasSeparatingAxis,
												   b4_cuInt4* clippingFacesOut, b4_cuFloat4* worldVertsA1,
												   b4_cuFloat4* worldNormalsA1, b4_cuFloat4* worldVertsB1,
												   b4_cuFloat4* worldVertsB2, int vertexFaceCapacity, int numPairs,
												   int debugMode, const int* gNumPairs)
{
	//	Launch grids are sized from a reserved capacity so they stay fixed
	//	across steps (a CUDA graph bakes them in); the real count comes from
	//	device memory. See b4_CudaGraphRegionCUDA.
	if (gNumPairs)
		numPairs = *gNumPairs;

	int i = get_global_id(0);
	int pairIndex = i;

	float minDist = -1e30f;
	float maxDist = 0.02f;

	if (i < numPairs)
	{
		if (hasSeparatingAxis[i] == 1)
		{
			int numLocalContactsOut = 0;

			int capacityWorldVertsB2 = vertexFaceCapacity;

			const b4_cuInt4 clipRecord = clippingFacesOut[pairIndex];

			b4_cuFloat4* pVtxIn = &worldVertsB1[pairIndex * capacityWorldVertsB2];
			b4_cuFloat4* pVtxOut = &worldVertsB2[pairIndex * capacityWorldVertsB2];

			{
				b4_cuInt4* clippingFaces = clippingFacesOut;

				int closestFaceA = clippingFaces[pairIndex].x;
				int closestFaceB = clippingFaces[pairIndex].y;
				int numVertsInA = clippingFaces[pairIndex].z;
				int numVertsInB = clippingFaces[pairIndex].w;

				int numVertsOut = 0;
				//	findClippingFaces (b4_SatCUDA.cu) flags an edge contact whose reference face is B's.
				const bool hullReference = (closestFaceA & B4_CLIP_HULL_REFERENCE) != 0;

				if (closestFaceA >= 0)
				{
					// clip polygon to back of planes of all faces of hull A that are adjacent to witness face

					for (int e0 = 0; e0 < numVertsInA; e0++)
					{
						const b4_cuFloat4 aw = worldVertsA1[pairIndex * capacityWorldVertsB2 + e0];
						const b4_cuFloat4 bw =
							worldVertsA1[pairIndex * capacityWorldVertsB2 + ((e0 + 1) % numVertsInA)];
						const b4_cuFloat4 WorldEdge0 = aw - bw;
						b4_cuFloat4 worldPlaneAnormal1 = worldNormalsA1[pairIndex];
						b4_cuFloat4 planeNormalWS1 = -cross3(WorldEdge0, worldPlaneAnormal1);
						b4_cuFloat4 worldA1 = aw;
						float planeEqWS1 = -dot3F4(worldA1, planeNormalWS1);
						b4_cuFloat4 planeNormalWS = planeNormalWS1;
						float planeEqWS = planeEqWS1;
						numVertsOut = clipFaceGlobal(pVtxIn, numVertsInB, planeNormalWS, planeEqWS, pVtxOut,
													 capacityWorldVertsB2);
						b4_cuFloat4* tmp = pVtxOut;
						pVtxOut = pVtxIn;
						pVtxIn = tmp;
						numVertsInB = numVertsOut;
						numVertsOut = 0;
					}

					b4_cuFloat4 planeNormalWS = worldNormalsA1[pairIndex];
					float planeEqWS = -dot3F4(planeNormalWS, worldVertsA1[pairIndex * capacityWorldVertsB2]);

					for (int j = 0; j < numVertsInB; j++)
					{
						float depth = dot3F4(planeNormalWS, pVtxIn[j]) + planeEqWS;
						if (depth <= minDist)
						{
							depth = minDist;
						}

						if (depth <= maxDist)
						{
							b4_cuFloat4 pointInWorld = pVtxIn[j];
							//	Clipped against B's face, the points lie on the triangle; the
							//	contact's points belong on B, depth along the reference normal.
							if (hullReference)
								pointInWorld = pointInWorld - planeNormalWS * depth;
							pVtxOut[numLocalContactsOut++] =
								b4_cuMakeFloat4(pointInWorld.x, pointInWorld.y, pointInWorld.z, depth);
						}
					}
				}
				clippingFaces[pairIndex].w = numLocalContactsOut;
			}

			for (int j = 0; j < numLocalContactsOut; j++)
				pVtxIn[j] = pVtxOut[j];

			//	(Box3D, b4_cuUseEdgePoint) the edge pair's point in place of the face contact: an empty one, or one the
			//	edge pair's axis separates by more than a slop
			if (clipRecord.y >= 0 && (clipRecord.y & B4_CLIP_EDGE_CANDIDATE))
			{
				const int last = pairIndex * capacityWorldVertsB2 + capacityWorldVertsB2 - 1;
				const b4_cuFloat4 edgePoint = worldVertsA1[last], axis = worldVertsA1[last - 1];
				float clipSeparation = FLT_MAX;
				for (int j = 0; j < numLocalContactsOut; j++)
					clipSeparation = fminf(clipSeparation, worldVertsB2[pairIndex * capacityWorldVertsB2 + j].w);
				const float faceSeparation = worldNormalsA1[pairIndex].w;
				if ((edgePoint.w > 0.f && faceSeparation <= 0.f) ||
					(edgePoint.w > faceSeparation + axis.w) ||
					(numLocalContactsOut == 0 && edgePoint.w > faceSeparation) ||
					(numLocalContactsOut > 0 && edgePoint.w > clipSeparation + axis.w))
				{
					worldVertsB2[pairIndex * capacityWorldVertsB2] = edgePoint;
					b4_cuFloat4 normal = axis;
					normal.w = 0.f;
					const_cast<b4_cuFloat4*>(separatingNormals)[pairIndex] = normal;
					clippingFacesOut[pairIndex].w = 1;
				}
			}
		}  //		if (hasSeparatingAxis[i])
	}      //	if (i<numPairs)
}

__global__ void newContactReductionKernelImpl(b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
											  const b4_cuFloat4* separatingNormals, const int* hasSeparatingAxis,
											  struct b4_cuContact4Data* globalContactsOut, b4_cuInt4* clippingFaces,
											  b4_cuFloat4* worldVertsB2, volatile int* nGlobalContactsOut,
											  int vertexFaceCapacity, int contactCapacity, int numPairs, const int* gNumPairs)
{
	//	Launch grids are sized from a reserved capacity so they stay fixed
	//	across steps (a CUDA graph bakes them in); the real count comes from
	//	device memory. See b4_CudaGraphRegionCUDA.
	if (gNumPairs)
		numPairs = *gNumPairs;

	int i = get_global_id(0);
	int pairIndex = i;

	b4_cuInt4 contactIdx;
	contactIdx = b4_cuMakeInt4(0, 1, 2, 3);

	if (i < numPairs)
	{
		if (hasSeparatingAxis[i])
		{
			int nPoints = clippingFaces[pairIndex].w;

			if (nPoints > 0)
			{
				b4_cuFloat4* pointsIn = &worldVertsB2[pairIndex * vertexFaceCapacity];
				b4_cuFloat4 normal = -separatingNormals[i];

				int nReducedContacts = extractManifoldSequentialGlobal(pointsIn, nPoints, normal, &contactIdx);

				int slotIndex = pairs[pairIndex].z;
				//	A concave pair (findConcaveSeparatingAxisKernel) has -2 - its triangle in z, and the compound
				//	child of B (0 for a plain hull) in w.
				const int triangle = slotIndex <= -2 ? -2 - slotIndex : -1;
				const int childB = triangle >= 0 ? pairs[pairIndex].w : -1;
				if (triangle >= 0)
					slotIndex = -1;

				int dstIdx = slotIndex;

				if (dstIdx < 0)
				{
					AppendInc((int*)nGlobalContactsOut, dstIdx);
				}

				if (dstIdx < contactCapacity)
				{
					struct b4_cuContact4Data* c = &globalContactsOut[dstIdx];
					c->m_worldNormalOnB = -normal;
					c->m_restituitionCoeffCmp = (0.f * 0xffff);
					c->m_frictionCoeffCmp = (0.7f * 0xffff);
					c->m_batchIdx = pairIndex;
					int bodyA = pairs[pairIndex].x;
					int bodyB = pairs[pairIndex].y;

					pairs[pairIndex].w = dstIdx;

					c->m_bodyAPtrAndSignBit = rigidBodies[bodyA].m_invMass == 0 ? -bodyA : bodyA;
					c->m_bodyBPtrAndSignBit = rigidBodies[bodyB].m_invMass == 0 ? -bodyB : bodyB;
					c->m_childIndexA = triangle;
					c->m_childIndexB = childB;

					switch (nReducedContacts)
					{
						case 4:
							c->m_worldPosB[3] = pointsIn[contactIdx.w];
						case 3:
							c->m_worldPosB[2] = pointsIn[contactIdx.z];
						case 2:
							c->m_worldPosB[1] = pointsIn[contactIdx.y];
						case 1:
							c->m_worldPosB[0] = pointsIn[contactIdx.x];
						default:
						{
						}
					};

					GET_NPOINTS(*c) = nReducedContacts;
				}
			}  //		if (numContactsOut>0)
		}      //		if (hasSeparatingAxis[i])
	}          //	if (i<numPairs)
}

}  // namespace

void extractManifoldAndAddContactKernel(int blocks, int blockSize, const b4_cuInt4* pairs,
										const b4_cuRigidBodyData_t* rigidBodies, const b4_cuFloat4* closestPointsWorld,
										const b4_cuFloat4* separatingNormalsWorld, const int* contactCounts,
										const int* contactOffsets, struct b4_cuContact4Data* contactsOut,
										int* nContactsOut, int contactCapacity, int numPairs, int pairIndex,
										cudaStream_t stream)
{
	B4_LAUNCH(extractManifoldAndAddContactKernelImpl, blocks, blockSize, 0, stream)(
		pairs, rigidBodies, closestPointsWorld, separatingNormalsWorld, contactCounts, contactOffsets, contactsOut,
		nContactsOut, contactCapacity, numPairs, pairIndex);
}

void clipHullHullKernel(int blocks, int blockSize, b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
						const b4_cuCollidable_t* collidables, const b4_cuConvexPolyhedronData_t* convexShapes,
						const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces,
						const int* indices, const b4_cuFloat4* separatingNormals, const int* hasSeparatingAxis,
						struct b4_cuContact4Data* globalContactsOut, int* nGlobalContactsOut, int numPairs,
						int contactCapacity, cudaStream_t stream)
{
	B4_LAUNCH(clipHullHullKernelImpl, blocks, blockSize, 0, stream)(
		pairs, rigidBodies, collidables, convexShapes, vertices, uniqueEdges, faces, indices, separatingNormals,
		hasSeparatingAxis, globalContactsOut, nGlobalContactsOut, numPairs, contactCapacity);
}

void clipCompoundsHullHullKernel(int blocks, int blockSize, const b4_cuInt4* gpuCompoundPairs,
								 const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
								 const b4_cuConvexPolyhedronData_t* convexShapes, const b4_cuFloat4* vertices,
								 const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces, const int* indices,
								 const b4_cuGpuChildShape_t* gpuChildShapes, const b4_cuFloat4* gpuCompoundSepNormalsOut,
								 const int* gpuHasCompoundSepNormalsOut, struct b4_cuContact4Data* globalContactsOut,
								 int* nGlobalContactsOut, int numCompoundPairs, int maxContactCapacity,
								 b4_cuFloat4* scratchB1, b4_cuFloat4* scratchB2, cudaStream_t stream, const int* gCount,
								 int vertexCapacity)
{
#ifdef B4_CPU
	blocks = mmpCpuBlocksFor(blocks, blockSize, gCount, numCompoundPairs);  // (cpu/b4_CpuLaunchClamp.h)
	if (blocks <= 0)
		return;
	B4_CPU_THREAD_LIMIT(mmpCpuItems(gCount, numCompoundPairs));
#endif
	B4_LAUNCH(clipCompoundsHullHullKernelImpl, blocks, blockSize, 0, stream)(
		gpuCompoundPairs, rigidBodies, collidables, convexShapes, vertices, uniqueEdges, faces, indices,
		gpuChildShapes, gpuCompoundSepNormalsOut, gpuHasCompoundSepNormalsOut, globalContactsOut,
		nGlobalContactsOut, numCompoundPairs, maxContactCapacity, gCount, scratchB1, scratchB2, vertexCapacity);
}

void sphereSphereCollisionKernel(int blocks, int blockSize, const b4_cuInt4* pairs,
								 const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
								 const b4_cuFloat4* separatingNormals, const int* hasSeparatingAxis,
								 struct b4_cuContact4Data* globalContactsOut, int* nGlobalContactsOut,
								 int contactCapacity, int numPairs, cudaStream_t stream)
{
	B4_LAUNCH(sphereSphereCollisionKernelImpl, blocks, blockSize, 0, stream)(
		pairs, rigidBodies, collidables, separatingNormals, hasSeparatingAxis, globalContactsOut,
		nGlobalContactsOut, contactCapacity, numPairs);
}

void clipHullHullConcaveConvexKernel(int blocks, int blockSize, b4_cuInt4* concavePairsIn,
									 const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
									 const b4_cuConvexPolyhedronData_t* convexShapes, const b4_cuFloat4* vertices,
									 const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces, const int* indices,
									 const b4_cuGpuChildShape_t* gpuChildShapes, const b4_cuFloat4* separatingNormals,
									 struct b4_cuContact4Data* globalContactsOut, int* nGlobalContactsOut,
									 int contactCapacity, int numConcavePairs, cudaStream_t stream)
{
	B4_LAUNCH(clipHullHullConcaveConvexKernelImpl, blocks, blockSize, 0, stream)(
		concavePairsIn, rigidBodies, collidables, convexShapes, vertices, uniqueEdges, faces, indices,
		gpuChildShapes, separatingNormals, globalContactsOut, nGlobalContactsOut, contactCapacity, numConcavePairs);
}

void findClippingFacesKernel(int blocks, int blockSize, const b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
							 const b4_cuCollidable_t* collidables, const b4_cuConvexPolyhedronData_t* convexShapes,
							 const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces,
							 const int* indices, const b4_cuFloat4* separatingNormals, const int* hasSeparatingAxis,
							 b4_cuInt4* clippingFacesOut, b4_cuFloat4* worldVertsA1, b4_cuFloat4* worldNormalsA1,
							 b4_cuFloat4* worldVertsB1, int capacityWorldVerts, int numPairs, cudaStream_t stream, const int* gNumPairs)
{
	B4_LAUNCH(findClippingFacesKernelImpl, blocks, blockSize, 0, stream)(
		pairs, rigidBodies, collidables, convexShapes, vertices, uniqueEdges, faces, indices, separatingNormals,
		hasSeparatingAxis, clippingFacesOut, worldVertsA1, worldNormalsA1, worldVertsB1, capacityWorldVerts,
		numPairs, gNumPairs);
}

void clipFacesAndFindContactsKernel(int blocks, int blockSize, const b4_cuFloat4* separatingNormals,
									const int* hasSeparatingAxis, b4_cuInt4* clippingFacesOut, b4_cuFloat4* worldVertsA1,
									b4_cuFloat4* worldNormalsA1, b4_cuFloat4* worldVertsB1, b4_cuFloat4* worldVertsB2,
									int vertexFaceCapacity, int numPairs, int debugMode, cudaStream_t stream, const int* gNumPairs)
{
	B4_LAUNCH(clipFacesAndFindContactsKernelImpl, blocks, blockSize, 0, stream)(
		separatingNormals, hasSeparatingAxis, clippingFacesOut, worldVertsA1, worldNormalsA1, worldVertsB1,
		worldVertsB2, vertexFaceCapacity, numPairs, debugMode, gNumPairs);
}

void newContactReductionKernel(int blocks, int blockSize, b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
							   const b4_cuFloat4* separatingNormals, const int* hasSeparatingAxis,
							   struct b4_cuContact4Data* globalContactsOut, b4_cuInt4* clippingFaces,
							   b4_cuFloat4* worldVertsB2, int* nGlobalContactsOut, int vertexFaceCapacity,
							   int contactCapacity, int numPairs, cudaStream_t stream, const int* gNumPairs)
{
	B4_LAUNCH(newContactReductionKernelImpl, blocks, blockSize, 0, stream)(
		pairs, rigidBodies, separatingNormals, hasSeparatingAxis, globalContactsOut, clippingFaces, worldVertsB2,
		nGlobalContactsOut, vertexFaceCapacity, contactCapacity, numPairs, gNumPairs);
}

#ifdef B4_CPU
namespace
{
//	--- hullHullContactsCpu: the CPU backend's hull-hull pairs, a pair's stages one after another ---

struct Rotation
{
	float m[3][3];  //	rows
};

inline Rotation rotationOf(const Quaternion& q)
{
	const float x = q.x, y = q.y, z = q.z, w = q.w;
	const float xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z, wx = w * x, wy = w * y, wz = w * z;
	Rotation r;
	r.m[0][0] = 1.f - 2.f * (yy + zz), r.m[0][1] = 2.f * (xy - wz), r.m[0][2] = 2.f * (xz + wy);
	r.m[1][0] = 2.f * (xy + wz), r.m[1][1] = 1.f - 2.f * (xx + zz), r.m[1][2] = 2.f * (yz - wx);
	r.m[2][0] = 2.f * (xz - wy), r.m[2][1] = 2.f * (yz + wx), r.m[2][2] = 1.f - 2.f * (xx + yy);
	return r;
}

//	qtRotate(q, v), w = 0
inline b4_cuFloat4 rotate(const Rotation& r, const b4_cuFloat4& v)
{
	return b4_cuMakeFloat4(r.m[0][0] * v.x + r.m[0][1] * v.y + r.m[0][2] * v.z, r.m[1][0] * v.x + r.m[1][1] * v.y + r.m[1][2] * v.z,
							r.m[2][0] * v.x + r.m[2][1] * v.y + r.m[2][2] * v.z, 0.f);
}

//	transform(&v, &pos, &q): qtRotate(q, v) + pos
inline b4_cuFloat4 transformPoint(const Rotation& r, const b4_cuFloat4& pos, const b4_cuFloat4& v)
{
	return rotate(r, v) + pos;
}

//	A hull of a pair: its frame and its vertices in world space, eight at a time (x, y and z of eight vertices, the
//	last eight padded with the first vertex), so a projection on an axis is a few vector operations.
struct HullInWorld
{
	const b4_cuConvexPolyhedronData_t* hull;
	Rotation rotation;
	b4_cuFloat4 pos;  //	the body's position, w = 0 (as the SAT kernels)
	const float* soa;  //	per eight vertices: x[8], y[8], z[8]
	int blocks;        //	of eight vertices
};

void toWorld(HullInWorld& h, const b4_cuFloat4* vertices, b4_Array<float>& soa)
{
	const int n = h.hull->m_numVertices;
	h.blocks = (n + 7) / 8;
	soa.resizeNoInit((size_t)h.blocks * 24);
	const b4_cuFloat4* v = vertices + h.hull->m_vertexOffset;
	for (int i = 0; i < h.blocks * 8; i++)
	{
		const b4_cuFloat4 w = transformPoint(h.rotation, h.pos, v[i < n ? i : 0]);
		float* block = &soa[(size_t)(i / 8) * 24];
		block[i % 8] = w.x;
		block[8 + i % 8] = w.y;
		block[16 + i % 8] = w.z;
	}
	h.soa = soa.data();
}

//	Both hulls' extents along axis at once: their vertices' projections eight at a time, then the four reductions
//	together, as Box3D's wide support functions (portable AVX / NEON / SSE2 / scalar).
inline void project2(const HullInWorld& a, const HullInWorld& b, const b4_cuFloat4& axis, float& min0, float& max0,
					 float& min1, float& max1)
{
	using b4_cpu::Float8;
	using b4_cpu::loadu8;
	using b4_cpu::splat8;
	using b4_cpu::vmax8;
	using b4_cpu::vmin8;
	const Float8 ax = splat8(axis.x), ay = splat8(axis.y), az = splat8(axis.z);
	const auto extent = [&](const HullInWorld& h, Float8& mn, Float8& mx) {
		const float* v = h.soa;
		mn = loadu8(v) * ax + loadu8(v + 8) * ay + loadu8(v + 16) * az;
		mx = mn;
		for (int k = 1; k < h.blocks; k++)
		{
			const float* bk = v + (size_t)k * 24;
			const Float8 d = loadu8(bk) * ax + loadu8(bk + 8) * ay + loadu8(bk + 16) * az;
			mn = vmin8(d, mn);
			mx = vmax8(d, mx);
		}
	};
	Float8 mnA, mxA, mnB, mxB;
	extent(a, mnA, mxA);
	extent(b, mnB, mxB);
	b4_cpu::hminmaxPair8(mnA, mxA, mnB, mxB, min0, max0, min1, max1);
}

//	TestSepAxis: false if the hulls are further apart than margin along axis, else their overlap along it
inline bool overlapAlong(const HullInWorld& a, const HullInWorld& b, const b4_cuFloat4& axis, float margin, float& depth)
{
	float min0, max0, min1, max1;
	project2(a, b, axis, min0, max0, min1, max1);
	if (B4_CU_PROJECTIONS_APART(min0, max0, min1, max1, margin))
		return false;
	const float d0 = max0 - min1, d1 = max1 - min0;
	depth = d0 < d1 ? d0 : d1;
	return true;
}

//	findSeparatingAxis (b4_SatCUDA.cu): the face normals of f. A face whose normal is exactly the opposite of an
//	earlier face's (skip, bit i: a box's are three of its six) gives the same axis, extents and depth as that one
//	did, so it is left out: nothing it could change.
//	(bestFace: the face of f that separates the hulls when it returns false, else the one that took dmin)
bool faceAxes(const HullInWorld& f, const HullInWorld& g, const b4_cuGpuFace_t* faces, uint64_t skip,
			  const b4_cuFloat4& deltaC2, float margin, b4_cuFloat4& sep, float& dmin, int& bestFace)
{
	for (int i = 0; i < f.hull->m_numFaces; i++)
	{
		if (i < 64 && ((skip >> i) & 1))
			continue;
		b4_cuFloat4 normal = rotate(f.rotation, faces[f.hull->m_faceOffset + i].m_plane);
		if (dot3F4(deltaC2, normal) < 0)
			normal = -normal;
		float d;
		if (!overlapAlong(f, g, normal, margin, d))
		{
			bestFace = i;
			return false;
		}
		if (d < dmin)
		{
			dmin = d;
			sep = normal;
			bestFace = i;
		}
	}
	if (dot3F4(-deltaC2, sep) > 0.0f)
		sep = -sep;
	return true;
}

//	findSeparatingAxisEdgeEdge (b4_SatCUDA.cu): the cross products of the hulls' edge directions
bool edgeAxes(const HullInWorld& a, const HullInWorld& b, const b4_cuFloat4* uniqueEdges, const b4_cuFloat4& deltaC2,
			  float margin, b4_cuFloat4* edgesB, b4_cuFloat4& sep, float& dmin)
{
	const int numB = b.hull->m_numUniqueEdges;
	for (int e1 = 0; e1 < numB; e1++)
		edgesB[e1] = rotate(b.rotation, uniqueEdges[b.hull->m_uniqueEdgesOffset + e1]);
	for (int e0 = 0; e0 < a.hull->m_numUniqueEdges; e0++)
	{
		const b4_cuFloat4 edge0 = rotate(a.rotation, uniqueEdges[a.hull->m_uniqueEdgesOffset + e0]);
		for (int e1 = 0; e1 < numB; e1++)
		{
			b4_cuFloat4 axis = cross3(edge0, edgesB[e1]);
			if (fabsf(axis.x) <= 1e-6f && fabsf(axis.y) <= 1e-6f && fabsf(axis.z) <= 1e-6f)  //	(IsAlmostZero)
				continue;
			axis = normalize3(axis);
			if (dot3F4(deltaC2, axis) < 0)
				axis = -axis;
			float d;
			if (!overlapAlong(a, b, axis, margin, d))
				return false;
			if (d < dmin)
			{
				dmin = d;
				sep = axis;
			}
		}
	}
	if (dot3F4(-deltaC2, sep) > 0.0f)
		sep = -sep;
	return true;
}

//	A pair's axis from the previous step (sat_cache.h; e in the pair's order), as satCachedAxis (sat_cuda.cu) on the
//	hulls' world vertices: -1 when it no longer applies, 0 when the hulls are apart along it by more than margin,
//	else 1; *axis (world, either sign) and *separation set in the last two cases.
int cachedAxis(const b4_cuSatCacheEntry& e, bool axisInB, const HullInWorld& a, const HullInWorld& b,
			   const b4_cuQuat& ornA, const b4_cuQuat& ornB, const b4_cuFloat4* uniqueEdges,
			   const b4_cuGpuFace_t* faces, float margin, b4_cuFloat4& axis, float& separation)
{
	if (e.type == B4_SAT_AXIS_EDGES)
	{
		if (!b4_cuGaussMapEdgePair(a.hull, b.hull, a.pos, ornA, b.pos, ornB, uniqueEdges, e.indexA, e.indexB, &axis,
								   &separation))
			return -1;
		return separation > margin ? 0 : 1;
	}
	if (e.type == B4_SAT_AXIS_FACE_A && e.indexA < a.hull->m_numFaces)
		axis = rotate(a.rotation, faces[a.hull->m_faceOffset + e.indexA].m_plane);
	else if (e.type == B4_SAT_AXIS_FACE_B && e.indexB < b.hull->m_numFaces)
		axis = rotate(b.rotation, faces[b.hull->m_faceOffset + e.indexB].m_plane);
	else if (e.type == B4_SAT_AXIS_NORMAL)
		axis = rotate(axisInB ? b.rotation : a.rotation, b4_cuMakeFloat4(e.normal[0], e.normal[1], e.normal[2], 0.f));
	else
		return -1;
	float min0, max0, min1, max1;
	project2(a, b, axis, min0, max0, min1, max1);
	const float d0 = max0 - min1, d1 = max1 - min0;
	separation = -(d0 < d1 ? d0 : d1);
	return B4_CU_PROJECTIONS_APART(min0, max0, min1, max1, margin) ? 0 : 1;
}

struct HullPairScratch
{
	b4_Array<float> soaA, soaB;
	b4_Array<b4_cuFloat4> edgesB, polygonA, clipped0, clipped1;
	b4_gjk::ContactWorkspace gjk;           //	(GJK / EPA's large state: ~25 KB, kept off the stack)
	b4_gjk::GjkManifoldWorkspace gjkSep;    //	(GJK-only separated manifold workspace: ~4.5 KB, no EPA)
};

//	One hull-hull pair: its manifold in c (no points: none).
//	(whether a pair is one of hulls, or of two static bodies: hullHullPair's, which writes no manifold for the latter)
inline bool hullPair(int pairIndex, const b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
					 const b4_cuCollidable_t* collidables)
{
	const b4_cuRigidBodyData_t& rbA = rigidBodies[pairs[pairIndex].x];
	const b4_cuRigidBodyData_t& rbB = rigidBodies[pairs[pairIndex].y];
	return (rbA.m_invMass == 0 && rbB.m_invMass == 0) || (collidables[rbA.m_collidableIdx].m_shapeType == B4_CU_SHAPE_CONVEX_HULL &&
														collidables[rbB.m_collidableIdx].m_shapeType == B4_CU_SHAPE_CONVEX_HULL);
}

void hullHullPair(int pairIndex, b4_cuInt4* pairs, const b4_cuRigidBodyData_t* rigidBodies,
				  const b4_cuCollidable_t* collidables, const b4_cuConvexPolyhedronData_t* convexShapes,
				  const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces,
				  const int* indices, float margin, const uint64_t* faceSkip, const b4_cpu::RecycleTest& recycle, int* cursor,
				  HullPairScratch& scratch, b4_cuContact4Data& c, const b4_cuSatCache& satCache,
				  const HullHullCpuScratch& shared)
{
	GET_NPOINTS(c) = 0.f;
	const int bodyA = pairs[pairIndex].x, bodyB = pairs[pairIndex].y;
	const b4_cuRigidBodyData_t& rbA = rigidBodies[bodyA];
	const b4_cuRigidBodyData_t& rbB = rigidBodies[bodyB];
	if (rbA.m_invMass == 0 && rbB.m_invMass == 0)
		return;
	const b4_cuCollidable_t& colA = collidables[rbA.m_collidableIdx];
	const b4_cuCollidable_t& colB = collidables[rbB.m_collidableIdx];
	if (colA.m_shapeType != B4_CU_SHAPE_CONVEX_HULL || colB.m_shapeType != B4_CU_SHAPE_CONVEX_HULL)
		return;
	const b4_cuConvexPolyhedronData_t* hullA = &convexShapes[colA.m_shapeIndex];
	const b4_cuConvexPolyhedronData_t* hullB = &convexShapes[colB.m_shapeIndex];

	c.m_restituitionCoeffCmp = (unsigned short)(0.f * 0xffff);
	c.m_frictionCoeffCmp = (unsigned short)(0.7f * 0xffff);
	c.m_batchIdx = pairIndex;
	c.m_bodyAPtrAndSignBit = rbA.m_invMass == 0 ? -bodyA : bodyA;
	c.m_bodyBPtrAndSignBit = rbB.m_invMass == 0 ? -bodyB : bodyB;
	c.m_childIndexA = -1;
	c.m_childIndexB = -1;
	//	(a manifold the solver reuses as it stands: nothing to collide; m_unused2 tells it which, see b4_CpuRecycle.h)
	c.m_unused2 = 0;
	//	The separating axis cache (sat_cache.h)
	const bool cacheOn = satCache.capacity > 0;
	const b4_cuSatCacheTables tables = b4_cuSatCacheResolve(satCache);
	bool swapped = false;
	const unsigned long long key = cacheOn ? b4_cuSatCacheKey(bodyA, bodyB, &swapped) : 0ull;
	const b4_cuSatCacheEntry* cached =
		cacheOn ? b4_cuSatCacheFind(tables.prevKeys, tables.prevEntries, tables.prevCapacity, key) : nullptr;
	if (recycle.recycled && (c.m_unused2 = recycle.recycled(recycle.context, c, rigidBodies, cursor)) > 0)
	{
		//	(the solver reuses the manifold as it stands: the pair keeps its axis)
		if (cached)
			b4_cuSatCacheInsert(tables.nextKeys, tables.nextEntries, tables.nextCapacity, key, *cached,
								satCache.overflow);
		return;
	}

	//	A pair that takes GJK / EPA (support_contacts_cuda.h: a hull with a support shape, or setHullContactMethod): its
	//	contact as the GPU's supportContactsKernel finds it, instead of the separating axis tests and the clipping
	const b4_cuSupportShape *supportA, *supportB;
	if (b4_cuSupportPair(rbA.m_collidableIdx, rbB.m_collidableIdx, shared.supportIndex, shared.numSupportIndices,
						 shared.supports, shared.gjkAllHulls, &supportA, &supportB))
	{
		b4_cuFloat4 posA = rbA.m_pos, posB = rbB.m_pos;
		posA.w = 0.f;
		posB.w = 0.f;
		b4_cuFloat4 normal, points[4];
		const int n = b4_cuSupportPairContact(supportA, hullA, posA, rbA.m_quat, supportB, hullB, posB, rbB.m_quat,
											  vertices, faces, indices, margin, &normal, points, scratch.gjk);
		if (n > 0)
		{
			c.m_worldNormalOnB = normal;
			for (int k = 0; k < n; k++)
				c.m_worldPosB[k] = points[k];
			GET_NPOINTS(c) = (float)n;
		}
		return;
	}

	const bool gjkSepMode = shared.gjkSeparated && margin > 0.f;

	//	The separating axis tests (findSeparatingAxisVertexFaceKernel, then findSeparatingAxisEdgeEdgeKernel), on the
	//	hulls' world vertices
	HullInWorld a{hullA, rotationOf(rbA.m_quat), rbA.m_pos, nullptr, 0};
	HullInWorld b{hullB, rotationOf(rbB.m_quat), rbB.m_pos, nullptr, 0};
	a.pos.w = 0.f;
	b.pos.w = 0.f;
	toWorld(a, vertices, scratch.soaA);
	toWorld(b, vertices, scratch.soaB);
	const b4_cuFloat4 c0 = transformPoint(a.rotation, a.pos, hullA->m_localCenter);
	const b4_cuFloat4 c1 = transformPoint(b.rotation, b.pos, hullB->m_localCenter);
	const b4_cuFloat4 deltaC2 = c0 - c1;
	b4_cuFloat4 sep = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	float dmin = FLT_MAX;
	//	The pair's entry for the next step, and whether its cached axis was taken (sat_cache.h)
	b4_cuSatCacheEntry entry;
	entry.type = B4_SAT_AXIS_NONE;
	bool haveEntry = false, taken = false, overlapping = true, decided = false;
	if (cached)
	{
		bool axisInB = false;
		b4_cuSatCacheEntry e;
		b4_cuFloat4 axis;
		float separation = 0.f;
		const int verdict =
			b4_cuSatCacheForPair(*cached, swapped, colA.m_shapeIndex, colB.m_shapeIndex, &e, &axisInB)
				? cachedAxis(e, axisInB, a, b, rbA.m_quat, rbB.m_quat, uniqueEdges, faces, margin, axis, separation)
				: -1;
		const bool crossedToOverlap = gjkSepMode && e.separation > 0.f && separation <= 0.f;
		if (verdict == 0 || (verdict == 1 && !crossedToOverlap && fabsf(separation - e.separation) < satCache.slop))
		{
			entry = b4_cuSatCacheMake(e.type, e.indexA, e.indexB, separation, axis, rbA.m_quat, rbB.m_quat, swapped,
									  true, colA.m_shapeIndex, colB.m_shapeIndex);
			haveEntry = decided = true;
			overlapping = verdict == 1;
			taken = overlapping;
			if (dot3F4(-deltaC2, axis) > 0.0f)
				axis = -axis;
			sep = axis;
			dmin = -separation;
		}
	}
	if (!decided)
	{
		//	(a face of B that separates the hulls separates them: findSeparatingAxisVertexFaceKernel leaves such a pair
		//	to the edge test - hasSeparatingAxis 4 - which then measures from no depth at all)
		int faceA = -1, faceB = -1;
		overlapping = faceAxes(a, b, faces, faceSkip[colA.m_shapeIndex], deltaC2, margin, sep, dmin, faceA);
		if (!overlapping && faceA >= 0)
			entry = b4_cuSatCacheMake(B4_SAT_AXIS_FACE_A, faceA, 0, FLT_MAX,
									  rotate(a.rotation, faces[hullA->m_faceOffset + faceA].m_plane), rbA.m_quat,
									  rbB.m_quat, swapped, false, colA.m_shapeIndex, colB.m_shapeIndex);
		if (overlapping)
		{
			overlapping = faceAxes(b, a, faces, faceSkip[colB.m_shapeIndex], deltaC2, margin, sep, dmin, faceB);
			if (!overlapping && faceB >= 0)
				entry = b4_cuSatCacheMake(B4_SAT_AXIS_FACE_B, 0, faceB, FLT_MAX,
										  rotate(b.rotation, faces[hullB->m_faceOffset + faceB].m_plane), rbA.m_quat,
										  rbB.m_quat, swapped, false, colA.m_shapeIndex, colB.m_shapeIndex);
		}
		haveEntry = cacheOn && entry.type != B4_SAT_AXIS_NONE;
		if (overlapping)
		{
			if (cacheOn)
			{
				entry = b4_cuSatCacheMake(faceB >= 0 ? B4_SAT_AXIS_FACE_B : B4_SAT_AXIS_FACE_A, faceA,
										  faceB >= 0 ? faceB : 0, -dmin, sep, rbA.m_quat, rbB.m_quat, swapped, false,
										  colA.m_shapeIndex, colB.m_shapeIndex);
				haveEntry = faceA >= 0;
			}
			if (!(gjkSepMode && dmin < 0.f))
			{
				const float faceDmin = dmin;
				if (b4_cuGaussMapPreferred(hullA, hullB, uniqueEdges))
				{
					//	Box3D's Gauss-map pruned edge test (sat_gauss_map.h) where cheaper, as findSeparatingAxisEdgeEdge
					int edgePair[2] = {-1, -1};
					float edgeSeparation = FLT_MAX;
					overlapping = b4_cuGaussMapEdgeAxes(hullA, hullB, a.pos, rbA.m_quat, b.pos, rbB.m_quat, uniqueEdges,
														&sep, &dmin, margin, 0, 1, edgePair, &edgeSeparation);
					if (overlapping && dot3F4(-deltaC2, sep) > 0.0f)
						sep = -sep;
					if (cacheOn && edgePair[0] >= 0 && (!overlapping || dmin < faceDmin))
					{
						entry = b4_cuSatCacheMake(B4_SAT_AXIS_EDGES, edgePair[0], edgePair[1],
												  overlapping ? -dmin : edgeSeparation, sep, rbA.m_quat, rbB.m_quat,
												  swapped, false, colA.m_shapeIndex, colB.m_shapeIndex);
						haveEntry = true;
					}
				}
				else
				{
					//	(every pair of unique edge directions: fewer of them, or a hull without edge records)
					scratch.edgesB.resize((size_t)std::max(hullB->m_numUniqueEdges, 1));
					overlapping = edgeAxes(a, b, uniqueEdges, deltaC2, margin, scratch.edgesB.data(), sep, dmin);
					//	(an edge axis that took dmin is kept as an axis; one that separates the hulls is not known)
					if (cacheOn && !overlapping)
						haveEntry = false;
					else if (cacheOn && dmin < faceDmin)
						entry = b4_cuSatCacheMake(B4_SAT_AXIS_NORMAL, 0, 0, -dmin, sep, rbA.m_quat, rbB.m_quat,
												  swapped, false, colA.m_shapeIndex, colB.m_shapeIndex);
				}
			}
		}
	}

	//	Under B4_HULL_CONTACT_GJK_SAT, SAT proved this pair is strictly separated within margin (dmin < 0): resolve
	//	ONLY those pairs with GJK + supporting-face manifold (zero GJK work on overlapping or far-apart pairs!).
	if (overlapping && gjkSepMode && dmin < 0.f)
	{
		b4_cuFloat4 normal, gjkPts[4];
		int n = 0;
		const int status = b4_cuGjkSeparatedHullContact(hullA, a.pos, rbA.m_quat, hullB, b.pos, rbB.m_quat, vertices,
														faces, indices, margin, &normal, gjkPts, &n, scratch.gjkSep);
		if (status == B4_GJK_SEP_APART)
		{
			overlapping = false;
		}
		else if (status == B4_GJK_SEP_CONTACT)
		{
			if (n > 0)
			{
				c.m_worldNormalOnB = normal;
				for (int k = 0; k < n; k++)
					c.m_worldPosB[k] = gjkPts[k];
				GET_NPOINTS(c) = (float)n;
			}
			if (haveEntry && (!taken || n > 0))
				b4_cuSatCacheInsert(tables.nextKeys, tables.nextEntries, tables.nextCapacity, key, entry,
									satCache.overflow);
			return;
		}
		//	B4_GJK_SEP_OVERLAP (sub-tolerance tie): fall through to SAT clipping with the already-computed sep.
	}

	int numPoints = 0;
	b4_cuFloat4* points = nullptr;
	b4_cuFloat4 contactNormal = sep;
	if (overlapping && b4_cuClipBox3dEnabled())
	{
		//	Box3D's contact feature (b4_cuChooseClipFeature): the face of A or of B that separates the hulls more as the
		//	reference, the other's most anti-parallel face clipped against it; or an edge pair's point
		const float minDist = -1e30f, maxDist = 0.02f;
		const b4_cuClipFeature feature = b4_cuChooseClipFeature(sep, hullA, rbA.m_pos, rbA.m_quat, hullB, rbB.m_pos,
																rbB.m_quat, vertices, faces, indices);
		contactNormal = feature.normal;
		{
			const bool refIsB = feature.kind == B4_CLIP_FEATURE_FACE_B;
			const b4_cuConvexPolyhedronData_t* ref = refIsB ? hullB : hullA;
			const b4_cuConvexPolyhedronData_t* inc = refIsB ? hullA : hullB;
			const int refFace = refIsB ? feature.faceB : feature.faceA, incFace = refIsB ? feature.faceA : feature.faceB;
			if (refFace >= 0 && incFace >= 0)
			{
				const int numRefMax = faces[ref->m_faceOffset + refFace].m_numIndices;
				const int numIncMax = faces[inc->m_faceOffset + incFace].m_numIndices;
				const size_t room = (size_t)(numRefMax + numIncMax + 1);
				scratch.polygonA.resize((size_t)std::max(numRefMax, 1));
				scratch.clipped0.resize(room);
				scratch.clipped1.resize(room);
				b4_cuFloat4 refNormal;
				int numRef = 0, numIn = 0;
				b4_cuClipFeatureFaces(feature, hullA, rbA.m_pos, rbA.m_quat, hullB, rbB.m_pos, rbB.m_quat, vertices, faces,
									  indices, scratch.polygonA.data(), &numRef, &refNormal, scratch.clipped0.data(),
									  &numIn, (int)room);
				b4_cuFloat4* in = scratch.clipped0.data();
				b4_cuFloat4* out = scratch.clipped1.data();
				for (int e0 = 0; e0 < numRef; e0++)
				{
					const b4_cuFloat4 aw = scratch.polygonA[(size_t)e0];
					const b4_cuFloat4 bw = scratch.polygonA[(size_t)((e0 + 1) % numRef)];
					const b4_cuFloat4 planeNormal = -cross3(aw - bw, refNormal);
					numIn = clipFace(in, numIn, planeNormal, -dot3F4(aw, planeNormal), out, (int)room);
					b4_cuFloat4* t = in;
					in = out;
					out = t;
				}
				if (numRef > 0)
				{
					//	depths against the reference face; a face of B's: the points, on A's face, moved onto it
					const float planeEq = -dot3F4(refNormal, scratch.polygonA[0]);
					for (int j = 0; j < numIn; j++)
					{
						float depth = dot3F4(refNormal, in[j]) + planeEq;
						if (depth <= minDist)
							depth = minDist;
						if (depth <= maxDist)
						{
							b4_cuFloat4 p = in[j];
							if (refIsB)
								p = p - refNormal * depth;
							out[numPoints++] = b4_cuMakeFloat4(p.x, p.y, p.z, depth);
						}
					}
					points = out;
				}
			}
		}
		//	the edge pair's point: the feature, or (Box3D) when the face contact is empty and the axis separates more
		float clipSeparation = FLT_MAX;
		for (int k = 0; k < numPoints; k++)
			clipSeparation = fminf(clipSeparation, points[k].w);
		if (b4_cuUseEdgePoint(feature, numPoints, clipSeparation))
		{
			scratch.clipped1.resize(std::max<size_t>(scratch.clipped1.size(), 1));
			scratch.clipped1[0] = feature.edgePoint;
			points = scratch.clipped1.data();
			numPoints = 1;
			contactNormal = sep;
		}
	}
	else if (overlapping)
	{
		//	findClippingFaces: B's incident face and A's reference face, both in world space
		int closestFaceB = -1;
		float dmax = -FLT_MAX;
		for (int face = 0; face < hullB->m_numFaces; face++)
		{
			const float d = dot3F4(rotate(b.rotation, faces[hullB->m_faceOffset + face].m_plane), sep);
			if (d > dmax)
			{
				dmax = d;
				closestFaceB = face;
			}
		}
		int closestFaceA = -1;
		b4_cuFloat4 normalA = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
		float dminA = FLT_MAX;
		for (int face = 0; face < hullA->m_numFaces; face++)
		{
			const b4_cuFloat4 n = rotate(a.rotation, faces[hullA->m_faceOffset + face].m_plane);
			const float d = dot3F4(n, sep);
			if (d < dminA)
			{
				dminA = d;
				closestFaceA = face;
				normalA = n;
			}
		}
		if (closestFaceA >= 0 && closestFaceB >= 0)
		{
			const b4_cuGpuFace_t& polyB = faces[hullB->m_faceOffset + closestFaceB];
			const b4_cuGpuFace_t& polyA = faces[hullA->m_faceOffset + closestFaceA];
			const int numA = polyA.m_numIndices;
			int numIn = polyB.m_numIndices;
			const size_t room = (size_t)(numIn + numA + 1);
			scratch.polygonA.resize((size_t)std::max(numA, 1));
			scratch.clipped0.resize(room);
			scratch.clipped1.resize(room);
			b4_cuFloat4* in = scratch.clipped0.data();
			b4_cuFloat4* out = scratch.clipped1.data();
			for (int k = 0; k < numIn; k++)
				in[k] = transformPoint(b.rotation, rbB.m_pos, vertices[hullB->m_vertexOffset + indices[polyB.m_indexOffset + k]]);
			for (int k = 0; k < numA; k++)
				scratch.polygonA[(size_t)k] =
					transformPoint(a.rotation, rbA.m_pos, vertices[hullA->m_vertexOffset + indices[polyA.m_indexOffset + k]]);

			//	clipFacesAndFindContacts: B's face clipped to the back of A's face's side planes, the points below
			//	A's face (at most maxDist above it) kept with their depth
			const float minDist = -1e30f, maxDist = 0.02f;
			if (numA > 0)
			{
				for (int e0 = 0; e0 < numA; e0++)
				{
					const b4_cuFloat4 aw = scratch.polygonA[(size_t)e0];
					const b4_cuFloat4 bw = scratch.polygonA[(size_t)((e0 + 1) % numA)];
					const b4_cuFloat4 planeNormal = -cross3(aw - bw, normalA);
					const float planeEq = -dot3F4(aw, planeNormal);
					numIn = clipFace(in, numIn, planeNormal, planeEq, out, (int)room);
					b4_cuFloat4* t = in;
					in = out;
					out = t;
				}
				const float planeEq = -dot3F4(normalA, scratch.polygonA[0]);
				for (int j = 0; j < numIn; j++)
				{
					float depth = dot3F4(normalA, in[j]) + planeEq;
					if (depth <= minDist)
						depth = minDist;
					if (depth <= maxDist)
						out[numPoints++] = b4_cuMakeFloat4(in[j].x, in[j].y, in[j].z, depth);
				}
				points = out;
			}
		}
	}

	//	(a cached axis taken that clips to no points: no entry, so the next step runs the full test, as Box3D takes a
	//	cached feature only when its contact touches)
	if (haveEntry && !(taken && numPoints == 0))
		b4_cuSatCacheInsert(tables.nextKeys, tables.nextEntries, tables.nextCapacity, key, entry, satCache.overflow);

	if (numPoints > 0)
	{
		//	newContactReductionKernel
		b4_cuInt4 contactIdx = b4_cuMakeInt4(0, 1, 2, 3);
		const int numReduced = extractManifoldSequentialGlobal(points, numPoints, -contactNormal, &contactIdx);
		c.m_worldNormalOnB = contactNormal;
		const int idx[4] = {contactIdx.x, contactIdx.y, contactIdx.z, contactIdx.w};
		for (int j = 0; j < numReduced && j < 4; j++)
			c.m_worldPosB[j] = points[idx[j]];
		GET_NPOINTS(c) = (float)numReduced;
		return;
	}
}

const int kHullPairChunk = 64;
//	keys a thread clears at once (hullHullContactsCpu's SAT cache tables)
const size_t kSatClearChunk = 8192;

struct HullHullTask
{
	HullHullCpuScratch* scratch;
	b4_cuInt4* pairs;
	int numPairs;
	const b4_cuRigidBodyData_t* rigidBodies;
	const b4_cuCollidable_t* collidables;
	const b4_cuConvexPolyhedronData_t* convexShapes;
	const b4_cuFloat4* vertices;
	const b4_cuFloat4* uniqueEdges;
	const b4_cuGpuFace_t* faces;
	const int* indices;
	float margin;
	const float* convexBodies;  //	(the bodies' own reaches, b4_cuSpeculative::convexBodies; nullptr: margin for all)
	const uint64_t* faceSkip;
	b4_cpu::RecycleTest recycle;
	int numBodies;
	b4_cuContact4Data* contactsOut;
	int firstContact, contactCapacity;
	bool primitives;  //	the pairs of other shapes' primitive contacts here too (primitiveContactCpu)
	b4_cuSpeculative primitiveSpec;
	const b4_cuGpuChildShape_t* childShapes;
	b4_cuSatCache satCache;  //	(sat_cache.h; capacity 0: off)
};

//	A primitive contact's mark in m_unused2 until it is copied: none of the pair's fields to set, or its z (a plane's)
const int kPrimitiveContact = -0x7fffffff - 1, kPrimitivePlaneContact = -0x7fffffff;

void hullHullChunk(void* context, size_t chunk)
{
	const HullHullTask& t = *static_cast<const HullHullTask*>(context);
	thread_local HullPairScratch scratch;
	const int first = (int)chunk * kHullPairChunk, last = std::min(t.numPairs, first + kHullPairChunk);
	int count = 0, others = 0, cursor = -1;
	for (int i = first; i < last; i++)
	{
		const bool hull = hullPair(i, t.pairs, t.rigidBodies, t.collidables);
		others += !hull;
		b4_cuContact4Data& c = t.scratch->pairContacts[(size_t)i];
		c.m_unused2 = 0;
		if (!hull && t.primitives)
		{
			GET_NPOINTS(c) = 0.f;
			const int primitive = primitiveContactCpu(
				i, t.pairs, reinterpret_cast<const narrowphase::BodyData*>(t.rigidBodies),
				reinterpret_cast<const narrowphase::btCollidableGpu*>(t.collidables),
				reinterpret_cast<const narrowphase::ConvexPolyhedronCL*>(t.convexShapes), t.vertices, t.uniqueEdges,
				reinterpret_cast<const narrowphase::btGpuFace*>(t.faces), t.indices, t.primitiveSpec,
				reinterpret_cast<const narrowphase::btGpuChildShape*>(t.childShapes), c);
			if (primitive)
			{
				c.m_unused2 = primitive == 2 ? kPrimitivePlaneContact : kPrimitiveContact;
				count++;
			}
			continue;
		}
		b4_cuSpeculative spec = {t.margin, 0.f, 0, nullptr, t.convexBodies};
		B4_CU_SPECULATIVE_FOR_PAIR(spec, t.pairs[i].x, t.pairs[i].y);  //	(the pair's reach, as the GPU's kernels')
		hullHullPair(i, t.pairs, t.rigidBodies, t.collidables, t.convexShapes, t.vertices, t.uniqueEdges, t.faces,
					 t.indices, spec.convex, t.faceSkip,
					 t.recycle, &cursor, scratch, c, t.satCache, *t.scratch);
		count += GET_NPOINTS(c) > 0.f;
	}
	t.scratch->chunkCounts[chunk] = count;
	if (others)
		t.scratch->otherPairs.fetch_add(others, std::memory_order_relaxed);
}

//	The chunk's manifolds to their places in the contacts, after the earlier chunks'.
//	A contact's key in the determinism sort (b4_GpuPgsContactSolverCUDA's): its bodies, statics after the others.
inline uint64_t determinismKey(const b4_cuContact4Data& c, int numBodies)
{
	const auto body = [&](int field) { return (uint64_t)(field >= 0 ? (unsigned)field : (unsigned)(2 * numBodies + field)); };
	return body(c.m_bodyAPtrAndSignBit) << 32 | body(c.m_bodyBPtrAndSignBit);
}

//	The chunk's manifolds to their places in the contacts, after the earlier chunks', stamped with those places (as the
//	determinism sort's slots) and their bodies noted, the order of their keys checked.
void hullHullCopy(void* context, size_t chunk)
{
	const HullHullTask& t = *static_cast<const HullHullTask*>(context);
	const int first = (int)chunk * kHullPairChunk, last = std::min(t.numPairs, first + kHullPairChunk);
	int dst = t.firstContact + t.scratch->chunkCounts[chunk];
	HullHullCpuScratch::Order& order = t.scratch->chunkOrder[chunk];
	order = HullHullCpuScratch::Order{0, 0, true, false};
	for (int i = first; i < last; i++)
	{
		b4_cuContact4Data& c = t.scratch->pairContacts[(size_t)i];
		if (!(GET_NPOINTS(c) > 0.f))
			continue;
		if (dst < t.contactCapacity)
		{
			if (c.m_unused2 == kPrimitiveContact)
				c.m_unused2 = 0;  //	(primitiveContactsKernel leaves the pair as it is)
			else if (c.m_unused2 < 0)  //	(a recycled hull manifold's, or a plane's: kPrimitivePlaneContact)
			{
				t.pairs[i].z = dst;
				c.m_unused2 = 0;
			}
			else
				t.pairs[i].w = dst;
			c.m_unused1 = dst;
			t.contactsOut[dst] = c;
			t.scratch->bodies[(size_t)dst] = b4_cuMakeInt2(c.m_bodyAPtrAndSignBit, c.m_bodyBPtrAndSignBit);
		}
		const uint64_t key = determinismKey(c, t.numBodies);
		if (!order.any)
			order.first = key;
		else if (key < order.last)
			order.sorted = false;
		order.last = key;
		order.any = true;
		dst++;
	}
}
}  // namespace

int hullHullContactsCpu(HullHullCpuScratch& scratch, b4_cuInt4* pairs, int numPairs,
						 const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
						 const b4_cuConvexPolyhedronData_t* convexShapes, int numConvexShapes, const b4_cuFloat4* vertices,
						 const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces, const int* indices,
						 float speculativeDistance, const b4_cpu::RecycleTest& recycle, int numBodies,
						 struct b4_cuContact4Data* contactsOut, int* nContactsOut, int contactCapacity,
						 const float* convexBodies, const b4_cuSpeculative* primitives,
						 const b4_cuGpuChildShape_t* childShapes)
{
	static const bool fusePrimitives =
		!getenv("B4_CPU_PRIMITIVES_FUSED") || atoi(getenv("B4_CPU_PRIMITIVES_FUSED")) != 0;
	scratch.primitivesDone = primitives && fusePrimitives;
	if (recycle.written)
		recycle.written(recycle.context, nullptr, 0, nullptr);
	scratch.otherPairs.store(0);
	scratch.firstContact = *nContactsOut;
	scratch.numContacts = 0;
	if (numPairs <= 0)
		return 0;
	//	Per hull, its faces whose normals are the opposites of earlier ones' (see faceAxes): again when the hulls change.
	if (scratch.faceSkipShapes != convexShapes || (int)scratch.faceSkip.size() != numConvexShapes ||
		scratch.faceSkipFaces != faces)
	{
		scratch.faceSkip.assign((size_t)numConvexShapes, 0);
		for (int h = 0; h < numConvexShapes; h++)
		{
			const b4_cuConvexPolyhedronData_t& hull = convexShapes[h];
			const int n = std::min(hull.m_numFaces, 64);
			for (int i = 0; i < n; i++)
			{
				const b4_cuFloat4& p = faces[hull.m_faceOffset + i].m_plane;
				for (int j = 0; j < i; j++)
				{
					const b4_cuFloat4& q = faces[hull.m_faceOffset + j].m_plane;
					if (q.x == -p.x && q.y == -p.y && q.z == -p.z && !((scratch.faceSkip[(size_t)h] >> j) & 1))
					{
						scratch.faceSkip[(size_t)h] |= 1ull << i;
						break;
					}
				}
			}
		}
		scratch.faceSkipShapes = convexShapes;
		scratch.faceSkipFaces = faces;
	}
	const size_t chunks = (size_t)(numPairs + kHullPairChunk - 1) / kHullPairChunk;
	if (scratch.pairContacts.size() < (size_t)numPairs)
		scratch.pairContacts.resize((size_t)numPairs);
	scratch.chunkCounts.resize(chunks);
	//	The separating axis cache's tables (sat_cache.h): last step's is read, this step's - a power of two at least
	//	twice the pairs, growing only - written
	//	(a table not in use is kept empty: the one read is cleared after the pass, by all threads, for the next step)
	b4_cuSatCache satCache = {};
	if (!scratch.satCacheOn)
		scratch.clearSatCache();
	else
	{
		const int prev = scratch.satCurrent, cur = 1 - prev;
		if (scratch.satCapacity[cur] < 2 * numPairs)
		{
			int capacity = std::max(1024, 2 * scratch.satCapacity[cur]);
			while (capacity < 2 * numPairs)
				capacity <<= 1;
			scratch.satKeys[cur].resizeNoInit((size_t)capacity);
			scratch.satEntries[cur].resizeNoInit((size_t)capacity);
			std::fill(scratch.satKeys[cur].data(), scratch.satKeys[cur].data() + capacity, B4_SAT_CACHE_EMPTY);
			scratch.satCapacity[cur] = capacity;
		}
		const int capacity = scratch.satCapacity[cur];
		scratch.satCurrent = cur;
		satCache.keys = scratch.satKeys[cur].data();
		satCache.entries = scratch.satEntries[cur].data();
		satCache.capacity = capacity;
		satCache.prevKeys = scratch.satCapacity[prev] > 0 ? scratch.satKeys[prev].data() : nullptr;
		satCache.prevEntries = scratch.satCapacity[prev] > 0 ? scratch.satEntries[prev].data() : nullptr;
		satCache.prevCapacity = scratch.satCapacity[prev];
		satCache.overflow = &scratch.satCacheOverflow;
		satCache.slop = B4_SAT_CACHE_SLOP;
	}
	HullHullTask task{&scratch, pairs, numPairs, rigidBodies, collidables, convexShapes, vertices, uniqueEdges, faces,
					  indices, speculativeDistance,
					  convexBodies, scratch.faceSkip.data(), recycle, numBodies, contactsOut, *nContactsOut,
					  contactCapacity, scratch.primitivesDone,
					  primitives ? *primitives : b4_cuSpeculative{0.f, 0.f, 0, nullptr, nullptr, 0}, childShapes,
					  satCache};
	mmp_cpu::parallelFor(chunks, hullHullChunk, &task);
	if (satCache.prevKeys)
	{
		//	The table just read, emptied for the step after this one
		struct Clear
		{
			unsigned long long* keys;
			int count;
			static void run(void* context, size_t chunk)
			{
				const Clear& c = *static_cast<const Clear*>(context);
				const size_t first = chunk * kSatClearChunk, last = std::min((size_t)c.count, first + kSatClearChunk);
				std::fill(c.keys + first, c.keys + last, B4_SAT_CACHE_EMPTY);
			}
		};
		Clear clear{const_cast<unsigned long long*>(satCache.prevKeys), satCache.prevCapacity};
		mmp_cpu::parallelFor(((size_t)clear.count + kSatClearChunk - 1) / kSatClearChunk, Clear::run, &clear);
	}
	int total = 0;
	for (size_t k = 0; k < chunks; k++)
	{
		const int n = scratch.chunkCounts[k];
		scratch.chunkCounts[k] = total;
		total += n;
	}
	scratch.chunkOrder.resize(chunks);
	scratch.bodies.resize((size_t)std::max(1, std::min(*nContactsOut + total, contactCapacity)));
	if (total)
		mmp_cpu::parallelFor(chunks, hullHullCopy, &task);
	scratch.firstContact = *nContactsOut;
	scratch.numContacts = total;
	*nContactsOut += total;
	const int others = scratch.otherPairs.load();
	//	All the contacts in the determinism sort's order already (as from the tree broadphase's sorted pairs)? Then the
	//	solver need not check them, nor read them again for their bodies.
	if (recycle.written && others == 0 && scratch.firstContact == 0 && total > 0 && total <= contactCapacity)
	{
		bool sorted = true, any = false;
		uint64_t last = 0;
		for (const HullHullCpuScratch::Order& o : scratch.chunkOrder)
			if (o.any)
			{
				sorted = sorted && o.sorted && (!any || last <= o.first);
				last = o.last;
				any = true;
			}
		if (sorted)
			recycle.written(recycle.context, contactsOut, total, scratch.bodies.data());
	}
	return others;
}

namespace
{
//	--- concaveHullContactsCpu: fused local-B AVX2 SAT + clipping + 4-point reduction for mesh-vs-hull ---

inline b4_cuFloat4 invRotate(const Rotation& r, const b4_cuFloat4& v)
{
	return b4_cuMakeFloat4(r.m[0][0] * v.x + r.m[1][0] * v.y + r.m[2][0] * v.z,
							r.m[0][1] * v.x + r.m[1][1] * v.y + r.m[2][1] * v.z,
							r.m[0][2] * v.x + r.m[1][2] * v.y + r.m[2][2] * v.z, 0.f);
}

inline void projectLocalHull8(const float* soa, int blocks, const b4_cuFloat4* vertsFallback, int numVerts,
							  const b4_cuFloat4& axis, float& minB, float& maxB)
{
	if (blocks > 0)
	{
		using b4_cpu::Float8;
		using b4_cpu::loadu8;
		using b4_cpu::splat8;
		using b4_cpu::vmax8;
		using b4_cpu::vmin8;
		const Float8 ax = splat8(axis.x), ay = splat8(axis.y), az = splat8(axis.z);
		Float8 mn = loadu8(soa) * ax + loadu8(soa + 8) * ay + loadu8(soa + 16) * az;
		Float8 mx = mn;
		for (int k = 1; k < blocks; ++k)
		{
			const float* bk = soa + (size_t)k * 24;
			const Float8 d = loadu8(bk) * ax + loadu8(bk + 8) * ay + loadu8(bk + 16) * az;
			mn = vmin8(d, mn);
			mx = vmax8(d, mx);
		}
		float dummyMin, dummyMax;
		b4_cpu::hminmaxPair8(mn, mx, mn, mx, minB, maxB, dummyMin, dummyMax);
	}
	else
	{
		float mn = FLT_MAX, mx = -FLT_MAX;
		for (int v = 0; v < numVerts; ++v)
		{
			const float dp = dot3F4(vertsFallback[v], axis);
			if (dp < mn) mn = dp;
			if (dp > mx) mx = dp;
		}
		minB = mn;
		maxB = mx;
	}
}

//	--- concaveSat8: a concave pair's hull-face and edge-edge axes, eight at a time ---
//	Per lane, what the scalar loops compute per axis, in the same arithmetic - each expression with its operands in
//	the same order (dot3F4's trailing 0 * 0 too), so the compiler fuses the same multiply-adds - then the lanes in
//	the axes' order: the first separating axis ends the pair, else the smallest depth (strictly smaller, the first
//	of equals) is the separating normal so far. Without per-axis horizontal reductions: the hull's vertices are
//	projected on eight axes at once.
const int kSat8MaxAxes = 96;
struct alignas(32) Sat8Axes
{
	float x[kSat8MaxAxes + 8], y[kSat8MaxAxes + 8], z[kSat8MaxAxes + 8];
	unsigned char normalize[kSat8MaxAxes + 8];  //	an edge-edge cross product, normalized in the lanes (normalize3)
	int count = 0;
	void add(float ax, float ay, float az, bool edge)
	{
		x[count] = ax;
		y[count] = ay;
		z[count] = az;
		normalize[count] = edge ? 1 : 0;
		count++;
	}
};
thread_local Sat8Axes localSat8;

inline bool concaveSat8(Sat8Axes& axes, const b4_cuFloat4& triB0, const b4_cuFloat4& triB1, const b4_cuFloat4& triB2,
						const b4_cuFloat4& deltaC2B, const float* soaB, int numVertsB, float margin, float& dmin,
						b4_cuFloat4& sepLocalB)
{
	using b4_cpu::Float8;
	using b4_cpu::Mask8;
	using b4_cpu::loadu8;
	using b4_cpu::select8;
	using b4_cpu::splat8;
	using b4_cpu::vmax8;
	using b4_cpu::vmin8;
	using b4_cpu::vsqrt8;
	const Float8 zero = splat8(0.f), one = splat8(1.f), marginV = splat8(margin);
	const Float8 dcx = splat8(deltaC2B.x), dcy = splat8(deltaC2B.y), dcz = splat8(deltaC2B.z);
	const Float8 p0x = splat8(triB0.x), p0y = splat8(triB0.y), p0z = splat8(triB0.z);
	const Float8 p1x = splat8(triB1.x), p1y = splat8(triB1.y), p1z = splat8(triB1.z);
	const Float8 p2x = splat8(triB2.x), p2y = splat8(triB2.y), p2z = splat8(triB2.z);
	//	(the lanes past the axes: a unit axis, projected and then ignored)
	const int count = axes.count;
	for (int k = count; k < ((count + 7) & ~7); ++k)
	{
		axes.x[k] = 1.f;
		axes.y[k] = axes.z[k] = 0.f;
		axes.normalize[k] = 0;
	}
	alignas(32) float nx[8], ny[8], nz[8], depth[8], apart[8], neg[8];
	for (int first = 0; first < count; first += 8)
	{
		Float8 ax = loadu8(axes.x + first), ay = loadu8(axes.y + first), az = loadu8(axes.z + first);
		{
			//	normalize3 (fast_normalize on the host): n * (1 / sqrtf(dot(n, n))), for the cross products
			alignas(32) float flag[8];
			for (int l = 0; l < 8; ++l)
				flag[l] = axes.normalize[first + l] ? 1.f : 0.f;
			const Mask8 edge = loadu8(flag) != zero;
			const Float8 d2 = ax * ax + ay * ay + az * az + zero;
			const Float8 inv = one / vsqrt8(d2);
			ax = select8(edge, ax * inv, ax);
			ay = select8(edge, ay * inv, ay);
			az = select8(edge, az * inv, az);
		}
		//	towards the triangle: n = dot3F4(deltaC2B, n) < 0 ? -n : n
		const Mask8 flip = (dcx * ax + dcy * ay + dcz * az + zero) < zero;
		ax = select8(flip, -ax, ax);
		ay = select8(flip, -ay, ay);
		az = select8(flip, -az, az);
		//	the triangle's projection (dot3F4(triBk, n)) and the hull's (projectLocalHull8's per vertex)
		const Float8 t0 = p0x * ax + p0y * ay + p0z * az + zero;
		const Float8 t1 = p1x * ax + p1y * ay + p1z * az + zero;
		const Float8 t2 = p2x * ax + p2y * ay + p2z * az + zero;
		const Float8 minA = vmin8(t0, vmin8(t1, t2)), maxA = vmax8(t0, vmax8(t1, t2));
		Float8 minB = splat8(FLT_MAX), maxB = splat8(-FLT_MAX);
		for (int v = 0; v < numVertsB; ++v)
		{
			const float* bk = soaB + (size_t)(v / 8) * 24 + (v % 8);
			const Float8 d = splat8(bk[0]) * ax + splat8(bk[8]) * ay + splat8(bk[16]) * az;
			minB = vmin8(d, minB);
			maxB = vmax8(d, maxB);
		}
		const Mask8 isApart = (maxA + marginV < minB) | (maxB + marginV < minA);
		const Float8 d0 = maxA - minB, d1 = maxB - minA;
		b4_cpu::store8(depth, select8(d0 < d1, d0, d1));
		b4_cpu::store8(apart, select8(isApart, one, zero));
		b4_cpu::store8(neg, select8(flip, one, zero));
		b4_cpu::store8(nx, ax);
		b4_cpu::store8(ny, ay);
		b4_cpu::store8(nz, az);
		const int lanes = std::min(8, count - first);
		for (int l = 0; l < lanes; ++l)
		{
			if (apart[l] != 0.f)
				return false;
			if (depth[l] < dmin)
			{
				dmin = depth[l];
				//	(w as the scalar loops leave it: 0, negated with the axis)
				sepLocalB = b4_cuMakeFloat4(nx[l], ny[l], nz[l], neg[l] != 0.f ? -0.f : 0.f);
			}
		}
	}
	return true;
}

struct ConcaveHullTask
{
	HullHullCpuScratch* scratch;
	const b4_cuInt4* concavePairs;
	int numConcavePairs;
	const b4_cuRigidBodyData_t* rigidBodies;
	const b4_cuCollidable_t* collidables;
	const b4_cuConvexPolyhedronData_t* convexShapes;
	const b4_cuFloat4* vertices;
	const b4_cuFloat4* uniqueEdges;
	const b4_cuGpuFace_t* faces;
	const int* indices;
	const b4_cuGpuChildShape_t* gpuChildShapes;
	const b4_cuFloat4* aabbsMinMax;
	float margin;
	const float* convexBodies;
	b4_cuSpeculative spec;  //	(the narrowphase's, for the sphere and capsule pairs)
	bool fuseSpheres;		//	sphere and capsule pairs here too (concaveSphereContactCpu), else left to the kernel
	bool sat8;				//	hull faces and edge-edge axes eight at a time (concaveSat8; B4_CPU_SAT8=0: one at a time)
	const uint64_t* faceSkip;
	b4_cuContact4Data* contactsOut;
	int firstContact;
	int contactCapacity;
	std::atomic<int>* otherPairs;
};

//	A concave pair whose convex is a sphere or capsule (or a compound's sphere or capsule child), as
//	findConcaveSphereContactsKernel's, to its slot c.
inline bool concaveSphereSlot(const ConcaveHullTask& t, int i, b4_cuContact4Data& c)
{
	return concaveSphereContactCpu(i, t.concavePairs, reinterpret_cast<const narrowphase::BodyData*>(t.rigidBodies),
								   reinterpret_cast<const narrowphase::btCollidableGpu*>(t.collidables),
								   reinterpret_cast<const narrowphase::ConvexPolyhedronCL*>(t.convexShapes), t.vertices,
								   reinterpret_cast<const narrowphase::btGpuFace*>(t.faces), t.indices,
								   reinterpret_cast<const narrowphase::btGpuChildShape*>(t.gpuChildShapes), t.spec, c);
}

void concaveHullChunk(void* context, size_t chunk)
{
	const ConcaveHullTask& t = *static_cast<const ConcaveHullTask*>(context);
	thread_local HullPairScratch localScratch;
	const int first = (int)chunk * kHullPairChunk;
	const int last = std::min(t.numConcavePairs, first + kHullPairChunk);
	int count = 0;
	int others = 0;

	int cachedBodyA = -1;
	Rotation rotA{};
	b4_cuFloat4 posA = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	int cachedBodyB = -1;
	int cachedChildB = -2;
	Rotation rotB{};
	b4_cuFloat4 posB = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	int cachedShapeB = -1;

	for (int i = first; i < last; ++i)
	{
		b4_cuContact4Data& c = t.scratch->pairContacts[(size_t)i];
		GET_NPOINTS(c) = 0.f;
		c.m_unused2 = 0;

		const b4_cuInt4 pair = t.concavePairs[i];
		const int bodyIndexA = pair.x;
		const int bodyIndexB = pair.y;
		const int f = pair.z;
		const int rawW = pair.w;

		const b4_cuRigidBodyData_t& rbA = t.rigidBodies[bodyIndexA];
		const b4_cuRigidBodyData_t& rbB = t.rigidBodies[bodyIndexB];
		const b4_cuCollidable_t& colA = t.collidables[rbA.m_collidableIdx];
		const b4_cuCollidable_t& colB = t.collidables[rbB.m_collidableIdx];

		if (colB.m_shapeType != B4_CU_SHAPE_CONVEX_HULL &&
			colB.m_shapeType != B4_CU_SHAPE_COMPOUND_OF_CONVEX_HULLS)
		{
			if (!t.fuseSpheres)
				++others;
			else if (concaveSphereSlot(t, i, c))
				++count;
			continue;
		}

		const bool isCompound = (colB.m_shapeType == B4_CU_SHAPE_COMPOUND_OF_CONVEX_HULLS);
		int childB = rawW;
		if (isCompound)
		{
			const int childType = childB >= 0 ? t.collidables[t.gpuChildShapes[childB].m_shapeIndex].m_shapeType : -1;
			if (childType == B4_CU_SHAPE_SPHERE || childType == B4_CU_SHAPE_CAPSULE)
			{
				if (!t.fuseSpheres)
					++others;
				else if (concaveSphereSlot(t, i, c))
					++count;
				continue;
			}
			if (childB < 0 || childType != B4_CU_SHAPE_CONVEX_HULL)
				continue;
		}

		if (bodyIndexA != cachedBodyA)
		{
			cachedBodyA = bodyIndexA;
			posA = rbA.m_pos;
			posA.w = 0.f;
			rotA = rotationOf(rbA.m_quat);
		}

		const int shapeIndexA = colA.m_shapeIndex;
		const b4_cuConvexPolyhedronData_t& meshA = t.convexShapes[shapeIndexA];
		const b4_cuGpuFace_t& face = t.faces[meshA.m_faceOffset + f];
		const b4_cuFloat4* meshVerts = t.vertices + meshA.m_vertexOffset;
		const int* faceIdx = t.indices + face.m_indexOffset;

		const b4_cuFloat4 v0 = meshVerts[faceIdx[0]];
		const b4_cuFloat4 v1 = meshVerts[faceIdx[1]];
		const b4_cuFloat4 v2 = meshVerts[faceIdx[2]];
		const b4_cuFloat4 triW0 = transformPoint(rotA, posA, v0);
		const b4_cuFloat4 triW1 = transformPoint(rotA, posA, v1);
		const b4_cuFloat4 triW2 = transformPoint(rotA, posA, v2);

		const b4_cuFloat4& aabbMinB = t.aabbsMinMax[(size_t)bodyIndexB * 2];
		const b4_cuFloat4& aabbMaxB = t.aabbsMinMax[(size_t)bodyIndexB * 2 + 1];
		const float triMinX = fminf(triW0.x, fminf(triW1.x, triW2.x));
		const float triMaxX = fmaxf(triW0.x, fmaxf(triW1.x, triW2.x));
		if (triMinX > aabbMaxB.x || triMaxX < aabbMinB.x)
			continue;
		const float triMinZ = fminf(triW0.z, fminf(triW1.z, triW2.z));
		const float triMaxZ = fmaxf(triW0.z, fmaxf(triW1.z, triW2.z));
		if (triMinZ > aabbMaxB.z || triMaxZ < aabbMinB.z)
			continue;
		const float triMinY = fminf(triW0.y, fminf(triW1.y, triW2.y));
		const float triMaxY = fmaxf(triW0.y, fmaxf(triW1.y, triW2.y));
		if (triMinY > aabbMaxB.y || triMaxY < aabbMinB.y)
			continue;

		const int keyChildB = isCompound ? childB : -1;
		if (bodyIndexB != cachedBodyB || keyChildB != cachedChildB)
		{
			cachedBodyB = bodyIndexB;
			cachedChildB = keyChildB;
			posB = rbB.m_pos;
			posB.w = 0.f;
			Quaternion ornB = rbB.m_quat;
			if (isCompound)
			{
				const b4_cuGpuChildShape_t& cs = t.gpuChildShapes[childB];
				b4_cuFloat4 cPos = cs.m_childPosition;
				posB = transform(&cPos, &posB, &ornB);
				posB.w = 0.f;
				ornB = qtMul(ornB, cs.m_childOrientation);
				cachedShapeB = t.collidables[cs.m_shapeIndex].m_shapeIndex;
			}
			else
			{
				cachedShapeB = colB.m_shapeIndex;
			}
			rotB = rotationOf(ornB);
		}

		const int shapeIndexB = cachedShapeB;
		const b4_cuConvexPolyhedronData_t& hullB = t.convexShapes[shapeIndexB];
		const int soaBlocks = t.scratch->localSoaBlocks[(size_t)shapeIndexB];
		const float* soaB = soaBlocks > 0 ? t.scratch->localSoaData.data() + t.scratch->localSoaOffset[(size_t)shapeIndexB] : nullptr;
		const b4_cuFloat4* vertsB = t.vertices + hullB.m_vertexOffset;
		const int numVertsB = hullB.m_numVertices;

		b4_cuSpeculative spec = {t.margin, 0.f, 0, nullptr, t.convexBodies};
		B4_CU_SPECULATIVE_FOR_PAIR(spec, bodyIndexA, bodyIndexB);
		const float margin = spec.convex;

		const b4_cuFloat4 triLocalN = b4_cuMakeFloat4(face.m_plane.x, face.m_plane.y, face.m_plane.z, 0.f);
		const b4_cuFloat4 normalWS = rotate(rotA, triLocalN);
		const b4_cuFloat4 triB0 = invRotate(rotB, triW0 - posB);
		const b4_cuFloat4 triB1 = invRotate(rotB, triW1 - posB);
		const b4_cuFloat4 triB2 = invRotate(rotB, triW2 - posB);
		const b4_cuFloat4 triNB = invRotate(rotB, normalWS);
		const b4_cuFloat4 deltaC2B = (triB0 + triB1 + triB2) * (1.f / 3.f) - hullB.m_localCenter;
		//	A one-sided mesh (b4_cuSpeculative::oneSidedMeshes): no contact with the hull's centre behind the face.
		if (t.spec.oneSidedMeshes && dot3F4(hullB.m_localCenter - triB0, triNB) < -B4_CU_ONE_SIDED_SLOP)
			continue;

		auto testAxisLocalB = [&](const b4_cuFloat4& axis, float& depth) -> bool {
			const float t0 = dot3F4(triB0, axis);
			const float t1 = dot3F4(triB1, axis);
			const float t2 = dot3F4(triB2, axis);
			const float minA = fminf(t0, fminf(t1, t2));
			const float maxA = fmaxf(t0, fmaxf(t1, t2));
			float minB, maxB;
			projectLocalHull8(soaB, soaBlocks, vertsB, numVertsB, axis, minB, maxB);
			if (B4_CU_PROJECTIONS_APART(minA, maxA, minB, maxB, margin))
				return false;
			const float d0 = maxA - minB;
			const float d1 = maxB - minA;
			depth = d0 < d1 ? d0 : d1;
			return true;
		};

		float dmin = FLT_MAX;
		b4_cuFloat4 sepLocalB = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);

		// 1. Triangle face normal (immediate early reject for ~70% of pairs).
		{
			b4_cuFloat4 n = dot3F4(deltaC2B, triNB) < 0.f ? -triNB : triNB;
			const float t0 = dot3F4(triB0, n);
			float minB, maxB;
			projectLocalHull8(soaB, soaBlocks, vertsB, numVertsB, n, minB, maxB);
			if (B4_CU_PROJECTIONS_APART(t0, t0, minB, maxB, margin))
				continue;
			const float d0 = t0 - minB;
			const float d1 = maxB - t0;
			dmin = d0 < d1 ? d0 : d1;
			sepLocalB = n;
		}

		// 2. Triangle edge-plane normals (in local B space).
		const b4_cuFloat4 edgeB[3] = {triB1 - triB0, triB2 - triB1, triB0 - triB2};
		b4_cuFloat4 triEdgeNormB[3];
		bool overlapping = true;
		for (int j = 0; j < 3; ++j)
		{
			const b4_cuFloat4 enRaw = normalize3(cross3(triNB, -edgeB[(j + 2) % 3]));
			triEdgeNormB[j] = enRaw;
			b4_cuFloat4 en = dot3F4(deltaC2B, enRaw) < 0.f ? -enRaw : enRaw;
			float d;
			if (!testAxisLocalB(en, d))
			{
				overlapping = false;
				break;
			}
			if (d < dmin)
			{
				dmin = d;
				sepLocalB = en;
			}
		}
		if (!overlapping)
			continue;

		// 3 + 4. Hull B's face normals, then the edge-edge cross products, all in local B space: eight axes at a time
		//	(concaveSat8: the same values as the scalar loops below, lane by lane), or one at a time.
		const int numFacesB = hullB.m_numFaces;
		const int numEdgesB = hullB.m_numUniqueEdges;
		if (t.sat8 && soaBlocks > 0 && numFacesB + 3 * numEdgesB <= kSat8MaxAxes)
		{
			const uint64_t skip = t.faceSkip[(size_t)shapeIndexB];
			const b4_cuGpuFace_t* facesB = t.faces + hullB.m_faceOffset;
			const b4_cuFloat4* edgesB = t.uniqueEdges + hullB.m_uniqueEdgesOffset;
			Sat8Axes& axes = localSat8;
			axes.count = 0;
			for (int j = 0; j < numFacesB; ++j)
			{
				if (j < 64 && ((skip >> j) & 1))
					continue;
				axes.add(facesB[j].m_plane.x, facesB[j].m_plane.y, facesB[j].m_plane.z, false);
			}
			for (int e0 = 0; e0 < 3; ++e0)
				for (int e1 = 0; e1 < numEdgesB; ++e1)
				{
					const b4_cuFloat4 crossAxis = cross3(edgeB[e0], edgesB[e1]);
					if (fabsf(crossAxis.x) <= 1e-6f && fabsf(crossAxis.y) <= 1e-6f && fabsf(crossAxis.z) <= 1e-6f)
						continue;
					axes.add(crossAxis.x, crossAxis.y, crossAxis.z, true);
				}
			overlapping = concaveSat8(axes, triB0, triB1, triB2, deltaC2B, soaB, numVertsB, margin, dmin, sepLocalB);
		}
		else
		{
			// 3. Hull B face normals (local B space, O(1) opposite-face skip bitmask).
			{
				const uint64_t skip = t.faceSkip[(size_t)shapeIndexB];
				const int numFacesB = hullB.m_numFaces;
				const b4_cuGpuFace_t* facesB = t.faces + hullB.m_faceOffset;
				for (int j = 0; j < numFacesB; ++j)
				{
					if (j < 64 && ((skip >> j) & 1))
						continue;
					const b4_cuFloat4 fn = b4_cuMakeFloat4(facesB[j].m_plane.x, facesB[j].m_plane.y, facesB[j].m_plane.z, 0.f);
					b4_cuFloat4 n = dot3F4(deltaC2B, fn) < 0.f ? -fn : fn;
					float d;
					if (!testAxisLocalB(n, d))
					{
						overlapping = false;
						break;
					}
					if (d < dmin)
					{
						dmin = d;
						sepLocalB = n;
					}
				}
			}
			if (!overlapping)
				continue;

			// 4. Edge-edge cross products (both triangle edges and Hull B unique edges in local B space).
			{
				const int numEdgesB = hullB.m_numUniqueEdges;
				const b4_cuFloat4* edgesB = t.uniqueEdges + hullB.m_uniqueEdgesOffset;
				for (int e0 = 0; e0 < 3 && overlapping; ++e0)
				{
					const b4_cuFloat4 eb0 = edgeB[e0];
					for (int e1 = 0; e1 < numEdgesB; ++e1)
					{
						b4_cuFloat4 crossAxis = cross3(eb0, edgesB[e1]);
						if (fabsf(crossAxis.x) <= 1e-6f && fabsf(crossAxis.y) <= 1e-6f && fabsf(crossAxis.z) <= 1e-6f)
							continue;
						crossAxis = normalize3(crossAxis);
						if (dot3F4(deltaC2B, crossAxis) < 0.f)
							crossAxis = -crossAxis;
						float d;
						if (!testAxisLocalB(crossAxis, d))
						{
							overlapping = false;
							break;
						}
						if (d < dmin)
						{
							dmin = d;
							sepLocalB = crossAxis;
						}
					}
				}
			}
		}
		if (!overlapping)
			continue;

		if (dot3F4(-deltaC2B, sepLocalB) > 0.f)
			sepLocalB = -sepLocalB;

		// Flat internal-edge ghost suppression (exact match to findConcaveSeparatingAxisKernelImpl).
		const int edgeFlags = face.m_edgeFlags;
		if (edgeFlags & (edgeFlags >> 4) & 7)
		{
			const b4_cuFloat4 outwardB = -sepLocalB;
			int crossed = 0, flat = 0;
			for (int k = 0; k < 3; ++k)
			{
				const b4_cuFloat4 edgeOut = normalize3(cross3(edgeB[k], triNB));
				if (dot3F4(outwardB, edgeOut) > 1e-3f)
				{
					crossed |= 1 << k;
					if (B4_MESH_EDGE_IS_FLAT(edgeFlags, k))
						flat |= 1 << k;
				}
			}
			if (crossed && crossed == flat)
			{
				const b4_cuFloat4 faceAxisB = dot3F4(deltaC2B, triNB) < 0.f ? -triNB : triNB;
				const float t0 = dot3F4(triB0, faceAxisB);
				float minB, maxB;
				projectLocalHull8(soaB, soaBlocks, vertsB, numVertsB, faceAxisB, minB, maxB);
				if (B4_CU_PROJECTIONS_APART(t0, t0, minB, maxB, margin))
					continue;
				const float d0 = t0 - minB;
				const float d1 = maxB - t0;
				const float depth = d0 < d1 ? d0 : d1;
				if (depth <= dmin + B4_FLAT_EDGE_FACE_DEPTH_SLACK)
				{
					sepLocalB = faceAxisB;
					dmin = depth;
				}
			}
		}

		const b4_cuFloat4 sepAxis = rotate(rotB, sepLocalB);

		// Find closest face on Hull B (in local B space).
		int closestFaceB = -1;
		float dmaxB = -FLT_MAX;
		const b4_cuGpuFace_t* facesB = t.faces + hullB.m_faceOffset;
		for (int faceB = 0; faceB < hullB.m_numFaces; ++faceB)
		{
			const b4_cuFloat4 nB = b4_cuMakeFloat4(facesB[faceB].m_plane.x, facesB[faceB].m_plane.y, facesB[faceB].m_plane.z, 0.f);
			const float d = dot3F4(nB, sepLocalB);
			if (d > dmaxB)
			{
				dmaxB = d;
				closestFaceB = faceB;
			}
		}
		if (closestFaceB < 0)
			continue;

		// Find closest face on the 5-face triangle (front, back, 3 edge planes) in local B space.
		const b4_cuFloat4 triFaceNormB[5] = {triNB, -triNB, triEdgeNormB[0], triEdgeNormB[1], triEdgeNormB[2]};
		int closestFaceA = 0;
		float dminA = dot3F4(triFaceNormB[0], sepLocalB);
		for (int fA = 1; fA < 5; ++fA)
		{
			const float d = dot3F4(triFaceNormB[fA], sepLocalB);
			if (d < dminA)
			{
				dminA = d;
				closestFaceA = fA;
			}
		}

		const b4_cuGpuFace_t& polyB = facesB[closestFaceB];
		const bool hullReference = (closestFaceA >= 2) && ((edgeFlags & B4_MESH_EDGES_IDENTIFIED) != 0);
		const b4_cuFloat4 triW[3] = {triW0, triW1, triW2};

		int numRef = 0;
		int numIn = 0;
		b4_cuFloat4 refNormal;
		const size_t room = (size_t)(polyB.m_numIndices + 4);
		localScratch.polygonA.resize((size_t)std::max(polyB.m_numIndices, 3));
		localScratch.clipped0.resize(room);
		localScratch.clipped1.resize(room);
		b4_cuFloat4* in = localScratch.clipped0.data();
		b4_cuFloat4* out = localScratch.clipped1.data();

		if (!hullReference)
		{
			refNormal = rotate(rotB, triFaceNormB[closestFaceA]);
			if (closestFaceA == 0)
			{
				numRef = 3;
				localScratch.polygonA[0] = triW[0];
				localScratch.polygonA[1] = triW[1];
				localScratch.polygonA[2] = triW[2];
			}
			else if (closestFaceA == 1)
			{
				numRef = 3;
				localScratch.polygonA[0] = triW[2];
				localScratch.polygonA[1] = triW[1];
				localScratch.polygonA[2] = triW[0];
			}
			else
			{
				const int j = closestFaceA - 2;
				const int prevVertex = (j + 2) % 3;
				numRef = 2;
				localScratch.polygonA[0] = triW[j];
				localScratch.polygonA[1] = triW[prevVertex];
			}
			numIn = polyB.m_numIndices;
			for (int k = 0; k < numIn; ++k)
				in[k] = transformPoint(rotB, posB, vertsB[t.indices[polyB.m_indexOffset + k]]);
		}
		else
		{
			refNormal = rotate(rotB, b4_cuMakeFloat4(polyB.m_plane.x, polyB.m_plane.y, polyB.m_plane.z, 0.f));
			numRef = polyB.m_numIndices;
			for (int k = 0; k < numRef; ++k)
				localScratch.polygonA[(size_t)k] = transformPoint(rotB, posB, vertsB[t.indices[polyB.m_indexOffset + k]]);
			numIn = 3;
			in[0] = triW[0];
			in[1] = triW[1];
			in[2] = triW[2];
		}

		// Clip incident face against reference face's side planes.
		const float minDist = -1e30f, maxDist = 0.02f;
		for (int e0 = 0; e0 < numRef; ++e0)
		{
			const b4_cuFloat4 aw = localScratch.polygonA[(size_t)e0];
			const b4_cuFloat4 bw = localScratch.polygonA[(size_t)((e0 + 1) % numRef)];
			const b4_cuFloat4 planeNormal = -cross3(aw - bw, refNormal);
			const float planeEq = -dot3F4(aw, planeNormal);
			numIn = clipFace(in, numIn, planeNormal, planeEq, out, (int)room);
			b4_cuFloat4* tmp = in;
			in = out;
			out = tmp;
		}

		const float refPlaneEq = -dot3F4(refNormal, localScratch.polygonA[0]);
		int numPoints = 0;
		for (int j = 0; j < numIn; ++j)
		{
			float depth = dot3F4(refNormal, in[j]) + refPlaneEq;
			if (depth <= minDist)
				depth = minDist;
			if (depth <= maxDist)
			{
				b4_cuFloat4 pt = in[j];
				if (hullReference)
					pt = pt - refNormal * depth;
				out[numPoints++] = b4_cuMakeFloat4(pt.x, pt.y, pt.z, depth);
			}
		}

		if (numPoints > 0)
		{
			b4_cuInt4 contactIdx = b4_cuMakeInt4(0, 1, 2, 3);
			const int numReduced = extractManifoldSequentialGlobal(out, numPoints, -sepAxis, &contactIdx);
			if (numReduced > 0)
			{
				c.m_worldNormalOnB = sepAxis;
				c.m_restituitionCoeffCmp = (unsigned short)(0.f * 0xffff);
				c.m_frictionCoeffCmp = (unsigned short)(0.7f * 0xffff);
				c.m_batchIdx = i;
				c.m_bodyAPtrAndSignBit = rbA.m_invMass == 0 ? -bodyIndexA : bodyIndexA;
				c.m_bodyBPtrAndSignBit = rbB.m_invMass == 0 ? -bodyIndexB : bodyIndexB;
				c.m_childIndexA = f;
				c.m_childIndexB = rawW;
				const int idx[4] = {contactIdx.x, contactIdx.y, contactIdx.z, contactIdx.w};
				for (int j = 0; j < numReduced && j < 4; ++j)
					c.m_worldPosB[j] = out[idx[j]];
				GET_NPOINTS(c) = (float)numReduced;
				++count;
			}
		}
	}

	t.scratch->chunkCounts[chunk] = count;
	if (others)
		t.otherPairs->fetch_add(others, std::memory_order_relaxed);
}

void concaveHullCopy(void* context, size_t chunk)
{
	const ConcaveHullTask& t = *static_cast<const ConcaveHullTask*>(context);
	const int first = (int)chunk * kHullPairChunk;
	const int last = std::min(t.numConcavePairs, first + kHullPairChunk);
	int dst = t.firstContact + t.scratch->chunkCounts[chunk];
	for (int i = first; i < last; ++i)
	{
		const b4_cuContact4Data& c = t.scratch->pairContacts[(size_t)i];
		if (!(GET_NPOINTS(c) > 0.f))
			continue;
		if (dst < t.contactCapacity)
			t.contactsOut[dst] = c;
		++dst;
	}
}
}  // namespace

int concaveHullContactsCpu(HullHullCpuScratch& scratch, b4_cuInt4* concavePairs, int numConcavePairs,
						   const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
						   const b4_cuConvexPolyhedronData_t* convexShapes, int numConvexShapes,
						   const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces,
						   const int* indices, const b4_cuGpuChildShape_t* gpuChildShapes,
						   const b4_cuFloat4* aabbsMinMax, const b4_cuSpeculative& speculative,
						   struct b4_cuContact4Data* contactsOut, int* nContactsOut, int contactCapacity)
{
	if (numConcavePairs <= 0)
		return 0;
	//	(the convex reach from the device when set, as the kernels' B4_CU_SPECULATIVE_FROM_DEVICE: host memory here)
	const float speculativeDistance = speculative.convexGpu ? *speculative.convexGpu : speculative.convex;
	const float* convexBodies = speculative.convexBodies;
	static const bool fuseSpheres =
		!getenv("B4_CPU_CONCAVE_SPHERES_FUSED") || atoi(getenv("B4_CPU_CONCAVE_SPHERES_FUSED")) != 0;
	static const bool sat8 = !getenv("B4_CPU_SAT8") || atoi(getenv("B4_CPU_SAT8")) != 0;

	//	Ensure faceSkip is populated for all convex shapes.
	if (scratch.faceSkipShapes != convexShapes || (int)scratch.faceSkip.size() != numConvexShapes ||
		scratch.faceSkipFaces != faces)
	{
		scratch.faceSkip.assign((size_t)numConvexShapes, 0);
		for (int h = 0; h < numConvexShapes; ++h)
		{
			const b4_cuConvexPolyhedronData_t& hull = convexShapes[h];
			const int n = std::min(hull.m_numFaces, 64);
			for (int i = 0; i < n; ++i)
			{
				const b4_cuFloat4& p = faces[hull.m_faceOffset + i].m_plane;
				for (int j = 0; j < i; ++j)
				{
					const b4_cuFloat4& q = faces[hull.m_faceOffset + j].m_plane;
					if (q.x == -p.x && q.y == -p.y && q.z == -p.z && !((scratch.faceSkip[(size_t)h] >> j) & 1))
					{
						scratch.faceSkip[(size_t)h] |= 1ull << i;
						break;
					}
				}
			}
		}
		scratch.faceSkipShapes = convexShapes;
		scratch.faceSkipFaces = faces;
	}

	//	Precompute local-space 8-wide SoA vertices per convex hull (skipping large triangle meshes).
	if (scratch.localSoaShapes != convexShapes || (int)scratch.localSoaOffset.size() != numConvexShapes ||
		scratch.localSoaVertices != vertices)
	{
		scratch.localSoaOffset.assign((size_t)numConvexShapes, 0);
		scratch.localSoaBlocks.assign((size_t)numConvexShapes, 0);
		size_t totalFloats = 0;
		for (int h = 0; h < numConvexShapes; ++h)
		{
			const int n = convexShapes[h].m_numVertices;
			if (n > 0 && n <= 512)
			{
				const int blocks = (n + 7) / 8;
				scratch.localSoaOffset[(size_t)h] = (int)totalFloats;
				scratch.localSoaBlocks[(size_t)h] = blocks;
				totalFloats += (size_t)blocks * 24;
			}
		}
		scratch.localSoaData.resizeNoInit(std::max<size_t>(totalFloats, 1));
		for (int h = 0; h < numConvexShapes; ++h)
		{
			const int blocks = scratch.localSoaBlocks[(size_t)h];
			if (blocks <= 0)
				continue;
			const b4_cuConvexPolyhedronData_t& hull = convexShapes[h];
			const b4_cuFloat4* v = vertices + hull.m_vertexOffset;
			float* base = scratch.localSoaData.data() + scratch.localSoaOffset[(size_t)h];
			for (int i = 0; i < blocks * 8; ++i)
			{
				const b4_cuFloat4 p = v[i < hull.m_numVertices ? i : 0];
				float* bk = base + (size_t)(i / 8) * 24;
				bk[i % 8] = p.x;
				bk[8 + i % 8] = p.y;
				bk[16 + i % 8] = p.z;
			}
		}
		scratch.localSoaShapes = convexShapes;
		scratch.localSoaVertices = vertices;
	}

	const size_t chunks = (size_t)(numConcavePairs + kHullPairChunk - 1) / kHullPairChunk;
	if (scratch.pairContacts.size() < (size_t)numConcavePairs)
		scratch.pairContacts.resize((size_t)numConcavePairs);
	scratch.chunkCounts.resize(chunks);

	std::atomic<int> otherPairs{0};
	const int firstContact = *nContactsOut;
	ConcaveHullTask task{&scratch, concavePairs, numConcavePairs, rigidBodies, collidables, convexShapes, vertices,
						 uniqueEdges, faces, indices, gpuChildShapes, aabbsMinMax, speculativeDistance, convexBodies,
						 speculative, fuseSpheres, sat8, scratch.faceSkip.data(), contactsOut, firstContact,
						 contactCapacity, &otherPairs};
	mmp_cpu::parallelFor(chunks, concaveHullChunk, &task);

	int total = 0;
	for (size_t k = 0; k < chunks; ++k)
	{
		const int n = scratch.chunkCounts[k];
		scratch.chunkCounts[k] = total;
		total += n;
	}
	if (total > 0)
		mmp_cpu::parallelFor(chunks, concaveHullCopy, &task);
	*nContactsOut += total;
	return otherPairs.load(std::memory_order_relaxed);
}

namespace
{
//	--- compoundHullContactsCpu: fused CPU SAT + clipping + 4-point reduction for compound child hull pairs ---

inline bool compoundSatCacheKey(int bodyA, int childA, int bodyB, int childB, bool* swapped,
								unsigned long long* outKey)
{
	const unsigned ua = (unsigned)bodyA, ub = (unsigned)bodyB;
	const unsigned ca = (unsigned)(childA + 1), cb = (unsigned)(childB + 1);
	if ((ua | ub | ca | cb) >= 65536u)
		return false;
	const unsigned pa = (ua << 16) | ca;
	const unsigned pb = (ub << 16) | cb;
	*swapped = pa > pb;
	const unsigned lo = *swapped ? pb : pa;
	const unsigned hi = *swapped ? pa : pb;
	const unsigned long long k = ((unsigned long long)lo << 32) | hi;
	if (k == B4_SAT_CACHE_EMPTY)
		return false;
	*outKey = k;
	return true;
}

//	Project a hull in world space using its precomputed local-space 8-wide SoA vertices (zero per-pair vertex
//	transforms when checking a cached separating axis!).
inline void projectLocalAsWorld(const HullInWorld& h, const float* localSoa, int localBlocks,
								const b4_cuFloat4* vertices, const b4_cuFloat4& axisWS, float& mn, float& mx)
{
	const b4_cuFloat4 localAxis = invRotate(h.rotation, axisWS);
	projectLocalHull8(localSoa, localBlocks, vertices + h.hull->m_vertexOffset, h.hull->m_numVertices, localAxis, mn,
					  mx);
	const float off = dot3F4(h.pos, axisWS);
	mn += off;
	mx += off;
}

//	Fast cached-axis test using precomputed local-space SoA vertices (skips toWorld completely on separated pairs).
inline int cachedAxisLocal(const b4_cuSatCacheEntry& e, bool axisInB, const HullInWorld& a, const HullInWorld& b,
						   const b4_cuQuat& ornA, const b4_cuQuat& ornB, const float* soaA, int blocksA,
						   const float* soaB, int blocksB, const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges,
						   const b4_cuGpuFace_t* faces, float margin, b4_cuFloat4& axis, float& separation)
{
	if (e.type == B4_SAT_AXIS_EDGES)
	{
		if (!b4_cuGaussMapEdgePair(a.hull, b.hull, a.pos, ornA, b.pos, ornB, uniqueEdges, e.indexA, e.indexB, &axis,
								   &separation))
			return -1;
		return separation > margin ? 0 : 1;
	}
	if (e.type == B4_SAT_AXIS_FACE_A && e.indexA < a.hull->m_numFaces)
		axis = rotate(a.rotation, faces[a.hull->m_faceOffset + e.indexA].m_plane);
	else if (e.type == B4_SAT_AXIS_FACE_B && e.indexB < b.hull->m_numFaces)
		axis = rotate(b.rotation, faces[b.hull->m_faceOffset + e.indexB].m_plane);
	else if (e.type == B4_SAT_AXIS_NORMAL)
		axis = rotate(axisInB ? b.rotation : a.rotation, b4_cuMakeFloat4(e.normal[0], e.normal[1], e.normal[2], 0.f));
	else
		return -1;
	float min0, max0, min1, max1;
	projectLocalAsWorld(a, soaA, blocksA, vertices, axis, min0, max0);
	projectLocalAsWorld(b, soaB, blocksB, vertices, axis, min1, max1);
	const float d0 = max0 - min1, d1 = max1 - min0;
	separation = -(d0 < d1 ? d0 : d1);
	return B4_CU_PROJECTIONS_APART(min0, max0, min1, max1, margin) ? 0 : 1;
}

//	Box3D face query using pre-transformed 8-wide world-space SoA vertices and 3x3 rotation matrices.
inline float faceQueryWorld(const HullInWorld& ref, const HullInWorld& other, const b4_cuGpuFace_t* faces,
							int* bestFace)
{
	using b4_cpu::Float8;
	using b4_cpu::loadu8;
	using b4_cpu::splat8;
	using b4_cpu::vmin8;
	float best = -FLT_MAX;
	*bestFace = -1;
	for (int f = 0; f < ref.hull->m_numFaces; f++)
	{
		const b4_cuGpuFace_t& face = faces[ref.hull->m_faceOffset + f];
		if (face.m_numIndices < 3)
			continue;
		const b4_cuFloat4 nW = rotate(ref.rotation, face.m_plane);
		const Float8 ax = splat8(nW.x), ay = splat8(nW.y), az = splat8(nW.z);
		const float* v = other.soa;
		Float8 mn = loadu8(v) * ax + loadu8(v + 8) * ay + loadu8(v + 16) * az;
		for (int k = 1; k < other.blocks; k++)
		{
			const float* bk = v + (size_t)k * 24;
			mn = vmin8(loadu8(bk) * ax + loadu8(bk + 8) * ay + loadu8(bk + 16) * az, mn);
		}
		float minO, dummy1, dummy2, dummy3;
		b4_cpu::hminmaxPair8(mn, mn, mn, mn, minO, dummy1, dummy2, dummy3);
		const float separation = minO - dot3F4(nW, ref.pos) + face.m_plane.w;
		if (separation > best)
		{
			best = separation;
			*bestFace = f;
		}
	}
	return best;
}

inline int incidentFaceWorld(const HullInWorld& h, const b4_cuFloat4& refNormal, const b4_cuGpuFace_t* faces)
{
	int best = -1;
	float dmin = FLT_MAX;
	for (int f = 0; f < h.hull->m_numFaces; f++)
	{
		const b4_cuGpuFace_t& face = faces[h.hull->m_faceOffset + f];
		if (face.m_numIndices < 3)
			continue;
		const float d = dot3F4(rotate(h.rotation, face.m_plane), refNormal);
		if (d < dmin)
		{
			dmin = d;
			best = f;
		}
	}
	return best;
}

//	Exact equivalent of b4_cuChooseClipFeature using HullInWorld's pre-transformed 8-wide SoA vertices.
inline b4_cuClipFeature chooseClipFeatureWorld(b4_cuFloat4 sep, const HullInWorld& a, Quaternion ornA,
											   const HullInWorld& b, Quaternion ornB, const b4_cuFloat4* vertices,
											   const b4_cuGpuFace_t* faces, const int* indices)
{
	b4_cuClipFeature out;
	out.hasEdgePoint = false;
	sep.w = 0.f;
	int faceQA = -1, faceQB = -1;
	const float sepA = faceQueryWorld(a, b, faces, &faceQA);
	const float sepB = faceQueryWorld(b, a, faces, &faceQB);
	float minA, maxA, minB, maxB;
	project2(a, b, sep, minA, maxA, minB, maxB);
	const float axisSeparation = minA - maxB;
	const float faceSeparation = fmaxf(sepA, sepB);
	out.faceSeparation = faceSeparation;
	out.edgeSeparation = axisSeparation;
	out.slop = fminf(0.005f, 0.1f * fminf(maxA - minA, maxB - minB));
	if (faceQB >= 0 && (faceQA < 0 || sepB > sepA))
	{
		out.kind = B4_CLIP_FEATURE_FACE_B;
		out.faceB = faceQB;
		out.normal = rotate(b.rotation, faces[b.hull->m_faceOffset + faceQB].m_plane);
		out.faceA = incidentFaceWorld(a, out.normal, faces);
	}
	else
	{
		out.kind = B4_CLIP_FEATURE_FACE_A;
		out.faceA = faceQA;
		out.normal = -rotate(a.rotation, faces[a.hull->m_faceOffset + (faceQA >= 0 ? faceQA : 0)].m_plane);
		out.faceB = incidentFaceWorld(b, -out.normal, faces);
	}
	out.normal.w = 0.f;
	if (axisSeparation > faceSeparation + 1e-6f)
	{
		const b4_cuFloat4 sepInA = invRotate(a.rotation, sep);
		const b4_cuFloat4 sepInB = invRotate(b.rotation, sep);
		b4_cuFloat4 a0, a1, b0, b1;
		if (b4_cuSupportEdge(a.hull, -sepInA, vertices, faces, indices, &a0, &a1) &&
			b4_cuSupportEdge(b.hull, sepInB, vertices, faces, indices, &b0, &b1))
		{
			a0 = transformPoint(a.rotation, a.pos, a0);
			a1 = transformPoint(a.rotation, a.pos, a1);
			b0 = transformPoint(b.rotation, b.pos, b0);
			b1 = transformPoint(b.rotation, b.pos, b1);
			const b4_cuFloat4 ea = a1 - a0, eb = b1 - b0, r = a0 - b0;
			const float aa = dot3F4(ea, ea), bb = dot3F4(eb, eb), ab = dot3F4(ea, eb);
			const float c = dot3F4(ea, r), f = dot3F4(eb, r);
			const float denom = aa * bb - ab * ab;
			if (denom > 1e-12f * aa * bb)
			{
				const float s = (ab * f - c * bb) / denom, t = (aa * f - ab * c) / denom;
				if (s >= 0.f && s <= 1.f && t >= 0.f && t <= 1.f)
				{
					const b4_cuFloat4 onA = a0 + ea * s, onB = b0 + eb * t;
					out.edgePoint = onB;
					out.edgePoint.w = dot3F4(onA - onB, sep);
					out.hasEdgePoint = true;
				}
			}
		}
		if (!out.hasEdgePoint &&
			((axisSeparation > 0.f && faceSeparation <= 0.f) || (axisSeparation > faceSeparation + out.slop)))
		{
			int bestV = 0;
			float bestD = -FLT_MAX;
			for (int v = 0; v < b.hull->m_numVertices; v++)
			{
				const float d = dot3F4(sepInB, vertices[b.hull->m_vertexOffset + v]);
				if (d > bestD)
				{
					bestD = d;
					bestV = v;
				}
			}
			const b4_cuFloat4 onB = transformPoint(b.rotation, b.pos, vertices[b.hull->m_vertexOffset + bestV]);
			out.edgePoint = b4_cuMakeFloat4(onB.x, onB.y, onB.z, axisSeparation);
			out.hasEdgePoint = true;
		}
	}
	(void)ornA;
	(void)ornB;
	return out;
}

struct CompoundHullTask
{
	HullHullCpuScratch* scratch;
	const b4_cuInt4* compoundPairs;
	int numCompoundPairs;
	const b4_cuRigidBodyData_t* rigidBodies;
	const b4_cuCollidable_t* collidables;
	const b4_cuConvexPolyhedronData_t* convexShapes;
	const b4_cuFloat4* vertices;
	const b4_cuFloat4* uniqueEdges;
	const b4_cuGpuFace_t* faces;
	const int* indices;
	const b4_cuGpuChildShape_t* gpuChildShapes;
	float speculativeDistance;
	const float* convexBodies;
	const uint64_t* faceSkip;
	b4_cuSatCache satCache;
	b4_cuFloat4* gpuCompoundSepNormalsOut;
	int* gpuHasCompoundSepNormalsOut;
	b4_cuContact4Data* contactsOut;
	int firstContact;
	int contactCapacity;
	std::atomic<int>* otherPairs;
};

void compoundHullChunk(void* context, size_t chunk)
{
	const CompoundHullTask& t = *static_cast<const CompoundHullTask*>(context);
	thread_local HullPairScratch scratch;
	const int first = (int)chunk * kHullPairChunk;
	const int last = std::min(t.numCompoundPairs, first + kHullPairChunk);
	const bool cacheOn = t.satCache.capacity > 0;
	const b4_cuSatCacheTables tables = cacheOn ? b4_cuSatCacheResolve(t.satCache) : b4_cuSatCacheTables{};
	const bool clipBox3d = b4_cuClipBox3dEnabled();
	const float* localSoaData = t.scratch->localSoaData.data();
	const int* localSoaOffset = t.scratch->localSoaOffset.data();
	const int* localSoaBlocks = t.scratch->localSoaBlocks.data();
	int count = 0, others = 0;

	for (int i = first; i < last; ++i)
	{
		b4_cuContact4Data& c = t.scratch->pairContacts[(size_t)i];
		GET_NPOINTS(c) = 0.f;
		t.gpuHasCompoundSepNormalsOut[i] = 0;

		const b4_cuInt4 pair = t.compoundPairs[i];
		const int bodyA = pair.x, bodyB = pair.y;
		const int childA = pair.z, childB = pair.w;
		const b4_cuRigidBodyData_t& rbA = t.rigidBodies[bodyA];
		const b4_cuRigidBodyData_t& rbB = t.rigidBodies[bodyB];

		const int colIdxA = childA >= 0 ? t.gpuChildShapes[childA].m_shapeIndex : rbA.m_collidableIdx;
		const int colIdxB = childB >= 0 ? t.gpuChildShapes[childB].m_shapeIndex : rbB.m_collidableIdx;
		const b4_cuCollidable_t& colA = t.collidables[colIdxA];
		const b4_cuCollidable_t& colB = t.collidables[colIdxB];
		if (colA.m_shapeType != B4_CU_SHAPE_CONVEX_HULL || colB.m_shapeType != B4_CU_SHAPE_CONVEX_HULL)
		{
			++others;
			continue;
		}

		b4_cuFloat4 posA = rbA.m_pos, ornA = rbA.m_quat;
		if (childA >= 0)
		{
			const b4_cuFloat4 childPosA = t.gpuChildShapes[childA].m_childPosition;
			const b4_cuFloat4 childOrnA = t.gpuChildShapes[childA].m_childOrientation;
			posA = qtRotate(ornA, childPosA) + posA;
			ornA = qtMul(ornA, childOrnA);
		}
		b4_cuFloat4 posB = rbB.m_pos, ornB = rbB.m_quat;
		if (childB >= 0)
		{
			const b4_cuFloat4 childPosB = t.gpuChildShapes[childB].m_childPosition;
			const b4_cuFloat4 childOrnB = t.gpuChildShapes[childB].m_childOrientation;
			posB = qtRotate(ornB, childPosB) + posB;
			ornB = qtMul(ornB, childOrnB);
		}
		posA.w = 0.f;
		posB.w = 0.f;

		b4_cuSpeculative spec = {t.speculativeDistance, 0.f, 0, nullptr, t.convexBodies};
		B4_CU_SPECULATIVE_FOR_PAIR(spec, bodyA, bodyB);
		const float margin = spec.convex;

		const int shapeA = colA.m_shapeIndex, shapeB = colB.m_shapeIndex;
		const b4_cuConvexPolyhedronData_t* hullA = &t.convexShapes[shapeA];
		const b4_cuConvexPolyhedronData_t* hullB = &t.convexShapes[shapeB];
		HullInWorld a{hullA, rotationOf(ornA), posA, nullptr, 0};
		HullInWorld b{hullB, rotationOf(ornB), posB, nullptr, 0};
		const b4_cuFloat4 deltaC2 =
			transformPoint(a.rotation, a.pos, hullA->m_localCenter) -
			transformPoint(b.rotation, b.pos, hullB->m_localCenter);

		bool swapped = false;
		unsigned long long key = 0ull;
		const bool canCache = cacheOn && compoundSatCacheKey(bodyA, childA, bodyB, childB, &swapped, &key);
		const b4_cuSatCacheEntry* cached =
			canCache ? b4_cuSatCacheFind(tables.prevKeys, tables.prevEntries, tables.prevCapacity, key) : nullptr;

		b4_cuFloat4 sep = b4_cuMakeFloat4(1.f, 0.f, 0.f, 0.f);
		float dmin = FLT_MAX;
		b4_cuSatCacheEntry entry;
		entry.type = B4_SAT_AXIS_NONE;
		bool haveEntry = false, taken = false, overlapping = true, decided = false;

		if (cached)
		{
			bool axisInB = false;
			b4_cuSatCacheEntry e;
			b4_cuFloat4 axis;
			float separation = 0.f;
			const int blocksA = localSoaBlocks[shapeA], blocksB = localSoaBlocks[shapeB];
			const float* soaA = blocksA > 0 ? localSoaData + localSoaOffset[shapeA] : nullptr;
			const float* soaB = blocksB > 0 ? localSoaData + localSoaOffset[shapeB] : nullptr;
			const int verdict =
				b4_cuSatCacheForPair(*cached, swapped, shapeA, shapeB, &e, &axisInB)
					? cachedAxisLocal(e, axisInB, a, b, ornA, ornB, soaA, blocksA, soaB, blocksB, t.vertices,
									  t.uniqueEdges, t.faces, margin, axis, separation)
					: -1;
			if (verdict == 0 || (verdict == 1 && fabsf(separation - e.separation) < t.satCache.slop))
			{
				entry = b4_cuSatCacheMake(e.type, e.indexA, e.indexB, separation, axis, ornA, ornB, swapped, true,
										  shapeA, shapeB);
				haveEntry = decided = true;
				overlapping = (verdict == 1);
				taken = overlapping;
				if (dot3F4(-deltaC2, axis) > 0.f)
					axis = -axis;
				sep = axis;
				dmin = -separation;
			}
		}

		if (decided && !overlapping)
		{
			if (haveEntry)
				b4_cuSatCacheInsert(tables.nextKeys, tables.nextEntries, tables.nextCapacity, key, entry,
									t.satCache.overflow);
			continue;
		}

		toWorld(a, t.vertices, scratch.soaA);
		toWorld(b, t.vertices, scratch.soaB);

		if (!decided)
		{
			int faceA = -1, faceB = -1;
			overlapping = faceAxes(a, b, t.faces, t.faceSkip[shapeA], deltaC2, margin, sep, dmin, faceA);
			if (!overlapping && faceA >= 0 && canCache)
				entry = b4_cuSatCacheMake(B4_SAT_AXIS_FACE_A, faceA, 0, FLT_MAX,
										  rotate(a.rotation, t.faces[hullA->m_faceOffset + faceA].m_plane), ornA, ornB,
										  swapped, false, shapeA, shapeB);
			if (overlapping)
			{
				overlapping = faceAxes(b, a, t.faces, t.faceSkip[shapeB], deltaC2, margin, sep, dmin, faceB);
				if (!overlapping && faceB >= 0 && canCache)
					entry = b4_cuSatCacheMake(B4_SAT_AXIS_FACE_B, 0, faceB, FLT_MAX,
											  rotate(b.rotation, t.faces[hullB->m_faceOffset + faceB].m_plane), ornA,
											  ornB, swapped, false, shapeA, shapeB);
			}
			haveEntry = canCache && entry.type != B4_SAT_AXIS_NONE;
			if (overlapping)
			{
				if (canCache)
				{
					entry = b4_cuSatCacheMake(faceB >= 0 ? B4_SAT_AXIS_FACE_B : B4_SAT_AXIS_FACE_A, faceA,
											  faceB >= 0 ? faceB : 0, -dmin, sep, ornA, ornB, swapped, false, shapeA,
											  shapeB);
					haveEntry = faceA >= 0;
				}
				const float faceDmin = dmin;
				if (b4_cuGaussMapPreferred(hullA, hullB, t.uniqueEdges))
				{
					int edgePair[2] = {-1, -1};
					float edgeSeparation = FLT_MAX;
					overlapping = b4_cuGaussMapEdgeAxes(hullA, hullB, a.pos, ornA, b.pos, ornB, t.uniqueEdges, &sep,
														&dmin, margin, 0, 1, edgePair, &edgeSeparation);
					if (overlapping && dot3F4(-deltaC2, sep) > 0.f)
						sep = -sep;
					if (canCache && edgePair[0] >= 0 && (!overlapping || dmin < faceDmin))
					{
						entry = b4_cuSatCacheMake(B4_SAT_AXIS_EDGES, edgePair[0], edgePair[1],
												  overlapping ? -dmin : edgeSeparation, sep, ornA, ornB, swapped, false,
												  shapeA, shapeB);
						haveEntry = true;
					}
				}
				else
				{
					scratch.edgesB.resize((size_t)std::max(hullB->m_numUniqueEdges, 1));
					overlapping = edgeAxes(a, b, t.uniqueEdges, deltaC2, margin, scratch.edgesB.data(), sep, dmin);
					if (canCache && !overlapping)
						haveEntry = false;
					else if (canCache && dmin < faceDmin)
						entry = b4_cuSatCacheMake(B4_SAT_AXIS_NORMAL, 0, 0, -dmin, sep, ornA, ornB, swapped, false,
												  shapeA, shapeB);
				}
			}
		}

		if (!overlapping)
		{
			if (haveEntry)
				b4_cuSatCacheInsert(tables.nextKeys, tables.nextEntries, tables.nextCapacity, key, entry,
									t.satCache.overflow);
			continue;
		}

		int numPoints = 0;
		b4_cuFloat4* points = nullptr;
		b4_cuFloat4 contactNormal = sep;
		if (clipBox3d)
		{
			const float minDist = -1e30f, maxDist = 0.02f;
			const b4_cuClipFeature feature =
				chooseClipFeatureWorld(sep, a, ornA, b, ornB, t.vertices, t.faces, t.indices);
			//	If a cached axis looked close, verify no face strictly separates the hulls past margin.
			if (taken && feature.faceSeparation > margin)
			{
				if (canCache)
				{
					const bool refIsB = feature.kind == B4_CLIP_FEATURE_FACE_B;
					const b4_cuSatCacheEntry sepEntry = b4_cuSatCacheMake(
						refIsB ? B4_SAT_AXIS_FACE_B : B4_SAT_AXIS_FACE_A, refIsB ? 0 : feature.faceA,
						refIsB ? feature.faceB : 0, FLT_MAX, feature.normal, ornA, ornB, swapped, false, shapeA,
						shapeB);
					b4_cuSatCacheInsert(tables.nextKeys, tables.nextEntries, tables.nextCapacity, key, sepEntry,
										t.satCache.overflow);
				}
				continue;
			}
			contactNormal = feature.normal;
			const bool refIsB = feature.kind == B4_CLIP_FEATURE_FACE_B;
			const HullInWorld& ref = refIsB ? b : a;
			const HullInWorld& inc = refIsB ? a : b;
			const int refFace = refIsB ? feature.faceB : feature.faceA;
			const int incFace = refIsB ? feature.faceA : feature.faceB;
			if (refFace >= 0 && incFace >= 0)
			{
				const b4_cuGpuFace_t& fr = t.faces[ref.hull->m_faceOffset + refFace];
				const b4_cuGpuFace_t& fi = t.faces[inc.hull->m_faceOffset + incFace];
				const int numRef = fr.m_numIndices;
				int numIn = fi.m_numIndices;
				const size_t room = (size_t)(numRef + numIn + 1);
				scratch.polygonA.resize((size_t)std::max(numRef, 1));
				scratch.clipped0.resize(room);
				scratch.clipped1.resize(room);
				const b4_cuFloat4 refNormal = rotate(ref.rotation, fr.m_plane);
				for (int k = 0; k < numRef; ++k)
					scratch.polygonA[(size_t)k] = transformPoint(
						ref.rotation, ref.pos, t.vertices[ref.hull->m_vertexOffset + t.indices[fr.m_indexOffset + k]]);
				b4_cuFloat4* in = scratch.clipped0.data();
				b4_cuFloat4* out = scratch.clipped1.data();
				for (int k = 0; k < numIn; ++k)
					in[k] = transformPoint(
						inc.rotation, inc.pos, t.vertices[inc.hull->m_vertexOffset + t.indices[fi.m_indexOffset + k]]);
				for (int e0 = 0; e0 < numRef; ++e0)
				{
					const b4_cuFloat4 aw = scratch.polygonA[(size_t)e0];
					const b4_cuFloat4 bw = scratch.polygonA[(size_t)((e0 + 1) % numRef)];
					const b4_cuFloat4 planeNormal = -cross3(aw - bw, refNormal);
					numIn = clipFace(in, numIn, planeNormal, -dot3F4(aw, planeNormal), out, (int)room);
					b4_cuFloat4* tmp = in;
					in = out;
					out = tmp;
				}
				if (numRef > 0)
				{
					const float planeEq = -dot3F4(refNormal, scratch.polygonA[0]);
					for (int j = 0; j < numIn; ++j)
					{
						float depth = dot3F4(refNormal, in[j]) + planeEq;
						if (depth <= minDist)
							depth = minDist;
						if (depth <= maxDist)
						{
							b4_cuFloat4 p = in[j];
							if (refIsB)
								p = p - refNormal * depth;
							out[numPoints++] = b4_cuMakeFloat4(p.x, p.y, p.z, depth);
						}
					}
					points = out;
				}
			}
			float clipSeparation = FLT_MAX;
			for (int k = 0; k < numPoints; ++k)
				clipSeparation = fminf(clipSeparation, points[k].w);
			if (b4_cuUseEdgePoint(feature, numPoints, clipSeparation))
			{
				scratch.clipped1.resize(std::max<size_t>(scratch.clipped1.size(), 1));
				scratch.clipped1[0] = feature.edgePoint;
				points = scratch.clipped1.data();
				numPoints = 1;
				contactNormal = sep;
			}
		}
		else
		{
			int closestFaceB = -1;
			float dmax = -FLT_MAX;
			for (int face = 0; face < hullB->m_numFaces; ++face)
			{
				const float d = dot3F4(rotate(b.rotation, t.faces[hullB->m_faceOffset + face].m_plane), sep);
				if (d > dmax)
				{
					dmax = d;
					closestFaceB = face;
				}
			}
			int closestFaceA = -1;
			b4_cuFloat4 normalA = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
			float dminA = FLT_MAX;
			for (int face = 0; face < hullA->m_numFaces; ++face)
			{
				const b4_cuFloat4 n = rotate(a.rotation, t.faces[hullA->m_faceOffset + face].m_plane);
				const float d = dot3F4(n, sep);
				if (d < dminA)
				{
					dminA = d;
					closestFaceA = face;
					normalA = n;
				}
			}
			if (closestFaceA >= 0 && closestFaceB >= 0)
			{
				const b4_cuGpuFace_t& polyB = t.faces[hullB->m_faceOffset + closestFaceB];
				const b4_cuGpuFace_t& polyA = t.faces[hullA->m_faceOffset + closestFaceA];
				const int numA = polyA.m_numIndices;
				int numIn = polyB.m_numIndices;
				const size_t room = (size_t)(numIn + numA + 1);
				scratch.polygonA.resize((size_t)std::max(numA, 1));
				scratch.clipped0.resize(room);
				scratch.clipped1.resize(room);
				b4_cuFloat4* in = scratch.clipped0.data();
				b4_cuFloat4* out = scratch.clipped1.data();
				for (int k = 0; k < numIn; ++k)
					in[k] = transformPoint(b.rotation, b.pos,
										   t.vertices[hullB->m_vertexOffset + t.indices[polyB.m_indexOffset + k]]);
				for (int k = 0; k < numA; ++k)
					scratch.polygonA[(size_t)k] = transformPoint(
						a.rotation, a.pos, t.vertices[hullA->m_vertexOffset + t.indices[polyA.m_indexOffset + k]]);
				const float minDist = -1e30f, maxDist = 0.02f;
				if (numA > 0)
				{
					for (int e0 = 0; e0 < numA; ++e0)
					{
						const b4_cuFloat4 aw = scratch.polygonA[(size_t)e0];
						const b4_cuFloat4 bw = scratch.polygonA[(size_t)((e0 + 1) % numA)];
						const b4_cuFloat4 planeNormal = -cross3(aw - bw, normalA);
						numIn = clipFace(in, numIn, planeNormal, -dot3F4(aw, planeNormal), out, (int)room);
						b4_cuFloat4* tmp = in;
						in = out;
						out = tmp;
					}
					const float planeEq = -dot3F4(normalA, scratch.polygonA[0]);
					for (int j = 0; j < numIn; ++j)
					{
						float depth = dot3F4(normalA, in[j]) + planeEq;
						if (depth <= minDist)
							depth = minDist;
						if (depth <= maxDist)
							out[numPoints++] = b4_cuMakeFloat4(in[j].x, in[j].y, in[j].z, depth);
					}
					points = out;
				}
			}
		}

		//	Record kept pair normal/flag for DAT keptPairs (matching processCompoundPairsKernelOne).
		t.gpuCompoundSepNormalsOut[i] = sep;
		t.gpuHasCompoundSepNormalsOut[i] = 1;

		if (haveEntry && !(taken && numPoints == 0))
			b4_cuSatCacheInsert(tables.nextKeys, tables.nextEntries, tables.nextCapacity, key, entry,
								t.satCache.overflow);

		if (numPoints > 0)
		{
			b4_cuInt4 contactIdx = b4_cuMakeInt4(0, 1, 2, 3);
			const int numReduced = extractManifoldSequentialGlobal(points, numPoints, -contactNormal, &contactIdx);
			c.m_worldNormalOnB = contactNormal;
			c.m_restituitionCoeffCmp = (unsigned short)(0.f * 0xffff);
			c.m_frictionCoeffCmp = (unsigned short)(0.7f * 0xffff);
			c.m_batchIdx = i;
			c.m_bodyAPtrAndSignBit = rbA.m_invMass == 0.f ? -bodyA : bodyA;
			c.m_bodyBPtrAndSignBit = rbB.m_invMass == 0.f ? -bodyB : bodyB;
			c.m_childIndexA = childA;
			c.m_childIndexB = childB;
			c.m_unused1 = 0;
			c.m_unused2 = 0;
			const int idx[4] = {contactIdx.x, contactIdx.y, contactIdx.z, contactIdx.w};
			for (int j = 0; j < numReduced && j < 4; ++j)
				c.m_worldPosB[j] = points[idx[j]];
			GET_NPOINTS(c) = (float)numReduced;
			++count;
		}
	}
	t.scratch->chunkCounts[chunk] = count;
	if (others)
		t.otherPairs->fetch_add(others, std::memory_order_relaxed);
}

void compoundHullCopy(void* context, size_t chunk)
{
	const CompoundHullTask& t = *static_cast<const CompoundHullTask*>(context);
	const int first = (int)chunk * kHullPairChunk;
	const int last = std::min(t.numCompoundPairs, first + kHullPairChunk);
	int dst = t.firstContact + t.scratch->chunkCounts[chunk];
	for (int i = first; i < last; ++i)
	{
		const b4_cuContact4Data& c = t.scratch->pairContacts[(size_t)i];
		if (!(GET_NPOINTS(c) > 0.f))
			continue;
		if (dst < t.contactCapacity)
			t.contactsOut[dst] = c;
		++dst;
	}
}
}  // namespace

int compoundHullContactsCpu(HullHullCpuScratch& scratch, const b4_cuInt4* compoundPairs, int numCompoundPairs,
							const b4_cuRigidBodyData_t* rigidBodies, const b4_cuCollidable_t* collidables,
							const b4_cuConvexPolyhedronData_t* convexShapes, int numConvexShapes,
							const b4_cuFloat4* vertices, const b4_cuFloat4* uniqueEdges, const b4_cuGpuFace_t* faces,
							const int* indices, const b4_cuGpuChildShape_t* gpuChildShapes,
							const b4_cuSpeculative& speculative, b4_cuFloat4* gpuCompoundSepNormalsOut,
							int* gpuHasCompoundSepNormalsOut, struct b4_cuContact4Data* contactsOut, int* nContactsOut,
							int contactCapacity)
{
	if (numCompoundPairs <= 0)
		return 0;
	const float speculativeDistance = speculative.convexGpu ? *speculative.convexGpu : speculative.convex;
	const float* convexBodies = speculative.convexBodies;

	//	Ensure faceSkip is populated for all convex shapes.
	if (scratch.faceSkipShapes != convexShapes || (int)scratch.faceSkip.size() != numConvexShapes ||
		scratch.faceSkipFaces != faces)
	{
		scratch.faceSkip.assign((size_t)numConvexShapes, 0);
		for (int h = 0; h < numConvexShapes; ++h)
		{
			const b4_cuConvexPolyhedronData_t& hull = convexShapes[h];
			const int n = std::min(hull.m_numFaces, 64);
			for (int i = 0; i < n; ++i)
			{
				const b4_cuFloat4& p = faces[hull.m_faceOffset + i].m_plane;
				for (int j = 0; j < i; ++j)
				{
					const b4_cuFloat4& q = faces[hull.m_faceOffset + j].m_plane;
					if (q.x == -p.x && q.y == -p.y && q.z == -p.z && !((scratch.faceSkip[(size_t)h] >> j) & 1))
					{
						scratch.faceSkip[(size_t)h] |= 1ull << i;
						break;
					}
				}
			}
		}
		scratch.faceSkipShapes = convexShapes;
		scratch.faceSkipFaces = faces;
	}

	//	Precompute local-space 8-wide SoA vertices per convex hull (enables O(1) cached-axis checks without toWorld).
	if (scratch.localSoaShapes != convexShapes || (int)scratch.localSoaOffset.size() != numConvexShapes ||
		scratch.localSoaVertices != vertices)
	{
		scratch.localSoaOffset.assign((size_t)numConvexShapes, 0);
		scratch.localSoaBlocks.assign((size_t)numConvexShapes, 0);
		size_t totalFloats = 0;
		for (int h = 0; h < numConvexShapes; ++h)
		{
			const int n = convexShapes[h].m_numVertices;
			if (n > 0 && n <= 512)
			{
				const int blocks = (n + 7) / 8;
				scratch.localSoaOffset[(size_t)h] = (int)totalFloats;
				scratch.localSoaBlocks[(size_t)h] = blocks;
				totalFloats += (size_t)blocks * 24;
			}
		}
		scratch.localSoaData.resizeNoInit(std::max<size_t>(totalFloats, 1));
		for (int h = 0; h < numConvexShapes; ++h)
		{
			const int blocks = scratch.localSoaBlocks[(size_t)h];
			if (blocks <= 0)
				continue;
			const b4_cuConvexPolyhedronData_t& hull = convexShapes[h];
			const b4_cuFloat4* v = vertices + hull.m_vertexOffset;
			float* base = scratch.localSoaData.data() + scratch.localSoaOffset[(size_t)h];
			for (int i = 0; i < blocks * 8; ++i)
			{
				const b4_cuFloat4 p = v[i < hull.m_numVertices ? i : 0];
				float* bk = base + (size_t)(i / 8) * 24;
				bk[i % 8] = p.x;
				bk[8 + i % 8] = p.y;
				bk[16 + i % 8] = p.z;
			}
		}
		scratch.localSoaShapes = convexShapes;
		scratch.localSoaVertices = vertices;
	}

	//	Separate SAT cache tables for compound child pairs (so hullHullContactsCpu's tables stay untouched).
	b4_cuSatCache satCache = {};
	if (!scratch.satCacheOn)
	{
		scratch.compoundSatCapacity[0] = scratch.compoundSatCapacity[1] = 0;
	}
	else
	{
		const int prev = scratch.compoundSatCurrent, cur = 1 - prev;
		if (scratch.compoundSatCapacity[cur] < 2 * numCompoundPairs)
		{
			int capacity = std::max(1024, 2 * scratch.compoundSatCapacity[cur]);
			while (capacity < 2 * numCompoundPairs)
				capacity <<= 1;
			scratch.compoundSatKeys[cur].resizeNoInit((size_t)capacity);
			scratch.compoundSatEntries[cur].resizeNoInit((size_t)capacity);
			std::fill(scratch.compoundSatKeys[cur].data(), scratch.compoundSatKeys[cur].data() + capacity,
					  B4_SAT_CACHE_EMPTY);
			scratch.compoundSatCapacity[cur] = capacity;
		}
		const int capacity = scratch.compoundSatCapacity[cur];
		scratch.compoundSatCurrent = cur;
		satCache.keys = scratch.compoundSatKeys[cur].data();
		satCache.entries = scratch.compoundSatEntries[cur].data();
		satCache.capacity = capacity;
		satCache.prevKeys = scratch.compoundSatCapacity[prev] > 0 ? scratch.compoundSatKeys[prev].data() : nullptr;
		satCache.prevEntries =
			scratch.compoundSatCapacity[prev] > 0 ? scratch.compoundSatEntries[prev].data() : nullptr;
		satCache.prevCapacity = scratch.compoundSatCapacity[prev];
		satCache.overflow = &scratch.satCacheOverflow;
		satCache.slop = B4_SAT_CACHE_SLOP;
	}

	const size_t chunks = (size_t)(numCompoundPairs + kHullPairChunk - 1) / kHullPairChunk;
	if (scratch.pairContacts.size() < (size_t)numCompoundPairs)
		scratch.pairContacts.resize((size_t)numCompoundPairs);
	scratch.chunkCounts.resize(chunks);

	std::atomic<int> otherPairs{0};
	const int firstContact = *nContactsOut;
	CompoundHullTask task{&scratch,
						  compoundPairs,
						  numCompoundPairs,
						  rigidBodies,
						  collidables,
						  convexShapes,
						  vertices,
						  uniqueEdges,
						  faces,
						  indices,
						  gpuChildShapes,
						  speculativeDistance,
						  convexBodies,
						  scratch.faceSkip.data(),
						  satCache,
						  gpuCompoundSepNormalsOut,
						  gpuHasCompoundSepNormalsOut,
						  contactsOut,
						  firstContact,
						  contactCapacity,
						  &otherPairs};
	mmp_cpu::parallelFor(chunks, compoundHullChunk, &task);

	if (satCache.prevKeys)
	{
		struct Clear
		{
			unsigned long long* keys;
			int count;
			static void run(void* context, size_t chunk)
			{
				const Clear& c = *static_cast<const Clear*>(context);
				const size_t first = chunk * kSatClearChunk;
				const size_t last = std::min((size_t)c.count, first + kSatClearChunk);
				std::fill(c.keys + first, c.keys + last, B4_SAT_CACHE_EMPTY);
			}
		};
		Clear clear{const_cast<unsigned long long*>(satCache.prevKeys), satCache.prevCapacity};
		mmp_cpu::parallelFor(((size_t)clear.count + kSatClearChunk - 1) / kSatClearChunk, Clear::run, &clear);
	}

	int total = 0;
	for (size_t k = 0; k < chunks; ++k)
	{
		const int n = scratch.chunkCounts[k];
		scratch.chunkCounts[k] = total;
		total += n;
	}
	if (total > 0)
		mmp_cpu::parallelFor(chunks, compoundHullCopy, &task);
	*nContactsOut += total;
	return otherPairs.load(std::memory_order_relaxed);
}
#endif

}  // namespace b4_cuda
