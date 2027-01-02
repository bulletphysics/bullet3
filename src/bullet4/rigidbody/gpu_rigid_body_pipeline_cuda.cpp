// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*
CUDA port of bullet4/rigidbody/b4_GpuRigidBodyPipeline.cpp
Originally written by Erwin Coumans.

See b4_GpuRigidBodyPipelineCUDA.h for which paths of the original are carried over.
*/
#include "bullet4/geometry/mass_properties.h"
#include "bullet4/common/intrinsics.h"
#include "bullet4/rigidbody/gpu_rigid_body_pipeline_cuda.h"
#ifdef B4_CPU
#include "bullet4/broadphase/dynamic_bvh_broadphase.h"
#endif
#include "bullet4/broadphase/gpu_sap_broadphase_cuda.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <cmath>

#include "bullet4/broadphase/gpu_broadphase_interface_cuda.h"
#include "bullet4/broadphase/gpu_active_bodies_cuda.h"
#include "bullet4/broadphase/gpu_parallel_linear_bvh_broadphase_cuda.h"
#include "bullet4/broadphase/gpu_robot_broadphase_cuda.h"
#include "bullet4/rigidbody/gpu_narrow_phase_cuda.h"
#include "bullet4/rigidbody/gpu_narrow_phase_internal_data_cuda.h"
#include "bullet4/rigidbody/gpu_pgs_constraint_solver_cuda.h"
#include "bullet4/rigidbody/gpu_pgs_contact_solver_cuda.h"
#include "bullet4/rigidbody/gpu_rigid_body_pipeline_internal_data_cuda.h"
#include "bullet4/rigidbody/gpu_dvi_solver_cuda.h"
#include "bullet4/query/spatial_query_cuda.h"
#include "bullet4/rigidbody/gpu_primal_newton_solver_cuda.h"
#include "bullet4/rigidbody/gpu_articulations_cuda.h"
#include "bullet4/rigidbody/solver_warm_state_cuda.h"
#include "bullet4/parallel/async_counts_cuda.h"

#include <cstdio>
#include <cstdlib>
#include "bullet4/common/array.h"
#include "bullet4/common/hash_map.h"
#include "bullet4/common/sort.h"
#include "bullet4/common/status.h"
#include "bullet4/common/string.h"
#include "bullet4/rigidbody/gpu_step_solver_cuda.h"
#include "bullet4/rigidbody/kernels/integrate_kernel_cuda.h"
#include "bullet4/rigidbody/kernels/pgs_manifold_kernels_cuda.h"
#include "bullet4/rigidbody/kernels/update_aabbs_kernel_cuda.h"
#include "bullet4/raycast/gpu_raycast_cuda.h"
#include "bullet4/query/kernels/shape_query_kernels_cuda.h"

#include "bullet4/collision/narrow_phase/contact4.h"
#include "bullet4/collision/narrow_phase/shared/rigid_body_data.h"
#include "bullet4/common/logging.h"
#include "bullet4/dynamics/constraint_solver/pgs_jacobi_solver.h"
#include "bullet4/geometry/aabb_util.h"

#define B4_PIPELINE_WG_SIZE 64

#ifndef B4_CPU
namespace
{
struct b4_DefaultCudaDeviceOrder
{
	b4_DefaultCudaDeviceOrder()
	{
#ifdef _WIN32
		if (!std::getenv("CUDA_DEVICE_ORDER"))
			_putenv_s("CUDA_DEVICE_ORDER", "PCI_BUS_ID");
#else
		setenv("CUDA_DEVICE_ORDER", "PCI_BUS_ID", 0);
#endif
	}
};
static b4_DefaultCudaDeviceOrder s_b4DefaultCudaDeviceOrder;
}  // namespace
#endif

static int b4_PipelineBlocks(int n) { return (n + B4_PIPELINE_WG_SIZE - 1) / B4_PIPELINE_WG_SIZE; }

///	The original's `useBullet2CpuSolver`: joints registered as b4_TypedConstraint go
///	through the CPU b4_PgsJacobiSolver, joints registered through
///	createPoint2PointConstraint/createFixedConstraint through the GPU solver.
static const bool useBullet2CpuSolver = true;
// Internal routing batch, outside the public built-in/custom joint solver IDs.
static const int b4_ContactBatch = B4_JOINT_SOLVER_CUSTOM_FIRST - 1;
//	DVI point joints' angular friction/damping, solved by the PGS soft step and
//	coupled to DVI's anchor rows through the joint coupling sweeps.
static const int b4_JointDissipationBatch = B4_JOINT_SOLVER_CUSTOM_FIRST - 2;

//	A D6 that can carry damping / friction in m_motor[0], [1] (setJointDissipation): not a motor, wheel or angular
//	drive, whose m_motor means something else (the kernels' softD6Dissipative).
static bool isDissipativeD6(const b4_GpuGenericConstraint& c)
{
	return c.m_constraintType == B4_GPU_D6_CONSTRAINT_TYPE &&
		   !(c.m_flags & (B4_CONSTRAINT_FLAG_MOTOR | B4_CONSTRAINT_FLAG_ANGULAR_DRIVE)) &&
		   !((unsigned int)c.m_limit.getW() & 0xC0u);
}

//	Joints only the PGS soft step solves, whatever the world solver: a distance joint (a soft distance one) and a point
//	joint with a spring. (DVI would take a soft distance joint for a weld.)
static bool softStepOnly(const b4_GpuGenericConstraint& c)
{
	return c.m_constraintType == B4_GPU_SOFT_DISTANCE_CONSTRAINT_TYPE || (c.m_flags & B4_CONSTRAINT_FLAG_POINT_SPRING);
}

static bool hasJointDissipation(const b4_GpuGenericConstraint& c)
{
	return (c.m_constraintType == B4_GPU_POINT2POINT_CONSTRAINT_TYPE || isDissipativeD6(c)) &&
		   (c.m_motor[0] > 0 || c.m_motor[1] > 0);
}

b4_GpuRigidBodyPipelineCUDA::b4_GpuRigidBodyPipelineCUDA(b4_GpuNarrowPhaseCUDA* narrowphase,
													   b4_GpuBroadphaseInterfaceCUDA* broadphaseSap,
													   const b4_Config& config, cudaStream_t stream)
{
	m_data = new b4_GpuRigidBodyPipelineInternalDataCUDA;
	m_data->m_stream = stream;
	m_data->m_constraintUid = 0;
	m_data->m_numPairs = 0;
	m_data->m_pairsLaunchCapacity = 0;
	m_data->m_contactsPrepared = false;
	m_data->m_config = config;
	//	Joint coupling sweeps per sub-step: 4 by default (as accurate as 8 on the Box3D and Jolt joint
	//	samples, ~1.7x faster). B4_JOINT_COUPLING_ITERATIONS=n changes the default for A/B runs;
	//	setJointCouplingIterations() still overrides it.
	if (const char* e = getenv("B4_JOINT_COUPLING_ITERATIONS"))
		if (atoi(e) > 0)
			m_data->m_jointCouplingIterations = atoi(e);

	m_data->m_solver = new b4_PgsJacobiSolver(true);
	m_data->m_gpuSolver = new b4_GpuPgsConstraintSolverCUDA(true, stream);

	m_data->m_allAabbsGPU = new b4_CudaArray<b4_SapAabbCUDA>(stream, config.m_maxConvexBodies);
	m_data->m_overlappingPairsGPU = new b4_CudaArray<b4_cuInt4>(stream);
	m_data->m_overlappingPairsGPU->reserveAddressSpace(config.m_maxBroadphasePairs);

	m_data->m_gpuConstraints = new b4_CudaArray<b4_GpuGenericConstraint>(stream);
	m_data->m_constraintsDirty = false;
	m_data->m_angularDamping = 0.99f;

	m_data->m_solver2 = new b4_GpuPgsContactSolverCUDA(config.m_maxBroadphasePairs, stream);

	m_data->m_raycaster = new b4_GpuRaycastCUDA(stream);

	m_data->m_broadphaseSap = broadphaseSap;
	m_data->m_narrowphase = narrowphase;
	if (broadphaseSap && broadphaseSap->getBroadphaseKind() == B4_BROADPHASE_LBVH)
	{
		m_data->m_activeBodies = new b4_GpuActiveBodiesCUDA(stream);
		static const bool track = !getenv("B4_ACTIVE_BODIES") || atoi(getenv("B4_ACTIVE_BODIES")) != 0;
		setTrackActiveBodies(track);
	}
	m_data->m_gravity.setValue(0.f, -9.8f, 0.f);

	//	The step solvers; none is installed by default.
	m_data->m_newton = new b4_GpuPrimalNewtonSolverCUDA(stream);
	m_data->m_dvi = new b4_GpuDviSolverCUDA(stream);
	//	No step solver: PGS (its manifold model, by default) is the default solver.
	m_data->m_stepSolver = nullptr;
}

b4_GpuRigidBodyPipelineCUDA::~b4_GpuRigidBodyPipelineCUDA()
{
	delete m_data->m_raycaster;
	delete m_data->m_bodyEnvGpu;
	delete m_data->m_solver;
	delete m_data->m_gpuSolver;
	delete m_data->m_allAabbsGPU;
	delete m_data->m_gpuConstraints;
	delete m_data->m_overlappingPairsGPU;
	delete m_data->m_solver2;
	delete m_data->m_newton;
	delete m_data->m_dvi;
	delete m_data->m_articulations;
	if (m_data->m_broadphaseSap && m_data->m_broadphaseSap->getBroadphaseKind() == B4_BROADPHASE_LBVH)
	{
		auto* lbvh = static_cast<b4_GpuParallelLinearBvhBroadphaseCUDA*>(m_data->m_broadphaseSap);
		if (lbvh->getActiveBodies() == m_data->m_activeBodies)
			lbvh->setActiveBodies(nullptr);
	}
	for (auto& entry : m_data->m_jointBatches)
		delete entry.value;
	m_data->m_jointBatches.clear();
	delete m_data->m_bodySolverGroups;
	delete m_data->m_combinedContacts;
	delete m_data->m_combinedCountGpu;
	delete m_data->m_activeBodies;
	delete m_data->m_bodyPropsGpu;
	delete m_data->m_filterPairsGpu;
	delete m_data->m_sensorEventsGpu;
	delete m_data->m_sensorEventCountGpu;
	delete m_data->m_triTangentVelsGpu;
	delete m_data->m_bodyTriTangentOffsetsGpu;
	delete m_data->m_bodyTriTangentCountsGpu;
	for (cudaEvent_t event : m_data->m_stepEnds)
		if (event)
			cudaEventDestroy(event);
	if (m_data->m_pickBodyEvent)
		cudaEventDestroy(m_data->m_pickBodyEvent);
	if (m_data->m_pickBodyPinned)
		cudaFreeHost(m_data->m_pickBodyPinned);
	if (m_data->m_stepExec)
		cudaGraphExecDestroy(m_data->m_stepExec);

	delete m_data;
}

b4_GpuArticulationsCUDA* b4_GpuRigidBodyPipelineCUDA::getArticulations()
{
	if (!m_data->m_articulations)
	{
		m_data->m_articulations = new b4_GpuArticulationsCUDA(m_data->m_stream);
		m_data->m_solver2->setArticulations(m_data->m_articulations);
	}
	return m_data->m_articulations;
}

namespace
{
//	setCenterOfMassOffsets, or the environment's B4_COM_OFFSET=0/1
bool comOffsetsOn(const b4_GpuRigidBodyPipelineInternalDataCUDA& d)
{
	static const int fromEnv = []() {
		const char* e = getenv("B4_COM_OFFSET");
		return (e && e[0]) ? (atoi(e) ? 1 : 0) : -1;
	}();
	return fromEnv >= 0 ? fromEnv == 1 : d.m_comOffsets;
}

b4_Vector3 bodyLocalCenter(const b4_GpuRigidBodyPipelineInternalDataCUDA& d, int body)
{
	if (body < 0 || body >= d.m_bodyLocalCenter.size())
		return b4_MakeVector3(0.f, 0.f, 0.f);
	return d.m_bodyLocalCenter[body];
}

//	A joint pivot given in a body's frame, relative to its center of mass (where the solvers work)
b4_Vector3 comPivot(const b4_GpuRigidBodyPipelineInternalDataCUDA& d, int body, const float* pivot)
{
	return b4_MakeVector3(pivot[0], pivot[1], pivot[2]) - bodyLocalCenter(d, body);
}

//	One body's state and inertia as they are now: the device's once uploaded (stepped since), else the host's.
void fetchBody(b4_GpuRigidBodyPipelineInternalDataCUDA& d, int bodyIndex, b4_RigidBodyData& body)
{
	b4_GpuNarrowPhaseCUDA* np = d.m_narrowphase;
	if (bodyIndex < np->getNumBodiesGpu())
	{
		B4_CUDA_CHECK(cudaStreamSynchronize(d.m_stream));
		B4_CUDA_CHECK(cudaMemcpy(&body, np->getBodiesGpu() + bodyIndex, sizeof(b4_RigidBodyData), cudaMemcpyDeviceToHost));
	}
	else
		body = np->getInternalData()->m_bodyBufferCPU->at(bodyIndex);
}
}  // namespace

bool b4_GpuRigidBodyPipelineCUDA::prepareArticulations()
{
	b4_GpuArticulationsCUDA* articulations = m_data->m_articulations;
	if (!articulations)
		return false;
	keepRobotLinksCentered();
	//	The pair filter rewrites a rejected pair to a static body paired with itself,
	//	which the narrowphase skips.
	const int numBodies = m_data->m_narrowphase->getNumRigidBodies();
	const b4_RigidBodyData* bodies = m_data->m_narrowphase->getBodiesCpu();
	int skipBody = -1;
	for (int i = 0; i < numBodies && skipBody < 0; ++i)
		if (bodies[i].m_invMass == 0.f)
			skipBody = i;
	if (skipBody < 0 && articulations->needsPairFilter())
	{
		b4_ReportError(B4_ERR_INVALID_ARG,
					   "robots with several link bodies, and worlds, need a static body in the world, such as a ground "
					   "plane: the pair filter uses it");
		return false;
	}
	articulations->upload(numBodies, skipBody, bodies);
	//	(the grid that colouring by cells schedules the robots' manifolds in, the rigid contacts';
	//	robot cell colouring expects 8 colours so clamp Y >= 2)
	b4_cuInt4 robotGrid = m_data->m_solver2->getGridDimensions();
	if (robotGrid.y < 2)
		robotGrid.y = 2;
	articulations->setSolverGrid(robotGrid, m_data->m_solver2->getBatchCellSize());
	if (!articulations->empty() &&
		((m_data->m_stepSolver && m_data->m_stepSolver != m_data->m_newton) ||
		 (!m_data->m_stepSolver && !m_data->m_solver2->getManifoldModel())))
	{
		b4_ReportError(B4_ERR_INVALID_ARG,
					   "robots (articulations) require the PGS manifold solver or primal_newton");
		return false;
	}
	return !articulations->empty();
}

void b4_GpuRigidBodyPipelineCUDA::prepareStages()
{
	prepareArticulations();
	prepareBodyProperties();
}

void b4_GpuRigidBodyPipelineCUDA::syncArticulations()
{
	if (prepareArticulations())
		m_data->m_articulations->syncProxies(m_data->m_narrowphase->getBodiesGpu(), m_data->m_stream);
}

void b4_GpuRigidBodyPipelineCUDA::reset()
{
	setSolverGroups(nullptr, 0);
	m_data->m_jointAssignments.clear();
	for (auto& entry : m_data->m_jointBatches)
		delete entry.value;
	m_data->m_jointBatches.clear();
	m_data->m_jointRoutingKey.clear();
	m_data->m_newton->reset();
	m_data->m_dvi->reset();
	m_data->m_gpuConstraints->resize(0);
	m_data->m_cpuConstraints.resize(0);
	m_data->m_constraintIndices.clear();
	m_data->m_constraintsDirty = false;
	m_data->m_allAabbsGPU->resize(0);
	m_data->m_allAabbsCPU.resize(0);
	m_data->m_bodyPropsHost.clear();
	if (m_data->m_bodyPropsGpu)
		m_data->m_bodyPropsGpu->resize(0);
	m_data->m_bodyPropsDirty = false;
	m_data->m_hasSolverBodyProps = false;
	if (m_data->m_raycaster)
		m_data->m_raycaster->invalidateBvh();
	m_data->m_filterPairsHost.clear();
	if (m_data->m_filterPairsGpu)
		m_data->m_filterPairsGpu->resize(0);
	m_data->m_filterPairsDirty = false;
	m_data->m_bodyGenerations.clear();
	m_data->m_freeBodySlots.clear();
	m_data->m_savedDynamicMass.clear();
	m_data->m_savedLocalInvInertia.clear();
	m_data->m_pendingMutations.clear();
	m_data->m_triTangentVelsHost.clear();
	m_data->m_bodyTriTangentOffsetsHost.clear();
	m_data->m_bodyTriTangentCountsHost.clear();
	if (m_data->m_triTangentVelsGpu)
		m_data->m_triTangentVelsGpu->resize(0);
	if (m_data->m_bodyTriTangentOffsetsGpu)
		m_data->m_bodyTriTangentOffsetsGpu->resize(0);
	if (m_data->m_bodyTriTangentCountsGpu)
		m_data->m_bodyTriTangentCountsGpu->resize(0);
	m_data->m_triTangentDirty = false;
	m_data->m_solver2->setTriTangentVelocitiesGpu(nullptr, nullptr, nullptr);
	m_data->m_bulletBodies.clear();
	m_data->m_bulletThresholds.clear();
	m_data->m_sleepTimers.clear();
	m_data->m_awakeBodyCount = 0;
	m_data->m_worldOriginOffset[0] = m_data->m_worldOriginOffset[1] = m_data->m_worldOriginOffset[2] = 0.0;
	m_data->m_sensorEventsHost.clear();
	m_data->m_contactBeginEventsHost.clear();
	m_data->m_contactPersistEventsHost.clear();
	m_data->m_contactEndEventsHost.clear();
	m_data->m_contactHitEventsHost.clear();
	m_data->m_prevContactPairs.clear();
	m_data->m_solver2->setBodyPropertiesGpu(nullptr);
	if (m_data->m_activeBodies)
		m_data->m_activeBodies->invalidate();
}

void b4_GpuRigidBodyPipelineCUDA::addConstraint(b4_TypedConstraint* constraint)
{
	m_data->m_joints.push_back(constraint);
}

void b4_GpuRigidBodyPipelineCUDA::removeConstraint(b4_TypedConstraint* constraint)
{
	m_data->m_joints.remove(constraint);
}

bool b4_GpuRigidBodyPipelineCUDA::setPointJointSpring(int uid, float stiffness, float damping)
{
    if (!std::isfinite(stiffness) || stiffness < 0 || !std::isfinite(damping) || damping < 0)
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Spring stiffness and damping must be finite and nonnegative");
        return false;
    }
    int* found = m_data->m_constraintIndices.find(uid);
    if (!found) return false;
    auto& c = m_data->m_cpuConstraints[*found];
    if (c.m_constraintType != B4_GPU_POINT2POINT_CONSTRAINT_TYPE)
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Point-joint springs need a point joint");
        return false;
    }
    const int solver = getJointSolver(uid);
    if (solver == B4_JOINT_SOLVER_DVI)
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Point-joint springs are PGS soft joints: route the joint to PGS");
        return false;
    }
    const bool had = (c.m_flags & B4_CONSTRAINT_FLAG_POINT_SPRING) != 0;
    if (stiffness > 0)
    {
        //	Routed to PGS (as createDistanceConstraint), so that a DVI or classic PGS world solves it too; the
        //	assignment stays when the spring is removed.
        if (solver == B4_JOINT_SOLVER_DEFAULT && !setJointSolver(uid, B4_JOINT_SOLVER_PGS, 4)) return false;
        //	The PGS soft step's spring (in every pass, as Box3D's), its frequency and damping ratio those of the bodies'
        //	reduced mass on a spring of this stiffness and damping: exact for anchors at the centres of mass, for others
        //	the bodies' rotation adds to the effective mass. (Capped, as every joint's softness, at a quarter of the
        //	sub-step rate.)
        const b4_RigidBodyData* bodies = m_data->m_narrowphase->getBodiesCpu();
        const float inverseMass = bodies[c.m_rbA].m_invMass + bodies[c.m_rbB].m_invMass;
        if (!(inverseMass > 0.f))
        {
            b4_ReportError(B4_ERR_INVALID_ARG, "A point-joint spring needs a dynamic body");
            return false;
        }
        const float mass = 1.f / inverseMass;
        c.m_springStiffness = -sqrtf(stiffness / mass) / 6.28318531f;
        c.m_springDamping = damping / (2.f * sqrtf(stiffness * mass));
        c.m_flags |= B4_CONSTRAINT_FLAG_POINT_SPRING;
    }
    else
    {
        c.m_springStiffness = 0.f;
        c.m_springDamping = 0.f;
        c.m_flags &= ~B4_CONSTRAINT_FLAG_POINT_SPRING;
    }
    if (had != ((c.m_flags & B4_CONSTRAINT_FLAG_POINT_SPRING) != 0)) m_data->m_jointRoutingKey.clear();
    if (*found < (int)m_data->m_gpuConstraints->size())
        m_data->m_gpuConstraints->copyFromHostPointer(&c, 1, *found, true);
    return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setJointSoftness(int uid, float hertz, float dampingRatio)
{
    if (!std::isfinite(hertz) || hertz < 0 || !std::isfinite(dampingRatio) || dampingRatio < 0)
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Joint softness: hertz and damping ratio must be finite and nonnegative");
        return false;
    }
    int* found = m_data->m_constraintIndices.find(uid);
    if (!found) return false;
    auto& c = m_data->m_cpuConstraints[*found];
    //	(stored negated in the spring fields, as a point-joint spring's; this softness is the push pass's only, so it
    //	replaces a point-joint spring)
    if (c.m_flags & B4_CONSTRAINT_FLAG_POINT_SPRING) m_data->m_jointRoutingKey.clear();
    c.m_flags &= ~B4_CONSTRAINT_FLAG_POINT_SPRING;
    c.m_springStiffness = hertz > 0 ? -hertz : 0.f;
    c.m_springDamping = hertz > 0 ? dampingRatio : 0.f;
    if (*found < (int)m_data->m_gpuConstraints->size())
        m_data->m_gpuConstraints->copyFromHostPointer(&c, 1, *found, true);
    return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setJointDissipation(int uid, float damping, float friction)
{
    if (!std::isfinite(damping) || damping < 0 || !std::isfinite(friction) || friction < 0)
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Joint damping and friction must be finite and nonnegative");
        return false;
    }
    int* found = m_data->m_constraintIndices.find(uid);
    if (!found) return false;
    auto& c = m_data->m_cpuConstraints[*found];
    if (c.m_constraintType != B4_GPU_POINT2POINT_CONSTRAINT_TYPE && !isDissipativeD6(c))
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Joint damping and friction require a point joint or a D6 (not a motor, "
                                           "wheel or angular drive)");
        return false;
    }
    const bool had = hasJointDissipation(c);
    c.m_motor[0] = damping;
    c.m_motor[1] = friction;
    if (had != hasJointDissipation(c)) m_data->m_jointRoutingKey.clear();
    m_data->m_constraintsDirty = true;
    return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setConstraintPivotB(int uid, const float* pivotInB)
{
	int* found = m_data->m_constraintIndices.find(uid);
	if (!found)
		return false;
	const int i = *found;
	m_data->m_cpuConstraints[i].m_pivotInB = comPivot(*m_data, m_data->m_cpuConstraints[i].m_rbB, pivotInB);

	//	Only this constraint changed, so upload just this element asynchronously on m_stream - no
	//	recomputeBatches(), no full-array upload, and no blocking cudaStreamSynchronize() during drag.
	//	If m_constraintsDirty is already set, stepSimulation() will upload the full updated array.
	if (!m_data->m_constraintsDirty && i < (int)m_data->m_gpuConstraints->size())
		m_data->m_gpuConstraints->copyFromHostPointer(&m_data->m_cpuConstraints[i], 1, i, false);
	return true;
}

float b4_GpuRigidBodyPipelineCUDA::startPick(const float* rayOrigin, const float* rayDir, float maxDist, int anchorBody)
{
	stopPick();
	if (!rayOrigin || !rayDir || !m_data->m_narrowphase) return -1.f;

	const b4_Vector3 origin = b4_MakeVector3(rayOrigin[0], rayOrigin[1], rayOrigin[2]);
	const b4_Vector3 dir = b4_MakeVector3(rayDir[0], rayDir[1], rayDir[2]);
	b4_AlignedObjectArray<b4_RayInfo> rays;
	b4_AlignedObjectArray<b4_RayHit> hits;
	rays.push_back({origin, origin + dir * (maxDist > 0.f ? maxDist : 2000.f)});
	hits.resize(1);
	hits[0].m_hitBody = -1;
	hits[0].m_hitResult2 = -1;
	hits[0].m_hitFraction = 1.f;
	castRays(rays, hits);

	const int hitBody = hits[0].m_hitBody;
	if (hitBody < 0) return -1.f;

	const int numBodies = m_data->m_narrowphase->getNumRigidBodies();
	const b4_RigidBodyData* bodiesCpu = m_data->m_narrowphase->getBodiesCpu();
	if (!bodiesCpu || hitBody >= numBodies) return -1.f;

	//	Read back only the hit body (64 B) instead of all bodies (13 MB on 200k-body scenes).
	b4_RigidBodyData rbA = bodiesCpu[hitBody];
	const b4_RigidBodyData* bodiesGpu = m_data->m_narrowphase->getBodiesGpu();
	const int numBodiesGpu = m_data->m_narrowphase->getNumBodiesGpu();
	bool syncedBodies = false;
	if (bodiesGpu && hitBody < numBodiesGpu)
	{
		B4_CUDA_CHECK(cudaMemcpyAsync(&rbA, bodiesGpu + hitBody, sizeof(rbA), cudaMemcpyDeviceToHost, m_data->m_stream));
		syncedBodies = true;
	}

	int anchor = anchorBody;
	if (anchor < 0 || anchor >= numBodies || anchor == hitBody || bodiesCpu[anchor].m_invMass > 0.f)
	{
		anchor = -1;
		for (int i = 0; i < numBodies; ++i)
		{
			if (i != hitBody && bodiesCpu[i].m_invMass <= 0.f)
			{
				anchor = i;
				break;
			}
		}
	}
	if (anchor < 0)
	{
		if (syncedBodies) B4_CUDA_CHECK(cudaStreamSynchronize(m_data->m_stream));
		return -1.f;
	}

	b4_RigidBodyData rbB = bodiesCpu[anchor];
	if (bodiesGpu && anchor < numBodiesGpu)
	{
		B4_CUDA_CHECK(cudaMemcpyAsync(&rbB, bodiesGpu + anchor, sizeof(rbB), cudaMemcpyDeviceToHost, m_data->m_stream));
		syncedBodies = true;
	}
	if (syncedBodies)
		B4_CUDA_CHECK(cudaStreamSynchronize(m_data->m_stream));
	if (rbA.m_invMass <= 0.f) return -1.f;

	const b4_Vector3 hitPt = hits[0].m_hitPoint;
	const b4_Vector3 localA = b4_QuatRotate(rbA.m_quat.inverse(), hitPt - rbA.m_pos);
	const b4_Quaternion qBInv = rbB.m_quat.inverse();
	const b4_Vector3 localB = b4_QuatRotate(qBInv, hitPt - rbB.m_pos);

	const float pa[3] = {localA.x, localA.y, localA.z};
	const float pb[3] = {localB.x, localB.y, localB.z};
	m_data->m_pickUid = createPoint2PointConstraint(hitBody, anchor, pa, pb, 1e30f);
	if (m_data->m_pickUid < 0) return -1.f;

	m_data->m_pickBody = hitBody;
	m_data->m_pickAnchorBody = anchor;
	m_data->m_pickLocalA = localA;
	m_data->m_pickTarget = hitPt;
	m_data->m_pickAnchorPos = rbB.m_pos;
	m_data->m_pickAnchorQuatInv = qBInv;
	m_data->m_pickBodyCache = rbA;
	m_data->m_pickBodyCacheValid = true;
	m_data->m_pickBodyEventPending = false;
	return (hitPt - origin).length();
}

bool b4_GpuRigidBodyPipelineCUDA::dragPick(const float* rayOrigin, const float* rayDir, float hitDist)
{
	if (m_data->m_pickUid < 0 || !rayOrigin || !rayDir) return false;
	const b4_Vector3 target = b4_MakeVector3(rayOrigin[0] + rayDir[0] * hitDist,
											 rayOrigin[1] + rayDir[1] * hitDist,
											 rayOrigin[2] + rayDir[2] * hitDist);
	m_data->m_pickTarget = target;
	const b4_Vector3 localB = b4_QuatRotate(m_data->m_pickAnchorQuatInv, target - m_data->m_pickAnchorPos);
	const float pb[3] = {localB.x, localB.y, localB.z};
	return setConstraintPivotB(m_data->m_pickUid, pb);
}

void b4_GpuRigidBodyPipelineCUDA::stopPick()
{
	if (m_data->m_pickUid >= 0)
		removeConstraintByUid(m_data->m_pickUid);
	m_data->m_pickUid = -1;
	m_data->m_pickBody = -1;
	m_data->m_pickAnchorBody = -1;
	m_data->m_pickBodyCacheValid = false;
	m_data->m_pickBodyEventPending = false;
}

bool b4_GpuRigidBodyPipelineCUDA::getPickSegment(float* worldPointA, float* worldTarget, bool waitForCompletion) const
{
	if (m_data->m_pickUid < 0 || m_data->m_pickBody < 0 || !m_data->m_narrowphase) return false;
	b4_RigidBodyData rb = {};
	const b4_RigidBodyData* gpuBodies = m_data->m_narrowphase->getBodiesGpu();
	if (gpuBodies && m_data->m_pickBody < m_data->m_narrowphase->getNumBodiesGpu())
	{
		if (waitForCompletion)
		{
			cudaMemcpyAsync(&rb, gpuBodies + m_data->m_pickBody, sizeof(rb), cudaMemcpyDeviceToHost, m_data->m_stream);
			cudaStreamSynchronize(m_data->m_stream);
			m_data->m_pickBodyCache = rb;
			m_data->m_pickBodyCacheValid = true;
		}
		else
		{
			if (!m_data->m_pickBodyPinned)
				cudaHostAlloc((void**)&m_data->m_pickBodyPinned, sizeof(b4_RigidBodyData), cudaHostAllocDefault);
			if (!m_data->m_pickBodyEvent)
				cudaEventCreateWithFlags(&m_data->m_pickBodyEvent, cudaEventDisableTiming);
			if (m_data->m_pickBodyPinned && m_data->m_pickBodyEvent)
			{
				if (m_data->m_pickBodyEventPending && cudaEventQuery(m_data->m_pickBodyEvent) == cudaSuccess)
				{
					m_data->m_pickBodyCache = *m_data->m_pickBodyPinned;
					m_data->m_pickBodyCacheValid = true;
					m_data->m_pickBodyEventPending = false;
				}
				if (!m_data->m_pickBodyEventPending)
				{
					cudaMemcpyAsync(m_data->m_pickBodyPinned, gpuBodies + m_data->m_pickBody, sizeof(rb),
									cudaMemcpyDeviceToHost, m_data->m_stream);
					cudaEventRecord(m_data->m_pickBodyEvent, m_data->m_stream);
					m_data->m_pickBodyEventPending = true;
				}
			}
			rb = m_data->m_pickBodyCacheValid ? m_data->m_pickBodyCache
											  : m_data->m_narrowphase->getBodiesCpu()[m_data->m_pickBody];
		}
	}
	else if (const b4_RigidBodyData* cpuBodies = m_data->m_narrowphase->getBodiesCpu())
	{
		rb = cpuBodies[m_data->m_pickBody];
	}
	const b4_Vector3 worldA = rb.m_pos + b4_QuatRotate(rb.m_quat, m_data->m_pickLocalA);
	if (worldPointA)
	{
		worldPointA[0] = worldA.x;
		worldPointA[1] = worldA.y;
		worldPointA[2] = worldA.z;
	}
	if (worldTarget)
	{
		worldTarget[0] = m_data->m_pickTarget.x;
		worldTarget[1] = m_data->m_pickTarget.y;
		worldTarget[2] = m_data->m_pickTarget.z;
	}
	return true;
}

int b4_GpuRigidBodyPipelineCUDA::getPickedBody() const { return m_data->m_pickBody; }

///	Turns a constraint off without removing it.
///
///	removeConstraintByUid() downloads every constraint, rewrites the array and
///	calls recomputeBatches(); the constraint *set* changes, so it has to. Merely
///	disabling one does not change the set: getInfo1 still reports its rows, so the
///	row count and row offsets stay unchanged. Spatial batches are rebuilt on the
///	GPU each step regardless; solveJointCells skips disabled rows by testing
///	B4_CONSTRAINT_FLAG_ENABLED. So this is a single-element upload and nothing
///	reallocates - it is safe to flip every frame.
///
///	Returns false if no constraint with that uid exists.
bool b4_GpuRigidBodyPipelineCUDA::setConstraintEnabled(int uid, bool enabled)
{
	for (int i = 0; i < m_data->m_cpuConstraints.size(); i++)
	{
		if (m_data->m_cpuConstraints[i].m_uid != uid)
			continue;

		m_data->m_cpuConstraints[i].m_flags =
			enabled ? (m_data->m_cpuConstraints[i].m_flags | B4_CONSTRAINT_FLAG_ENABLED)
					: (m_data->m_cpuConstraints[i].m_flags & ~B4_CONSTRAINT_FLAG_ENABLED);

		if (i < (int)m_data->m_gpuConstraints->size())
			m_data->m_gpuConstraints->copyFromHostPointer(&m_data->m_cpuConstraints[i], 1, i, true);
		else
			m_data->m_constraintsDirty = true;
		return true;
	}
	return false;
}

// Validate the whole batch before mutating it; changing targets never changes row layout.
bool b4_GpuRigidBodyPipelineCUDA::setHingeMotors(int count, const int* uids,
    const float* positions, const float* velocities, float gain, float torque, bool enabled)
{
    return setJointMotors(B4_GPU_HINGE_CONSTRAINT_TYPE, count, uids, positions, velocities, gain, torque, enabled);
}
bool b4_GpuRigidBodyPipelineCUDA::setSliderMotors(int count, const int* uids,
    const float* positions, const float* velocities, float gain, float force, bool enabled)
{
    return setJointMotors(B4_GPU_SLIDER_CONSTRAINT_TYPE, count, uids, positions, velocities, gain, force, enabled);
}
bool b4_GpuRigidBodyPipelineCUDA::setJointMotors(int type, int count, const int* uids,
    const float* positions, const float* velocities, float positionGain, float maxTorque, bool enabled)
{
    b4_AlignedObjectArray<int> indices;
    for (int j = 0; j < count; ++j)
    {
        const int* found = m_data->m_constraintIndices.find(uids[j]);
        if (!found || m_data->m_cpuConstraints[*found].m_constraintType != type)
            return false;
        indices.push_back(*found);
    }
    for (int j = 0; j < count; ++j)
    {
        auto& c = m_data->m_cpuConstraints[indices[j]];
        if (bool(c.m_flags & B4_CONSTRAINT_FLAG_MOTOR) != enabled)
        {
            m_data->m_gpuSolver->recomputeBatches();
            m_data->m_jointRoutingKey.clear();
        }
        c.m_motor.setValue(positions[j], velocities[j], positionGain);
        c.m_motor[3] = maxTorque;
        if (enabled) c.m_flags |= B4_CONSTRAINT_FLAG_MOTOR;
        else c.m_flags &= ~B4_CONSTRAINT_FLAG_MOTOR;
    }
    m_data->m_constraintsDirty = true;
    return true;
}

void b4_GpuRigidBodyPipelineCUDA::removeConstraintByUid(int uid)
{
	m_data->m_jointAssignments.erase(uid);
	m_data->m_jointRoutingKey.clear();
	if (m_data->m_constraintsDirty)
	{
		m_data->m_gpuConstraints->copyFromHost(m_data->m_cpuConstraints);
		m_data->m_constraintsDirty = false;
	}
	m_data->m_gpuSolver->recomputeBatches();
	//slow linear search
	m_data->m_gpuConstraints->copyToHost(m_data->m_cpuConstraints);
	//remove
	for (int i = 0; i < m_data->m_cpuConstraints.size(); i++)
	{
		if (m_data->m_cpuConstraints[i].m_uid == uid)
		{
			m_data->m_cpuConstraints.swap(i, m_data->m_cpuConstraints.size() - 1);
			m_data->m_cpuConstraints.pop_back();
			break;
		}
	}
	m_data->m_constraintIndices.clear();
	for (int i = 0; i < m_data->m_cpuConstraints.size(); ++i)
		m_data->m_constraintIndices[m_data->m_cpuConstraints[i].m_uid] = i;

	if (m_data->m_cpuConstraints.size())
	{
		m_data->m_gpuConstraints->copyFromHost(m_data->m_cpuConstraints);
	}
	else
	{
		m_data->m_gpuConstraints->resize(0);
	}
}

int b4_GpuRigidBodyPipelineCUDA::createDistanceConstraint(int bodyA, int bodyB, float restLength, float breakingThreshold)
{
    const int nb = m_data->m_narrowphase->getNumRigidBodies();
    if (bodyA < 0 || bodyB < 0 || bodyA >= nb || bodyB >= nb || bodyA == bodyB ||
        !std::isfinite(restLength) || restLength <= 0 || !std::isfinite(breakingThreshold) || breakingThreshold <= 0)
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Distance joints require distinct valid bodies and positive finite rest length/threshold");
        return -1;
    }
    if (m_data->m_joints.size() || (m_data->m_stepSolver && m_data->m_stepSolver != m_data->m_dvi && m_data->m_stepSolver != m_data->m_newton))
    {
        b4_ReportError(B4_ERR_INVALID_ARG, "Distance joints require a built-in world solver");
        return -1;
    }
    //	A rigid rod between the bodies' centres: the PGS soft step's distance joint at the rest length, without a spring
    //	or limits. Assigned to PGS (the key unassigned joints get under PGS) so that it is routed, and coupled through
    //	the sweeps, under every world solver: DVI's own joints and classic PGS's have no distance rows.
    //	(the bodies' centers of mass, in their body frames)
    float centerA[3], centerB[3];
    getBodyLocalCenter(bodyA, centerA);
    getBodyLocalCenter(bodyB, centerB);
    const int uid = createSoftDistanceConstraint(bodyA, bodyB, centerA, centerB, restLength, restLength, restLength,
                                                 false, 0.f, 0.f, breakingThreshold);
    if (uid >= 0) setJointSolver(uid, B4_JOINT_SOLVER_PGS, 4);
    return uid;
}

int b4_GpuRigidBodyPipelineCUDA::createPoint2PointConstraint(int bodyA, int bodyB, const float* pivotInA,
															const float* pivotInB, float breakingThreshold)
{
	validateSolverGroupJoint(bodyA, bodyB);
	m_data->m_gpuSolver->recomputeBatches();
	b4_GpuGenericConstraint c = {};
	c.m_uid = m_data->m_constraintUid;
	m_data->m_constraintUid++;
	c.m_flags = B4_CONSTRAINT_FLAG_ENABLED;
	c.m_rbA = bodyA;
	c.m_rbB = bodyB;
	c.m_pivotInA = comPivot(*m_data, c.m_rbA, pivotInA);
	c.m_pivotInB = comPivot(*m_data, c.m_rbB, pivotInB);
	c.m_breakingImpulseThreshold = breakingThreshold;
	c.m_constraintType = B4_GPU_POINT2POINT_CONSTRAINT_TYPE;
	m_data->m_constraintIndices[c.m_uid] = m_data->m_cpuConstraints.size();
	m_data->m_cpuConstraints.push_back(c);
	m_data->m_jointRoutingKey.clear();
	m_data->m_constraintsDirty = true;
	return c.m_uid;
}

int b4_GpuRigidBodyPipelineCUDA::createFixedConstraint(int bodyA, int bodyB, const float* pivotInA, const float* pivotInB,
													  const float* relTargetAB, float breakingThreshold)
{
	validateSolverGroupJoint(bodyA, bodyB);
	m_data->m_gpuSolver->recomputeBatches();
	b4_GpuGenericConstraint c = {};
	c.m_uid = m_data->m_constraintUid;
	m_data->m_constraintUid++;
	c.m_flags = B4_CONSTRAINT_FLAG_ENABLED;
	c.m_rbA = bodyA;
	c.m_rbB = bodyB;
	c.m_pivotInA = comPivot(*m_data, c.m_rbA, pivotInA);
	c.m_pivotInB = comPivot(*m_data, c.m_rbB, pivotInB);
	//	Public convention (unchanged): relTargetAB = qA * inverse(qB) at the pose to freeze. Stored body-relative,
	//	R = qA^-1 * relTargetAB^-1 * qA = qA^-1 * qB (A's orientation now), so the solvers hold qB = qA * R, which
	//	stays a weld when the pair rotates together (holding qA * qB^-1 in world space did not, for qA != qB).
	{
		const b4_Quaternion relT(relTargetAB[0], relTargetAB[1], relTargetAB[2], relTargetAB[3]);
		const b4_Quaternion qA = m_data->m_narrowphase->getBodiesCpu()[bodyA].m_quat;
		const b4_Quaternion bodyRel = qA.inverse() * relT.inverse() * qA;
		c.m_relTargetAB.setValue(bodyRel.x, bodyRel.y, bodyRel.z, bodyRel.w);
	}
	c.m_breakingImpulseThreshold = breakingThreshold;
	c.m_constraintType = B4_GPU_FIXED_CONSTRAINT_TYPE;

	m_data->m_constraintIndices[c.m_uid] = m_data->m_cpuConstraints.size();
	m_data->m_cpuConstraints.push_back(c);
	m_data->m_jointRoutingKey.clear();
	m_data->m_constraintsDirty = true;
	return c.m_uid;
}

///	A hinge: the three point-to-point rows pin the two pivots together, and two
///	more rows keep the hinge axes aligned, leaving rotation about the axis free.
///	The axes are given in each body's own frame and should already be parallel in
///	the world when the constraint is created - the solver corrects drift from
///	there, it does not rotate the bodies into place.
int b4_GpuRigidBodyPipelineCUDA::createHingeConstraint(int bodyA, int bodyB, const float* pivotInA,
													  const float* pivotInB, const float* axisInA,
													  const float* axisInB, float breakingThreshold)
{
	validateSolverGroupJoint(bodyA, bodyB);
	m_data->m_gpuSolver->recomputeBatches();
	b4_GpuGenericConstraint c = {};
	c.m_uid = m_data->m_constraintUid;
	m_data->m_constraintUid++;
	c.m_flags = B4_CONSTRAINT_FLAG_ENABLED;
	c.m_rbA = bodyA;
	c.m_rbB = bodyB;
	c.m_pivotInA = comPivot(*m_data, c.m_rbA, pivotInA);
	c.m_pivotInB = comPivot(*m_data, c.m_rbB, pivotInB);
	c.m_axisInA.setValue(axisInA[0], axisInA[1], axisInA[2]);
	c.m_axisInB.setValue(axisInB[0], axisInB[1], axisInB[2]);
	c.m_axisInA.normalize();
	c.m_axisInB.normalize();
	c.m_breakingImpulseThreshold = breakingThreshold;
	c.m_constraintType = B4_GPU_HINGE_CONSTRAINT_TYPE;
	const b4_RigidBodyData* bodies = m_data->m_narrowphase->getBodiesCpu();
	c.m_relTargetAB = bodies[bodyA].m_quat.inverse() * bodies[bodyB].m_quat;

	m_data->m_constraintIndices[c.m_uid] = m_data->m_cpuConstraints.size();
	m_data->m_cpuConstraints.push_back(c);
	m_data->m_jointRoutingKey.clear();
	m_data->m_constraintsDirty = true;
	return c.m_uid;
}

int b4_GpuRigidBodyPipelineCUDA::createSliderConstraint(int bodyA, int bodyB, const float* pivotInA,
    const float* pivotInB, const float* axisInA, float breakingThreshold)
{
    const auto* bodies = m_data->m_narrowphase->getBodiesCpu();
    b4_Quaternion relative = bodies[bodyA].m_quat.inverse() * bodies[bodyB].m_quat;
    const int uid = createFixedConstraint(bodyA, bodyB, pivotInA, pivotInB, &relative[0], breakingThreshold);
    auto& c = m_data->m_cpuConstraints[m_data->m_cpuConstraints.size()-1];
    c.m_constraintType = B4_GPU_SLIDER_CONSTRAINT_TYPE;
    c.m_relTargetAB = relative;  //	(already body-relative: qA^-1 * qB)
    c.m_axisInA.setValue(axisInA[0], axisInA[1], axisInA[2]);
    c.m_axisInA.normalize();
    return uid;
}


void b4_GpuRigidBodyPipelineCUDA::stepSimulation(float deltaTime)
{
	b4_FpControlGuard fpGuard;
	//	(the step computes the AABBs before it moves the bodies: after it, queries refresh them; refreshQueryAabbs)
	struct MarkQueryAabbsStale
	{
		b4_GpuRigidBodyPipelineInternalDataCUDA* d;
		~MarkQueryAabbsStale() { d->m_queryAabbsStale = true; }
	} markQueryAabbsStale{m_data};
	applyCenterOfMassOffsets();
	validateSolverGroups();
	//	The step waits for no counts (unless B4_EXACT_COUNTS=1): its stages are sized
	//	by capacities that follow earlier steps' counts; the stage API, called on its
	//	own, keeps the exact counts. The contacts' count stays on the device where the
	//	solver accepts a device count: PGS manifold contacts or primal Newton.
#ifdef B4_CPU
	//	(the CPU engine: on by default - the counts are host memory, read without waiting - B4_EXACT_COUNTS=0: off)
	static const bool exact = !getenv("B4_EXACT_COUNTS") || atoi(getenv("B4_EXACT_COUNTS")) != 0;
#else
	static const bool exactEnv = getenv("B4_EXACT_COUNTS") && atoi(getenv("B4_EXACT_COUNTS")) != 0;
	const bool exact = exactEnv || m_data->m_exactCounts;
#endif
	const bool deviceContactCount = !exact && (manifoldModelActive() || m_data->m_stepSolver == m_data->m_newton);
	m_data->m_broadphaseSap->setExactCounts(exact);
	m_data->m_pairsAreCapacity = !exact;
	m_data->m_narrowphase->setExactCounts(exact);
	m_data->m_narrowphase->setExactContactCount(!deviceContactCount);
	m_data->m_solver2->setContactsAreCapacity(deviceContactCount);
	struct RestoreExact
	{
		b4_GpuRigidBodyPipelineInternalDataCUDA* d;
		~RestoreExact()
		{
			d->m_broadphaseSap->setExactCounts(true);
			d->m_pairsAreCapacity = false;
			d->m_narrowphase->setExactCounts(true);
			d->m_narrowphase->setExactContactCount(true);
			d->m_solver2->setContactsAreCapacity(false);
		}
	} restore{m_data};

	//	A step the caller captures into a CUDA graph of its own (its stream capturing, as
	//	mujoco_warp's emulation does when its user captures mjw.step): no waiting for
	//	earlier steps (the host records the launches, nothing runs), and no graph of
	//	MMP's (captures do not nest); its counts are written when the graph runs.
	cudaStreamCaptureStatus callerCapture = cudaStreamCaptureStatusNone;
	if (m_data->m_stream)
		B4_CUDA_CHECK(cudaStreamIsCapturing(m_data->m_stream, &callerCapture));
	const bool callerCaptures = callerCapture != cudaStreamCaptureStatusNone;
	//	(and the narrowphase's counts stay on the device: launches as wide as the capacities, no first counts read)
	//	(the broadphase's pair count too, where it has a device-only mode: the LBVH reads it back otherwise)
	struct DeviceOnlyCounts
	{
		b4_GpuRigidBodyPipelineInternalDataCUDA* d;
		bool on, pairs;
		~DeviceOnlyCounts()
		{
			if (on)
				d->m_narrowphase->setDeviceOnlyCounts(false);
			if (pairs)
				d->m_broadphaseSap->setDeviceOnlyPairs(false);
		}
	} deviceOnlyCounts{m_data, callerCaptures || m_data->m_deviceOnlyCounts, false};
	if (deviceOnlyCounts.on)
	{
		m_data->m_narrowphase->setDeviceOnlyCounts(true);
		deviceOnlyCounts.pairs = m_data->m_broadphaseSap->setDeviceOnlyPairs(true, 0);
	}
	//	(in the caller's capture as in MMP's own: stages may allocate (this thread's capture mode relaxed meanwhile,
	//	as warp captures thread-local), buffers they free are kept, and no first count is read back)
	struct CallerCapture
	{
		bool on;
		cudaStream_t previous;
		cudaStreamCaptureMode mode = cudaStreamCaptureModeRelaxed;
		CallerCapture(bool captures, cudaStream_t stream) : on(captures), previous(b4_CapturedStreamRef())
		{
			if (!on)
				return;
			B4_CUDA_CHECK(cudaThreadExchangeStreamCaptureMode(&mode));
			b4_CapturedStreamRef() = stream;
		}
		~CallerCapture()
		{
			if (!on)
				return;
			b4_CapturedStreamRef() = previous;
			cudaThreadExchangeStreamCaptureMode(&mode);
		}
	} callerCaptureScope{callerCaptures, m_data->m_stream};

	//	At most B4_STEPS_IN_FLIGHT (2) steps queued on the device: a step first
	//	waits for the end of the one that many steps back, so the device always has
	//	the last one to run, and the host does not run ahead without bound. The
	//	capacities follow the counts of the steps that many back (see
	//	b4_AsyncCountsCUDA), which are then done.
	static const int stepsInFlight = b4_AsyncCountsCUDA<int>::stepsInFlight();
	struct RecordStepEnd
	{
		b4_GpuRigidBodyPipelineInternalDataCUDA* d;
		bool captured;
		~RecordStepEnd()
		{
			if (stepsInFlight <= 0 || captured)
				return;
			cudaEvent_t& event = d->m_stepEnds[d->m_numSteps % stepsInFlight];
			if (!event)
				B4_CUDA_CHECK(cudaEventCreateWithFlags(&event, cudaEventDisableTiming));
			B4_CUDA_CHECK(cudaEventRecord(event, d->m_stream));
			++d->m_numSteps;
		}
	} recordStepEnd{m_data, callerCaptures};
	if (stepsInFlight > 0 && m_data->m_numSteps >= stepsInFlight && !callerCaptures)
		B4_CUDA_CHECK(cudaEventSynchronize(m_data->m_stepEnds[m_data->m_numSteps % stepsInFlight]));
	//	Buffers freed while earlier steps were captured, now that those ran, and the
	//	robots' tables if they changed (both wait for the stream, if anything).
	//	(not in the caller's capture: its graph may run again and again, with what it was captured with)
	if (!callerCaptures)
		b4_FreeDeferredCUDA(m_data->m_stream);
	prepareArticulations();
	flushBodyMutations();
	prepareBodyProperties();
	if (!m_data->m_bulletBodies.empty() && !callerCaptures)
		runSweptCcdPrePass(deltaTime);

	//	The whole step as one CUDA graph: captured every step and fed to
	//	cudaGraphExecUpdate, which keeps the executable graph while only parameters
	//	change, so the host just records the launches (a fraction of the cost of
	//	launching them) and the device runs them back to back. Only a step that waits
	//	for nothing can be captured: with the counts on the device, one after a step
	//	that did not wait (the first counts are read back while they settle).
	//	B4_STEP_GRAPH=0 turns it off.
	static const bool stepGraph = !getenv("B4_STEP_GRAPH") || atoi(getenv("B4_STEP_GRAPH")) != 0;
	if (B4_HAS_CUDA_GRAPHS && stepGraph && m_data->m_useStepGraph && manifoldModelActive() && deviceContactCount && !m_data->m_lastStepSynced &&
		!callerCaptures &&
		!m_data->m_stepGraphFailed &&
		!m_data->m_enableContactEvents &&
		m_data->m_bulletBodies.empty() &&
		!m_data->m_enableSleeping &&
		m_data->m_stream && !m_data->m_joints.size() && !m_data->m_cpuConstraints.size() &&
		(!m_data->m_articulations || m_data->m_articulations->capturable()))
	{
		captureStep(deltaTime);
		return;
	}
	const unsigned long long syncs = b4_HostSyncsRef();
	stepStages(deltaTime);
	m_data->m_lastStepSynced = b4_HostSyncsRef() != syncs;
	if (m_data->m_enableSleeping && !callerCaptures)
		updateSleeping(deltaTime);
	if (m_data->m_enableContactEvents && !callerCaptures)
		harvestContactEvents();
}

void b4_GpuRigidBodyPipelineCUDA::setUseStepGraph(bool use) { m_data->m_useStepGraph = use; }

void b4_GpuRigidBodyPipelineCUDA::setExactCounts(bool exact) { m_data->m_exactCounts = exact; }

bool b4_GpuRigidBodyPipelineCUDA::getExactCounts() const { return m_data->m_exactCounts; }

void b4_GpuRigidBodyPipelineCUDA::setDeviceOnlyCounts(bool on) { m_data->m_deviceOnlyCounts = on; }

bool b4_GpuRigidBodyPipelineCUDA::setTrackActiveBodies(bool track)
{
	auto* lbvh = (m_data->m_broadphaseSap && m_data->m_broadphaseSap->getBroadphaseKind() == B4_BROADPHASE_LBVH)
					 ? static_cast<b4_GpuParallelLinearBvhBroadphaseCUDA*>(m_data->m_broadphaseSap)
					 : nullptr;
	if (!lbvh || !m_data->m_activeBodies)
		return false;
	if (track != m_data->m_trackActiveBodies)
		//	(built again when it is turned on: the bodies may have changed in the meantime)
		m_data->m_activeBodies->invalidate();
	m_data->m_trackActiveBodies = track;
	lbvh->setActiveBodies(track ? m_data->m_activeBodies : nullptr);
	return track;
}

bool b4_GpuRigidBodyPipelineCUDA::getTrackActiveBodies() const { return m_data->m_trackActiveBodies; }

void b4_GpuRigidBodyPipelineCUDA::getActiveBodyCounts(int* listed, int* active, int* parked, long long* builds) const
{
	const b4_GpuActiveBodiesCUDA* a = m_data->m_trackActiveBodies ? m_data->m_activeBodies : nullptr;
	int counts[b4_cuda::active::NUM_COUNTS] = {};
	if (a)
		a->readCounts(counts);
	*listed = a ? counts[b4_cuda::active::COUNT_LISTED] : -1;
	*active = a ? counts[b4_cuda::active::COUNT_ACTIVE] : -1;
	*parked = a ? counts[b4_cuda::active::COUNT_PARKED] : -1;
	*builds = a ? a->numBuilds() : 0;
}

#ifndef B4_CPU  //	(the CPU engine has no graphs to dump)
//	B4_STEP_GRAPH_DUMP=<dir> (debug): the step graphs of captures B4_STEP_GRAPH_DUMP_FROM (20) to +_COUNT (6), one
//	text file each, node by node in creation order: a kernel's function, launch shape and parameter bytes, a memset's
//	or memcpy's shape, a child graph's nodes - so that a diff of two consecutive files shows what makes them differ.
#include <cuda.h>
namespace
{
template <class F>
F driverEntry(const char* name)
{
	void* fn = nullptr;
	cudaDriverEntryPointQueryResult status;
	if (cudaGetDriverEntryPointByVersion(name, &fn, 12040, cudaEnableDefault, &status) != cudaSuccess ||
		status != cudaDriverEntryPointSuccess)
		return nullptr;
	return reinterpret_cast<F>(fn);
}

void dumpGraphNodes(FILE* f, cudaGraph_t graph, const b4_String& prefix)
{
	using GetParams = CUresult (*)(CUgraphNode, CUDA_KERNEL_NODE_PARAMS*);
	using FuncName = CUresult (*)(const char**, CUfunction);
	using ParamInfo = CUresult (*)(CUfunction, size_t, size_t*, size_t*);
	using KernelFunction = CUresult (*)(CUfunction*, CUkernel);
	static const GetParams getParams = driverEntry<GetParams>("cuGraphKernelNodeGetParams");
	static const FuncName funcName = driverEntry<FuncName>("cuFuncGetName");
	static const ParamInfo paramInfo = driverEntry<ParamInfo>("cuFuncGetParamInfo");
	static const KernelFunction kernelFunction = driverEntry<KernelFunction>("cuKernelGetFunction");
	size_t n = 0;
	cudaGraphGetNodes(graph, nullptr, &n);
	b4_Array<cudaGraphNode_t> nodes(n);
	cudaGraphGetNodes(graph, nodes.data(), &n);
	fprintf(f, "%snodes %zu\n", prefix.c_str(), n);
	for (size_t i = 0; i < n; ++i)
	{
		cudaGraphNodeType type;
		cudaGraphNodeGetType(nodes[i], &type);
		fprintf(f, "%s%zu ", prefix.c_str(), i);
		if (type == cudaGraphNodeTypeKernel && getParams)
		{
			CUDA_KERNEL_NODE_PARAMS p;
			memset(&p, 0, sizeof(p));
			getParams((CUgraphNode)nodes[i], &p);
			CUfunction func = p.func;
			if (!func && p.kern && kernelFunction)
				kernelFunction(&func, p.kern);
			const char* name = "?";
			if (func && funcName)
				funcName(&name, func);
			fprintf(f, "kernel %s grid %u,%u,%u block %u,%u,%u smem %u params", name, p.gridDimX, p.gridDimY, p.gridDimZ,
					p.blockDimX, p.blockDimY, p.blockDimZ, p.sharedMemBytes);
			for (size_t k = 0; func && paramInfo && p.kernelParams; ++k)
			{
				size_t offset = 0, size = 0;
				if (paramInfo(func, k, &offset, &size) != CUDA_SUCCESS)
					break;
				const unsigned char* bytes = static_cast<const unsigned char*>(p.kernelParams[k]);
				fprintf(f, " %zu:", k);
				for (size_t b = 0; b < size; ++b)
					fprintf(f, "%02x", bytes[b]);
			}
			fprintf(f, "\n");
		}
		else if (type == cudaGraphNodeTypeMemset)
		{
			cudaMemsetParams p;
			cudaGraphMemsetNodeGetParams(nodes[i], &p);
			fprintf(f, "memset %p value %u element %u width %zu height %zu pitch %zu\n", p.dst, p.value, p.elementSize,
					p.width, p.height, p.pitch);
		}
		else if (type == cudaGraphNodeTypeMemcpy)
		{
			cudaMemcpy3DParms p;
			cudaGraphMemcpyNodeGetParams(nodes[i], &p);
			fprintf(f, "memcpy src %p dst %p extent %zu,%zu,%zu kind %d\n", p.srcPtr.ptr, p.dstPtr.ptr, p.extent.width,
					p.extent.height, p.extent.depth, (int)p.kind);
		}
		else if (type == cudaGraphNodeTypeGraph)
		{
			cudaGraph_t child = nullptr;
			cudaGraphChildGraphNodeGetGraph(nodes[i], &child);
			fprintf(f, "child graph\n");
			dumpGraphNodes(f, child, prefix + "  ");
		}
		else
			fprintf(f, "type %d\n", (int)type);
	}
}

void dumpStepGraph(cudaGraph_t graph, unsigned long long capture)
{
	static const char* dir = getenv("B4_STEP_GRAPH_DUMP");
	static const unsigned long long from = getenv("B4_STEP_GRAPH_DUMP_FROM") ? atoll(getenv("B4_STEP_GRAPH_DUMP_FROM")) : 20;
	static const unsigned long long count = getenv("B4_STEP_GRAPH_DUMP_COUNT") ? atoll(getenv("B4_STEP_GRAPH_DUMP_COUNT")) : 6;
	if (!dir || capture < from || capture >= from + count)
		return;
	const b4_String path = b4_String::format("%s/step_graph_%llu.txt", dir, capture);
	FILE* f = fopen(path.c_str(), "w");
	if (!f)
		return;
	dumpGraphNodes(f, graph, "");
	fclose(f);
}
}  // namespace
#endif

void b4_GpuRigidBodyPipelineCUDA::captureStep(float deltaTime)
{
	cudaStream_t stream = m_data->m_stream;
	//	(relaxed: a stage may allocate, see b4_CapturedStreamRef)
	B4_CUDA_CHECK(cudaStreamBeginCapture(stream, cudaStreamCaptureModeRelaxed));
	b4_CapturedStreamRef() = stream;
	//	(the graph is launched once: the async counts the step issues are numbered on the device, b4_AsyncCountsCUDA)
	b4_OwnCaptureIssues().clear();
	b4_OwnStepCaptureRef() = true;
	stepStages(deltaTime);
	b4_OwnStepCaptureRef() = false;
	b4_CapturedStreamRef() = 0;
	cudaGraph_t graph = nullptr;
	const cudaError_t err = cudaStreamEndCapture(stream, &graph);
	if (err != cudaSuccess || !graph)
	{
		//	(something in the step waited for the stream after all; the counts it issued never come)
		b4_RollBackOwnCaptureIssues();
		cudaGetLastError();
		b4_Error("Error: a step could not be captured into a CUDA graph (%s), and was lost; no more steps are "
				  "captured\n",
				  cudaGetErrorString(err));
		m_data->m_stepGraphFailed = true;
		return;
	}
	b4_OwnCaptureIssues().clear();
	++m_data->m_stepCaptures;
#ifndef B4_CPU
	dumpStepGraph(graph, m_data->m_stepCaptures);
#endif
	cudaGraphExec_t& exec = m_data->m_stepExec;
	if (exec)
	{
		cudaGraphExecUpdateResultInfo info;
		memset(&info, 0, sizeof(info));
		if (cudaGraphExecUpdate(exec, graph, &info) != cudaSuccess || info.result != cudaGraphExecUpdateSuccess)
		{
			//	(the launches changed, not just their parameters)
			cudaGetLastError();
			B4_CUDA_CHECK(cudaGraphExecDestroy(exec));
			exec = nullptr;
		}
	}
	if (!exec)
	{
		B4_CUDA_CHECK(cudaGraphInstantiate(&exec, graph, 0));
		++m_data->m_stepInstantiations;
	}
	B4_CUDA_CHECK(cudaGraphLaunch(exec, stream));
	B4_CUDA_CHECK(cudaGraphDestroy(graph));
}

void b4_GpuRigidBodyPipelineCUDA::stepStages(float deltaTime)
{
	//	Expressed in terms of the stage API below, so a caller driving the stages
	//	by hand gets exactly the same sequence as a plain stepSimulation().
	computeAabbs();
	//	(the counts, or with the counts on the device, capacities)
	computeOverlappingPairs();
	int numContacts = computeContacts(0, -1);
	if ((m_data->m_bodyPropsGpu && m_data->m_bodyPropsGpu->size() > 0) ||
		(m_data->m_filterPairsGpu && m_data->m_filterPairsGpu->size() > 0))
	{
		const int* gCount = m_data->m_solver2->getContactsAreCapacity() ? m_data->m_narrowphase->getNumContactsGpuPtr() : nullptr;
		const b4_BodyProperties* propsGpu = (m_data->m_bodyPropsGpu && m_data->m_bodyPropsGpu->size() > 0)
												? m_data->m_bodyPropsGpu->getDeviceBuffer()
												: nullptr;
		const int numProps = m_data->m_bodyPropsGpu ? (int)m_data->m_bodyPropsGpu->size() : 0;
		const unsigned long long* pairsGpu = (m_data->m_filterPairsGpu && m_data->m_filterPairsGpu->size() > 0)
												 ? m_data->m_filterPairsGpu->getDeviceBuffer()
												 : nullptr;
		const int numFilterPairs = m_data->m_filterPairsGpu ? (int)m_data->m_filterPairsGpu->size() : 0;
		b4_ContactEvent* sensorOut =
			(m_data->m_enableContactEvents && m_data->m_sensorEventsGpu && m_data->m_sensorEventsGpu->size() > 0)
				? m_data->m_sensorEventsGpu->getDeviceBuffer()
				: nullptr;
		int* sensorCountGpu = (sensorOut && m_data->m_sensorEventCountGpu) ? m_data->m_sensorEventCountGpu->getDeviceBuffer() : nullptr;
		const int sensorCap = sensorOut ? (int)m_data->m_sensorEventsGpu->size() : 0;
		b4_cuda::pgsmanifold::filterContacts(
			numContacts, reinterpret_cast<b4_cuContact4Data*>(m_data->m_narrowphase->getContactsGpu()),
			propsGpu, numProps, pairsGpu, numFilterPairs, sensorOut, sensorCountGpu, sensorCap, m_data->m_stream, gCount);
	}
	solveJoints(deltaTime);

	//	The caller's contacts (setExternalContacts) after the narrowphase's, in a buffer of the step's whose count
	//	stays on the device: the rest of the step takes that buffer as the stage API takes a caller's contacts.
	b4_Contact4* contacts = 0;
	struct RestoreExternal
	{
		b4_GpuRigidBodyPipelineInternalDataCUDA* d;
		bool on, capacity;
		~RestoreExternal()
		{
			if (!on)
				return;
			d->m_externalContactCountGpu = nullptr;
			d->m_solver2->setContactsAreCapacity(capacity);
		}
	} restoreExternal{m_data, false, m_data->m_solver2->getContactsAreCapacity()};
	if (m_data->m_externalContacts && m_data->m_externalCapacity > 0 &&
		(manifoldModelActive() || m_data->m_stepSolver == m_data->m_newton))
	{
		auto& d = *m_data;
		const int own = numContacts;
		const int capacity = own + d.m_externalCapacity;
		if (!d.m_combinedContacts)
		{
			d.m_combinedContacts = new b4_CudaArray<b4_Contact4>(d.m_stream);
			d.m_combinedCountGpu = new b4_CudaArray<int>(d.m_stream);
			d.m_combinedCountGpu->resize(1);
		}
		//	(grown only, without a copy: the step's graph keeps its pointer while it is big enough)
		if (d.m_combinedContacts->size() < capacity)
			d.m_combinedContacts->resize(capacity, false);
		contacts = d.m_combinedContacts->getDeviceBuffer();
		b4_cuda::pgsmanifold::appendContacts(
			reinterpret_cast<const b4_cuContact4Data*>(d.m_narrowphase->getContactsGpu()),
			d.m_narrowphase->getNumContactsGpuPtr(), own, reinterpret_cast<const b4_cuContact4Data*>(d.m_externalContacts),
			d.m_externalCountGpu, d.m_externalCapacity, reinterpret_cast<b4_cuContact4Data*>(contacts),
			d.m_combinedCountGpu->getDeviceBuffer(), d.m_stream);
		numContacts = capacity;
		restoreExternal.on = true;
		d.m_externalContactCountGpu = d.m_combinedCountGpu->getDeviceBuffer();
		d.m_solver2->setContactsAreCapacity(true);
	}

	if (m_data->m_stepSolver || !m_data->m_jointAssignments.empty() ||
		(manifoldModelActive() && !m_data->m_joints.size() && m_data->m_cpuConstraints.size()))
	{
		//	A step solver owns the rest of the step.
		// Primal Newton caches its iterative graph at the contact capacity.
		// The prepare kernel masks unused records using this step's count.
		const int* count = m_data->m_externalContactCountGpu;
		if (!contacts && m_data->m_stepSolver == m_data->m_newton && m_data->m_solver2->getContactsAreCapacity())
			count = m_data->m_narrowphase->getNumContactsGpuPtr();
		solveAndIntegrate(numContacts, contacts, deltaTime, count);
		return;
	}

	//	Sizing the solver's buffers out here: it may allocate, which the classic
	//	path's graph region below cannot. In steady state it is a no-op.
	m_data->m_solver2->reserveForContacts(numContacts, m_data->m_narrowphase->getNumRigidBodies());

	//	(outside the classic path's graph region: with exact counts its launches are
	//	sized from the contact count, which a replayed graph would keep)
	sortContactsForDeterminism(numContacts, contacts);

	//	Everything from here on is pure GPU work - no counts are read back - so it
	//	can be replayed from a CUDA graph. It is also where most of the launches
	//	are: the batching, the two sorts and 64 solver launches per step.
	//	The key has to fold in everything the captured graph bakes in, because a
	//	replay reuses all of it: the buffer pointers, the launch dimensions and
	//	every by-value kernel argument. Deliberately *not* in it is the contact
	//	count - it changes every step, and the kernels read it from device memory
	//	instead, which is the whole reason the grids can stay fixed.
	//
	//	The contact buffer alternates between two allocations on consecutive steps,
	//	so its pointer is folded in and the cache holds both variants.
	m_data->m_solver2->setTimeStep(deltaTime);
	if (m_data->m_solver2->getManifoldModel())
	{
		//	(captured with the whole step, see stepSimulation)
		batchContacts(numContacts, contacts);
		solveManifoldStep(numContacts, deltaTime);
		return;
	}
	m_data->m_solveGraph.runCached(m_data->m_stream, m_data->m_useCudaGraph, solveGraphKey(deltaTime), [&]() {
		batchContacts(numContacts, 0);
		const int substeps = std::max(m_data->m_solver2->getOptions().substeps, 1);
		for (int k = 0; k < substeps; ++k)
		{
			solveBatchedContacts(k, substeps);
			integrate(deltaTime / substeps, 1.f / substeps);
		}
	});
}

///	Identifies a captured solve+integrate graph; see the call site.
unsigned long long b4_GpuRigidBodyPipelineCUDA::solveGraphKey(float deltaTime) const
{
	unsigned long long h = 1469598103934665603ULL;
	const auto mix = [&h](unsigned long long v) {
		h ^= v;
		h *= 1099511628211ULL;
	};

	mix((unsigned long long)(uintptr_t)m_data->m_narrowphase->getContactsGpu());
	mix((unsigned long long)(uintptr_t)m_data->m_narrowphase->getBodiesGpu());
	mix((unsigned long long)(uintptr_t)m_data->m_narrowphase->getBodyInertiasGpu());
	mix((unsigned long long)(unsigned)m_data->m_narrowphase->getNumRigidBodies());
	mix((unsigned long long)(unsigned)m_data->m_narrowphase->getStatic0Index());
	mix((unsigned long long)(unsigned)m_data->m_solver2->getReservedContacts());
	mix((unsigned long long)(unsigned)m_data->m_solver2->getNumIterations());
	mix((unsigned long long)(unsigned)(m_data->m_solver2->getSortContactsForDeterminism() ? 1 : 0));
	{
		//	By-value kernel arguments of the optional sequential-impulse features.
		const b4_GpuPgsContactSolverCUDA::Options& o = m_data->m_solver2->getOptions();
		mix(o.warmStarting ? 1 : 0);
		mix(o.splitImpulse ? 1 : 0);
		mix(o.splitPush ? 1 : 0);
		mix(o.manifoldModel ? 1 : 0);
		mix(o.nesterov ? 1 : 0);
		mix((unsigned long long)(unsigned)o.substeps);
		for (float f : {o.baumgarte, o.slop, o.maxCorrection, o.warmStartTolerance, o.linearDamping})
		{
			unsigned bits = 0;
			memcpy(&bits, &f, sizeof(bits));
			mix(bits);
		}
	}

	const b4_cuInt4 grid = getSolverGridDimensions();
	mix(grid.x);
	mix(grid.y);
	mix(grid.z);
	float cell = m_data->m_solver2->getBatchCellSize();
	unsigned cellBits = 0;
	memcpy(&cellBits, &cell, sizeof(cellBits));
	mix(cellBits);

	unsigned dtBits = 0;
	memcpy(&dtBits, &deltaTime, sizeof(dtBits));
	mix(dtBits);
	return h;
}

void b4_GpuRigidBodyPipelineCUDA::setStepSolver(b4_GpuStepSolverCUDA* solver)
{
	if (!m_data->m_jointAssignments.empty() && solver && solver != m_data->m_dvi && solver != m_data->m_newton)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Per-joint routing requires a built-in world solver");
		return;
	}
	if (solver != m_data->m_stepSolver && solver)
		solver->reset();
	m_data->m_stepSolver = solver;
}

b4_GpuStepSolverCUDA* b4_GpuRigidBodyPipelineCUDA::getStepSolver() const { return m_data->m_stepSolver; }

void b4_GpuRigidBodyPipelineCUDA::setSolverType(b4_SolverTypeCUDA type)
{
	if (type == B4_SOLVER_PGS)
		setStepSolver(nullptr);
	else if (type == B4_SOLVER_PRIMAL_NEWTON)
		setStepSolver(m_data->m_newton);
	else if (type == B4_SOLVER_DVI)
		setStepSolver(m_data->m_dvi);
	//	B4_SOLVER_CUSTOM: install the solver with setStepSolver().
}

b4_SolverTypeCUDA b4_GpuRigidBodyPipelineCUDA::getSolverType() const
{
	if (!m_data->m_stepSolver)
		return B4_SOLVER_PGS;
	if (m_data->m_stepSolver == m_data->m_dvi)
		return B4_SOLVER_DVI;
	if (m_data->m_stepSolver == m_data->m_newton)
		return B4_SOLVER_PRIMAL_NEWTON;
	return B4_SOLVER_CUSTOM;
}

b4_GpuPgsContactSolverCUDA* b4_GpuRigidBodyPipelineCUDA::getPgsContactSolver() { return m_data->m_solver2; }

b4_GpuPrimalNewtonSolverCUDA* b4_GpuRigidBodyPipelineCUDA::getPrimalNewtonSolver() { return m_data->m_newton; }
b4_GpuDviSolverCUDA* b4_GpuRigidBodyPipelineCUDA::getDviSolver() { return m_data->m_dvi; }

void b4_GpuRigidBodyPipelineCUDA::setBodyRegistrationMargin(float margin)
{
	if (!std::isfinite(margin) || margin < 0.f)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "body registration margin must be finite and nonnegative");
		return;
	}
	m_data->m_bodyRegistrationMargin = margin;
}

void b4_GpuRigidBodyPipelineCUDA::setInertiaModel(b4_InertiaModelCUDA model) { m_data->m_inertiaModel = model; }

b4_InertiaModelCUDA b4_GpuRigidBodyPipelineCUDA::getInertiaModel() const
{
	return (b4_InertiaModelCUDA)m_data->m_inertiaModel;
}

bool b4_GpuRigidBodyPipelineCUDA::computeCollidableMassProperties(int collidableIndex, float density,
																   b4_MassProperties& out) const
{
	out = b4_MassProperties();
	b4_GpuNarrowPhaseCUDA* np = m_data->m_narrowphase;
	b4_GpuNarrowPhaseInternalDataCUDA* data = np->getInternalData();
	//	(the host's collidables: a body is registered before they are uploaded)
	if (collidableIndex < 0 || collidableIndex >= data->m_collidablesCPU.size())
		return false;
	const b4_Collidable& col = np->getCollidableCpu(collidableIndex);
	switch (col.m_shapeType)
	{
		case SHAPE_SPHERE:
			b4_ComputeSphereMass(col.m_radius, density, out);
			return true;
		case SHAPE_CAPSULE:
			b4_ComputeCapsuleMass(col.m_radius, col.m_height, density, out);
			return true;
		case SHAPE_CONVEX_HULL:
		{
			if (col.m_shapeIndex < 0 || col.m_shapeIndex >= data->m_convexPolyhedra.size())
				return false;
			//	the exact hull of its vertices (the narrowphase's faces merge near-coplanar neighbours, no longer planar)
			const b4_ConvexPolyhedronData& hull = data->m_convexPolyhedra[col.m_shapeIndex];
			return b4_ComputeConvexHullMass(&data->m_convexVertices[hull.m_vertexOffset].x, 4, hull.m_numVertices,
											density, out);
		}
		case SHAPE_COMPOUND_OF_CONVEX_HULLS:
		{
			bool any = false;
			for (int i = 0; i < col.m_numChildShapes; i++)
			{
				const b4_GpuChildShape& child = data->m_cpuChildShapes[col.m_shapeIndex + i];
				if (child.m_shapeIndex == collidableIndex)
					continue;
				b4_MassProperties part;
				if (!computeCollidableMassProperties(child.m_shapeIndex, density, part))
					return false;
				const float position[3] = {child.m_childPosition.x, child.m_childPosition.y, child.m_childPosition.z};
				const float orientation[4] = {child.m_childOrientation.x, child.m_childOrientation.y,
											  child.m_childOrientation.z, child.m_childOrientation.w};
				b4_TransformMass(part, position, orientation, part);
				b4_AddMass(out, part, out);
				any = true;
			}
			return any;
		}
	}
	return false;
}

namespace
{
//	setInertiaModel, or the environment's B4_INERTIA=exact|aabb
int effectiveInertiaModel(int model)
{
	static const int fromEnv = []() {
		const char* e = getenv("B4_INERTIA");
		if (!e || !e[0])
			return -1;
		if (strcmp(e, "aabb") == 0)
			return (int)B4_INERTIA_AABB;
		if (strcmp(e, "exact") == 0 || strcmp(e, "auto") == 0 || strcmp(e, "shape") == 0)
			return (int)B4_INERTIA_EXACT;
		b4_Warning("B4_INERTIA=%s: expected exact or aabb\n", e);
		return -1;
	}();
	return fromEnv >= 0 ? fromEnv : model;
}
}  // namespace

bool b4_GpuRigidBodyPipelineCUDA::setJointSolver(int uid, int solver, int iterations)
{
	if (solver != B4_JOINT_SOLVER_DEFAULT && solver != B4_JOINT_SOLVER_PGS && solver != B4_JOINT_SOLVER_DVI &&
		!m_data->m_jointBackends.contains(solver))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Unknown joint solver ID");
		return false;
	}
	if (iterations < 1)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Joint iterations must be positive");
		return false;
	}
	if (solver != B4_JOINT_SOLVER_DEFAULT && (m_data->m_joints.size() ||
		(m_data->m_stepSolver && m_data->m_stepSolver != m_data->m_dvi && m_data->m_stepSolver != m_data->m_newton)))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Per-joint routing requires GPU generic joints and a built-in world solver");
		return false;
	}
	//	m_constraintIndices makes this O(1); a linear scan made building a scene with N joints O(N^2)
	//	(131072 joints took 14 s).
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx) return false;
	const auto& c = m_data->m_cpuConstraints[*idx];
	if (solver == B4_JOINT_SOLVER_DVI && softStepOnly(c))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Distance joints and point-joint springs are PGS soft joints: DVI cannot solve them");
		return false;
	}
	if (solver == B4_JOINT_SOLVER_DEFAULT) m_data->m_jointAssignments.erase(uid);
	else m_data->m_jointAssignments[uid] = b4_JointKeyCUDA{solver, solver == B4_JOINT_SOLVER_DVI ? 0 : iterations};
	m_data->m_jointRoutingKey.clear();
	m_data->m_solveGraph.reset();
	return true;
}

int b4_GpuRigidBodyPipelineCUDA::getJointSolver(int uid) const
{
	if (m_data->m_constraintIndices.contains(uid))
	{
		const b4_JointKeyCUDA* it = m_data->m_jointAssignments.find(uid);
		return !it ? B4_JOINT_SOLVER_DEFAULT : it->first;
	}
	b4_ReportError(B4_ERR_INVALID_ARG, "Unknown constraint UID");
	return -1;
}

int b4_GpuRigidBodyPipelineCUDA::getJointSolverIterations(int uid) const
{
	if (getJointSolver(uid) < 0) return -1;
	const b4_JointKeyCUDA* it = m_data->m_jointAssignments.find(uid);
	return !it ? 4 : it->second;
}

void b4_GpuRigidBodyPipelineCUDA::setJointCouplingIterations(int iterations)
{
	if (iterations < 1)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Joint coupling iterations must be positive");
		return;
	}
	m_data->m_jointCouplingIterations = iterations;
}
int b4_GpuRigidBodyPipelineCUDA::getJointCouplingIterations() const { return m_data->m_jointCouplingIterations; }

void b4_GpuRigidBodyPipelineCUDA::registerJointSolver(int id, b4_GpuJointSolverCUDA* solver)
{
	if (id < B4_JOINT_SOLVER_CUSTOM_FIRST || !solver)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Custom joint solvers require a non-null backend and ID >= 100");
		return;
	}
	m_data->m_jointBackends[id] = solver;
}

void b4_GpuRigidBodyPipelineCUDA::solveMixedJointsAndIntegrate(int numContacts, b4_Contact4* contacts, float dt)
{
	auto& d = *m_data;
	if (!std::isfinite(dt) || dt <= 0.f || numContacts < 0)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Invalid mixed solver time step or contact count");
		return;
	}
	if (d.m_joints.size() || (d.m_stepSolver && d.m_stepSolver != d.m_dvi && d.m_stepSolver != d.m_newton))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Per-joint routing requires GPU generic joints and a built-in world solver");
		return;
	}
	const int nb = d.m_narrowphase->getNumRigidBodies();
	if (!nb) return;
	if (d.m_constraintsDirty)
	{
		d.m_gpuConstraints->copyFromHost(d.m_cpuConstraints);
		d.m_constraintsDirty = false;
	}
	const bool dviContacts = d.m_stepSolver == d.m_dvi;
	const bool primalContacts = d.m_stepSolver == d.m_newton;
	const bool manifoldContacts = manifoldModelActive();
	if (d.m_numSolverGroups && !manifoldContacts)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Independent solver groups require PGS manifold contacts");
		return;
	}
	const int defaultSolver = dviContacts ? B4_JOINT_SOLVER_DVI : B4_JOINT_SOLVER_PGS;
	using Key = b4_JointKeyCUDA;
	const Key contactKey = dviContacts ? Key{B4_JOINT_SOLVER_DVI, 0} : Key{b4_ContactBatch, 0};
	// Target updates are device-only and never change routing. Rebuild CPU
	// topology metadata only after create/remove/motor-enable/assignment changes,
	// or a change of world solver/body count; not once per simulation frame.
	const b4_Array<int> signature{nb, defaultSolver, manifoldContacts ? 1 : 0};
	if (signature != d.m_jointRoutingKey)
	{
		b4_HashMap<Key, b4_AlignedObjectArray<int>> routing;
		for (int i = 0; i < d.m_cpuConstraints.size(); ++i)
		{
			const auto& joint = d.m_cpuConstraints[i];
			const Key* found = d.m_jointAssignments.find(joint.m_uid);
			Key key = !found ? Key{defaultSolver, dviContacts ? 0 : 4} : *found;
			if (!found && key.first == B4_JOINT_SOLVER_DVI && softStepOnly(joint))
				key = Key{B4_JOINT_SOLVER_PGS, 4};  //	(the soft step's under DVI too: coupled through the sweeps)
			routing[key].push_back(i);
			if (key.first == B4_JOINT_SOLVER_DVI && hasJointDissipation(joint))
			{
				if (!manifoldContacts)
				{
					b4_ReportError(B4_ERR_INVALID_ARG, "DVI joint damping/friction requires PGS manifold contacts (the soft step)");
					return;
				}
				routing[Key{b4_JointDissipationBatch, 0}].push_back(i);
			}
		}
		if (!manifoldContacts) routing[contactKey];
		b4_Array<Key> sortedKeys;
		sortedKeys.reserve(routing.size());
		for (const auto& entry : routing)
			sortedKeys.push_back(entry.key);
		b4_Sort(sortedKeys.begin(), sortedKeys.end());
		for (auto& entry : d.m_jointBatches)
			delete entry.value;
		d.m_jointBatches.clear();
		for (const Key& key : sortedKeys)
		{
			const b4_AlignedObjectArray<int>& list = *routing.find(key);
			auto* batch = new b4_JointSolverBatchCUDA(d.m_stream);
			const auto grid = getSolverGridDimensions();
			batch->pgs.setGridDimensions(grid.x, grid.y, grid.z);
			batch->pgs.setBatchCellSize(getBatchCellSize());
			batch->pgs.setBatchingMode(d.m_jointBatchingMode);
			batch->pgs.setIndependentGroups(d.m_numSolverGroups ? d.m_bodySolverGroups->getDeviceBuffer() : nullptr, d.m_numSolverGroups);
			batch->pgs.setDissipationOnly(key.first == b4_JointDissipationBatch);
			for (int i = 0; i < list.size(); ++i) batch->host.push_back(d.m_cpuConstraints[list[i]]);
			batch->indices.copyFromHost(list);
			batch->device.resize(list.size());
			batch->input.resize(nb);
			batch->correction.resize(nb);
			d.m_jointBatches.insert(key, batch);
		}
		d.m_jointRoutingKey = signature;
	}
	if (!d.m_pendingSoftJoints.empty())  //	(warm starts imported for these batches, importWarmState)
	{
		for (const auto& entry : d.m_pendingSoftJoints)
		{
			b4_JointSolverBatchCUDA** found = d.m_jointBatches.find(entry.key);
			if (found &&
				entry.value.size() == (*found)->host.size() * b4_GpuPgsConstraintSolverCUDA::softJointStateSize())
				(*found)->pgs.importSoftJoints(entry.value);
		}
		d.m_pendingSoftJoints.clear();
	}
	using namespace b4_cuda::dvi;
	auto* bodies = reinterpret_cast<b4_cuda::joint::b4_RigidBodyCL*>(d.m_narrowphase->getBodiesGpu());
	auto* inertias = reinterpret_cast<b4_cuda::joint::BodyInertia*>(d.m_narrowphase->getBodyInertiasGpu());
	auto* all = reinterpret_cast<b4_cuda::joint::b4_GpuGenericConstraint*>(d.m_gpuConstraints->getDeviceBuffer());
	b4_GpuStepSolverArgsCUDA args;
	args.numBodies = nb;
	args.bodies = d.m_narrowphase->getBodiesGpu();
	args.inertias = d.m_narrowphase->getBodyInertiasGpu();
	args.numContacts = (dviContacts || primalContacts || manifoldContacts) ? numContacts : 0;
	if (primalContacts) args.gNumContacts = d.m_externalContactCountGpu;
	args.contacts = contacts ? contacts : d.m_narrowphase->getContactsGpu();
	args.static0Index = d.m_narrowphase->getStatic0Index();
	args.localAabbs = d.m_narrowphase->getAabbLocalSpaceBufferGpu();
	args.collidableFlags = d.m_narrowphase->getCollidableFlagsGpu();
	for (int i = 0; i < 3; ++i) args.gravity[i] = d.m_gravity[i];
	args.timeStep = dt;
	args.stream = d.m_stream;
	//	(the solver's buffers sized before the sort uses them, as in the other paths: buffers that grow after a
	//	sort used them in the same step broke the solver-groups test's second world)
	if (primalContacts)
	{
		prepareArticulations();
		d.m_newton->setArticulations(
			d.m_articulations && !d.m_articulations->empty() ? d.m_articulations : nullptr);
		d.m_newton->setPoint2PointJoints(nullptr, 0);
	}
	if (!dviContacts && !primalContacts) d.m_solver2->reserveForContacts(numContacts, d.m_narrowphase->getNumRigidBodies());
	sortContactsForDeterminism(numContacts, contacts);
	args.contactsSortedByBodies = d.m_solver2->getSortContactsForDeterminism();
	if (manifoldContacts)
	{
		//	The manifold model's contacts are batched once, outside the joint sweeps.
		d.m_solver2->setTimeStep(dt);
		batchContacts(numContacts, contacts);
		args.numContacts = d.m_contactsPrepared ? numContacts : 0;
		args.gNumContacts = args.numContacts ? d.m_preparedNumContactsGpu : nullptr;
	}
	for (auto& entry : d.m_jointBatches)
	{
		auto& batch = *entry.value;
		copyJointSubset(batch.host.size(), batch.indices.getDeviceBuffer(), all,
			reinterpret_cast<b4_cuda::joint::b4_GpuGenericConstraint*>(batch.device.getDeviceBuffer()), false, d.m_stream);
		if (entry.key.first == B4_JOINT_SOLVER_DVI)
			d.m_dvi->setJoints(batch.host, d.m_narrowphase->getBodiesCpu(), nb, batch.device.getDeviceBuffer());
	}
	auto solveSweep = [&](const b4_GpuStepSolverArgsCUDA& stepArgs, bool beginSubstep) {
		b4_CudaArray<b4_RigidBodyData> gpuBodies(d.m_stream);
		gpuBodies.setFromDeviceBuffer(stepArgs.bodies, nb);
		b4_CudaArray<b4_InertiaData> gpuInertias(d.m_stream);
		gpuInertias.setFromDeviceBuffer(stepArgs.inertias, nb);
		auto* stepBodies = reinterpret_cast<b4_cuda::joint::b4_RigidBodyCL*>(stepArgs.bodies);
		for (auto& entry : d.m_jointBatches)
		{
			auto& batch = *entry.value;
			const int solver = entry.key.first;
			// The dissipation group runs the PGS soft-step schedule on DVI joints' angular rows.
			const bool soft = solver == B4_JOINT_SOLVER_PGS || solver == b4_JointDissipationBatch;
			if (!batch.host.size() && (entry.key != contactKey || !numContacts)) continue;
			if (manifoldContacts && stepArgs.jointIterationCount > 0)
			{
				if (stepArgs.jointIteration == -1)
				{
					if (!soft) batch.correction.fillZeroAsync(nb);
					if (soft)
					{
						//	(graph colours of the batch's joints, recoloured when they or their static bodies change)
						batch.pgs.updateJointColours(batch.host.size() ? &batch.host[0] : nullptr, batch.host.size(),
													 d.m_narrowphase->getBodiesCpu(), nb);
						batch.pgs.prepareJoints(nb, &gpuBodies, &gpuInertias, batch.host.size(), &batch.device, stepArgs.timeStep, stepArgs.jointWarmStarting);
					}
					continue;
				}
                if (stepArgs.jointIteration == -2)
                {
                    if (!soft) batch.correction.fillZeroAsync(nb);
                    if (soft)
                        batch.pgs.iteratePreparedJoints(nb, &gpuBodies, &gpuInertias, batch.host.size(), &batch.device,
                            stepArgs.timeStep, 0.f, 1.f, 0.f, true);
                    continue;
                }
				const int i = stepArgs.jointIteration, total = stepArgs.jointIterationCount;
				// Spread each group's budget across the common phase. The first
				// iteration always runs, including DVI's first velocity solve.
				const int budget = std::min(total, soft ?
					std::max(entry.key.second, d.m_jointCouplingIterations) : d.m_jointCouplingIterations);
				if (i > 0 && (i * budget) / total == ((i-1) * budget) / total) continue;
				if (soft)
				{
					batch.pgs.iteratePreparedJoints(nb, &gpuBodies, &gpuInertias, batch.host.size(), &batch.device,
						stepArgs.timeStep, stepArgs.jointBiasRate, stepArgs.jointMassScale, stepArgs.jointImpulseScale, false);
					continue;
				}
			}
			if (solver == b4_JointDissipationBatch) continue;  // routed only with manifold contacts
			if (beginSubstep) batch.correction.fillZeroAsync(nb);
			beginJointGroup(nb, stepBodies, batch.correction.getDeviceBuffer(), batch.input.getDeviceBuffer(), d.m_stream);
			if (solver == B4_JOINT_SOLVER_PGS)
				batch.pgs.solveJoints(nb, &gpuBodies, &gpuInertias, batch.host.size(), &batch.device,
					stepArgs.timeStep, entry.key.second, stepArgs.jointBiasScale);
			else if (solver == B4_JOINT_SOLVER_DVI)
			{
				auto jointArgs = stepArgs;
				if (primalContacts) { jointArgs.numContacts = 0; jointArgs.gNumContacts = nullptr; }
				d.m_dvi->solveVelocities(jointArgs);
			}
			else if (solver == b4_ContactBatch && primalContacts)
				d.m_newton->solveVelocities(stepArgs);
			else if (solver == b4_ContactBatch)
			{
				d.m_solver2->setTimeStep(stepArgs.timeStep);
				batchContacts(numContacts, args.contacts);
				solveBatchedContacts();
			}
			else
			{
				auto jointArgs = stepArgs;
				jointArgs.numContacts = 0;
				jointArgs.contacts = nullptr;
				b4_GpuJointSolverCUDA** backend = d.m_jointBackends.find(solver);
				if (backend && *backend)
					(*backend)->solveJointVelocities(jointArgs, batch.host, batch.device.getDeviceBuffer(), entry.key.second);
			}
			endJointGroup(nb, stepBodies, batch.input.getDeviceBuffer(), batch.correction.getDeviceBuffer(), d.m_stream);
		}
	};
	if (manifoldContacts)
	{
		int pgsIterations = 0;
		bool onlyPgs = true;
		bool capturableJoints = true, hasDvi = false;
		for (const auto& entry : d.m_jointBatches)
		{
			if (entry.key.first == B4_JOINT_SOLVER_PGS) pgsIterations = std::max(pgsIterations, entry.key.second);
			else onlyPgs = false;
			// The dissipation group needs the soft-step iteration schedule even without PGS joints.
			if (entry.key.first == b4_JointDissipationBatch) pgsIterations = std::max(pgsIterations, 1);
			hasDvi |= entry.key.first == B4_JOINT_SOLVER_DVI;
			capturableJoints &= entry.key.first == B4_JOINT_SOLVER_PGS || entry.key.first == B4_JOINT_SOLVER_DVI ||
				entry.key.first == b4_JointDissipationBatch;
		}
		// Reserve DVI's numerical buffers before entering the PGS iteration
		// graph. All mixed sweeps then capture together, including DVI's kernels;
		// its inner graph cache detects the enclosing capture and launches inline.
		const auto dviGraphKey = hasDvi && capturableJoints ? d.m_dvi->prepareJointGraph(nb) : 0;
		auto graphKeyFn = [&]() -> unsigned long long {
			unsigned long long key = 1469598103934665603ULL;
			const auto mix = [&](unsigned long long v) { key = (key ^ v) * 1099511628211ULL; };
			mix(d.m_jointCouplingIterations);
			mix(dviGraphKey);
			for (const auto& entry : d.m_jointBatches)
			{
				mix(entry.key.first); mix(entry.key.second); mix(entry.value->host.size());
				mix((uintptr_t)entry.value->device.getDeviceBuffer());
				mix((uintptr_t)entry.value->correction.getDeviceBuffer());
				mix((uintptr_t)entry.value->input.getDeviceBuffer());
				if (entry.key.first == B4_JOINT_SOLVER_PGS || entry.key.first == b4_JointDissipationBatch)
					mix(entry.value->pgs.preparedGraphKey());
			}
			return key;
		};
		b4_GpuPgsContactSolverCUDA::JointGraphKey graphKey;
		if (capturableJoints && d.m_useCudaGraph)
			graphKey = b4_GpuPgsContactSolverCUDA::JointGraphKey::from(graphKeyFn);
		int singleBodyA = -1, singleBodyB = -1;
		bool singlePointAnchor = false;
		if (onlyPgs && d.m_jointBatches.size() == 1 && d.m_jointBatches.begin()->value->host.size() == 1)
		{
			const auto& joint = d.m_jointBatches.begin()->value->host[0];
			singleBodyA = joint.m_rbA;
			singleBodyB = joint.m_rbB;
			const auto* hostBodies = d.m_narrowphase->getBodiesCpu();
			singlePointAnchor = joint.m_constraintType == B4_GPU_POINT2POINT_CONSTRAINT_TYPE &&
				(hostBodies[singleBodyA].m_invMass == 0 || hostBodies[singleBodyB].m_invMass == 0);
		}
#ifdef B4_CPU
		//	The CPU backend solves soft joints with the contacts, in its contact solver's stages: the batches solveSweep
		//	would solve, as their solvers prepared them - or none, if one of them is another solver's.
		struct CpuJointCtx
		{
			b4_GpuRigidBodyPipelineInternalDataCUDA* d;
			Key contactKey;
			int numContacts;
		} cpuJointCtx{&d, contactKey, numContacts};
		auto cpuJointCb = [](void* raw, b4_Array<b4_cpu::JointBatch>* batches) -> bool {
			const auto& ctx = *static_cast<const CpuJointCtx*>(raw);
			auto& d = *ctx.d;
			if (batches)
				batches->clear();
			for (auto& entry : d.m_jointBatches)
			{
				auto& batch = *entry.value;
				const int solver = entry.key.first;
				if (!batch.host.size() && (entry.key != ctx.contactKey || !ctx.numContacts))
					continue;
				if (solver != B4_JOINT_SOLVER_PGS && solver != b4_JointDissipationBatch)
					return false;
				if (!batches)
					continue;
				b4_cpu::JointBatch j{};
				batch.pgs.describePreparedJoints(batch.host.size(), j);
				j.constraints = reinterpret_cast<b4_cuda::joint::b4_GpuGenericConstraint*>(batch.device.getDeviceBuffer());
				j.count = batch.host.size();
				j.iterations = std::max(entry.key.second, d.m_jointCouplingIterations);
				batches->push_back(j);
			}
			return true;
		};
		d.m_solver2->setCpuJoints(b4_cpu::JointBatches{cpuJointCb, &cpuJointCtx});
#endif
		d.m_solver2->stepManifold(args, b4_GpuPgsContactSolverCUDA::JointSweep::from(solveSweep),
			d.m_jointCouplingIterations, pgsIterations, graphKey,
			singleBodyA, singleBodyB, singlePointAnchor);
#ifdef B4_CPU
		d.m_solver2->setCpuJoints(b4_cpu::JointBatches());  //	(its references are to this call's)
#endif
		d.m_contactsPrepared = false;
	}
	else
	{
		if (primalContacts)
			d.m_newton->predict(args);
		else
			predict(nb, bodies, inertias, b4_cuMakeFloat4(args.gravity[0], args.gravity[1], args.gravity[2]), dt, d.m_stream);
		for (int sweep = 0; sweep < d.m_jointCouplingIterations; ++sweep)
			solveSweep(args, sweep == 0);
		advancePoses(nb, bodies, dt, d.m_angularDamping, d.m_stream);
		if (primalContacts && d.m_articulations && !d.m_articulations->empty())
			d.m_articulations->finishPrimalStep(dt, args.gravity, args.bodies, d.m_stream);
	}
	for (auto& entry : d.m_jointBatches)
	{
		auto& batch = *entry.value;
		// The dissipation group holds copies of DVI joints: DVI's copy carries their flags back.
		if (entry.key.first == b4_JointDissipationBatch) continue;
		copyJointSubset(batch.host.size(), batch.indices.getDeviceBuffer(), all,
			reinterpret_cast<b4_cuda::joint::b4_GpuGenericConstraint*>(batch.device.getDeviceBuffer()), true, d.m_stream);
	}
	B4_CUDA_CHECK(cudaGetLastError());
}

void b4_GpuRigidBodyPipelineCUDA::solveAndIntegrate(int numContacts, b4_Contact4* contacts, float timeStep, const int* contactCountGpu)
{
	validateSolverGroups();
	if (contactCountGpu && !manifoldModelActive() && m_data->m_stepSolver != m_data->m_newton)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Device contact counts require PGS manifold contacts or primal_newton");
		return;
	}
	struct RestoreCount
	{
		b4_GpuRigidBodyPipelineInternalDataCUDA* d;
		bool external;
		~RestoreCount() { d->m_externalContactCountGpu = nullptr; if (external) d->m_solver2->setContactsAreCapacity(false); }
	} restoreCount{m_data,contactCountGpu != nullptr};
	m_data->m_externalContactCountGpu = contactCountGpu;
	if (contactCountGpu) m_data->m_solver2->setContactsAreCapacity(true);
	// Plain unbreakable point-to-point joints (such as interactive mouse-pick anchors)
	// can be solved simultaneously inside primal_newton's single Newton+PCG solve,
	// avoiding m_jointCouplingIterations full contact solves and PGS joint batching.
	bool primalCoupledP2P = false;
	if (m_data->m_stepSolver == m_data->m_newton && m_data->m_jointAssignments.empty() &&
		!m_data->m_joints.size() && m_data->m_cpuConstraints.size())
	{
		primalCoupledP2P = true;
		for (int i = 0; i < m_data->m_cpuConstraints.size(); ++i)
		{
			const auto& c = m_data->m_cpuConstraints[i];
			if (c.m_constraintType != B4_GPU_POINT2POINT_CONSTRAINT_TYPE ||
				(c.m_flags & B4_CONSTRAINT_FLAG_POINT_SPRING) ||
				c.m_motor[0] != 0.f || c.m_motor[1] != 0.f ||
				c.m_springStiffness != 0.f || c.m_springDamping != 0.f ||
				c.m_breakingImpulseThreshold < 1.e20f)
			{
				primalCoupledP2P = false;
				break;
			}
		}
	}
	if (!primalCoupledP2P &&
		(!m_data->m_jointAssignments.empty() ||
		 ((manifoldModelActive() || m_data->m_stepSolver == m_data->m_newton) && !m_data->m_joints.size() &&
		  m_data->m_cpuConstraints.size())))
	{
		solveMixedJointsAndIntegrate(numContacts, contacts, timeStep);
		return;
	}
	b4_GpuStepSolverCUDA* solver = m_data->m_stepSolver;
	if (solver == m_data->m_dvi)
	{
		if (m_data->m_joints.size())
		{
			b4_ReportError(B4_ERR_INVALID_ARG, "DVI requires GPU generic constraints, not CPU typed constraints");
			return;
		}
		if (m_data->m_constraintsDirty)
		{
			m_data->m_gpuConstraints->copyFromHost(m_data->m_cpuConstraints);
			m_data->m_constraintsDirty = false;
		}
		m_data->m_dvi->setJoints(m_data->m_cpuConstraints, m_data->m_narrowphase->getBodiesCpu(),
			m_data->m_narrowphase->getNumRigidBodies(), m_data->m_gpuConstraints->getDeviceBuffer());
	}
	if (!solver)
	{
		//	PGS: the same sequence as the tail of stepSimulation.
		m_data->m_solver2->reserveForContacts(numContacts, m_data->m_narrowphase->getNumRigidBodies());
		m_data->m_solver2->setTimeStep(timeStep);
		sortContactsForDeterminism(numContacts, contacts);
		batchContacts(numContacts, contacts);
		if (m_data->m_solver2->getManifoldModel())
		{
			solveManifoldStep(numContacts, timeStep);
			return;
		}
		const int substeps = std::max(m_data->m_solver2->getOptions().substeps, 1);
		for (int k = 0; k < substeps; ++k)
		{
			solveBatchedContacts(k, substeps);
			integrate(timeStep / substeps, 1.f / substeps);
		}
		return;
	}
	if (solver == m_data->m_newton)
	{
		prepareArticulations();
		m_data->m_newton->setArticulations(
			m_data->m_articulations && !m_data->m_articulations->empty() ? m_data->m_articulations : nullptr);
		if (primalCoupledP2P)
		{
			if (m_data->m_constraintsDirty)
			{
				m_data->m_gpuConstraints->copyFromHost(m_data->m_cpuConstraints);
				m_data->m_constraintsDirty = false;
			}
			m_data->m_newton->setPoint2PointJoints(
				m_data->m_gpuConstraints->getDeviceBuffer(), m_data->m_cpuConstraints.size());
		}
		else
		{
			m_data->m_newton->setPoint2PointJoints(nullptr, 0);
		}
	}
	sortContactsForDeterminism(numContacts, contacts);
	b4_GpuStepSolverArgsCUDA args;
	args.numBodies = m_data->m_narrowphase->getNumRigidBodies();
	args.bodies = m_data->m_narrowphase->getBodiesGpu();
	args.inertias = m_data->m_narrowphase->getBodyInertiasGpu();
	args.numContacts = numContacts > 0 ? numContacts : 0;
	args.gNumContacts = contactCountGpu;
	args.contacts = contacts ? contacts : m_data->m_narrowphase->getContactsGpu();
	args.static0Index = m_data->m_narrowphase->getStatic0Index();
	args.localAabbs = m_data->m_narrowphase->getAabbLocalSpaceBufferGpu();
	args.collidableFlags = m_data->m_narrowphase->getCollidableFlagsGpu();
	args.gravity[0] = m_data->m_gravity.x;
	args.gravity[1] = m_data->m_gravity.y;
	args.gravity[2] = m_data->m_gravity.z;
	args.timeStep = timeStep;
	args.angularDamping = m_data->m_angularDamping;
	args.stream = m_data->m_stream;
	args.contactsSortedByBodies = m_data->m_solver2->getSortContactsForDeterminism();
	solver->solveAndIntegrate(args);
}

void b4_GpuRigidBodyPipelineCUDA::setUseCudaGraph(bool useGraph)
{
	if (m_data->m_useCudaGraph != useGraph)
	{
		m_data->m_solveGraph.reset();
		m_data->m_useCudaGraph = useGraph;
	}
}

bool b4_GpuRigidBodyPipelineCUDA::getUseCudaGraph() const
{
	return m_data->m_useCudaGraph;
}

unsigned long long b4_GpuRigidBodyPipelineCUDA::getSoftJointPreparationCount() const
{
	unsigned long long count = 0;
	for (const auto& entry : m_data->m_jointBatches)
		count += entry.value->pgs.getSoftPreparationCount();
	return count;
}

void b4_GpuRigidBodyPipelineCUDA::getCudaGraphStats(unsigned long long& captures,
												   unsigned long long& instantiations,
												   unsigned long long& fallbacks,
												   unsigned long long& replays) const
{
	captures = m_data->m_solveGraph.getNumCaptures() + m_data->m_stepCaptures;
	replays = m_data->m_solveGraph.getNumReplays();
	instantiations = m_data->m_solveGraph.getNumInstantiations() + m_data->m_stepInstantiations;
	fallbacks = m_data->m_solveGraph.getNumFallbacks() + (m_data->m_stepGraphFailed ? 1 : 0);
	for (const auto* graph : {&m_data->m_solver2->jointIterationGraph(), &m_data->m_solver2->substepGraph()})
	{
		captures += graph->getNumCaptures();
		instantiations += graph->getNumInstantiations();
		fallbacks += graph->getNumFallbacks();
		replays += graph->getNumReplays();
	}
}

// ---------------------------------------------------------------------------
// Stage API
//
// The stages stepSimulation() is made of, exposed so collision detection can be
// replaced: run your own broadphase and/or narrowphase, hand the resulting
// device buffers to the later stages, and the solver and integrator do not care
// where the contacts came from.
// ---------------------------------------------------------------------------

void b4_GpuRigidBodyPipelineCUDA::computeAabbs()
{
	m_data->m_queryAabbsStale = false;
	applyCenterOfMassOffsets();
	B4_PROFILE("setupGpuAabbs");
	if (m_data->m_raycaster)
		m_data->m_raycaster->invalidateBvh();
	//	(a step driven by its stages: the buffers freed while its graph regions were captured, as stepSimulation)
	if (!b4_Capturing())
		b4_FreeDeferredCUDA(m_data->m_stream);
	if (m_data->m_trackActiveBodies && m_data->m_activeBodies)
	{
		//	(the listed bodies' AABBs; the others' stay as they are)
		m_data->m_activeBodies->update(
			m_data->m_narrowphase->getNumRigidBodies(),
			reinterpret_cast<const b4_cuRigidBodyData_t*>(m_data->m_narrowphase->getBodiesGpu()),
			reinterpret_cast<const b4_cuCollidable_t*>(m_data->m_narrowphase->getCollidablesGpu()),
			reinterpret_cast<const b4_cuAabb_t*>(m_data->m_narrowphase->getAabbLocalSpaceBufferGpu()),
			*m_data->m_broadphaseSap,
			b4_cuSpeculative{m_data->m_narrowphase->getConvexSpeculativeDistance(),
							  m_data->m_narrowphase->getSphereSpeculativeDistance(), 0,
							  m_data->m_narrowphase->getConvexSpeculativeGpu(),
							  m_data->m_narrowphase->getConvexSpeculativeBodiesGpu()});
		return;
	}
	setupGpuAabbsFull();
}

int b4_GpuRigidBodyPipelineCUDA::computeOverlappingPairs()
{
	B4_PROFILE("calculateOverlappingPairs");
	// The explicit stage API reads pair counts to pageable host memory. Wait
	// for preceding solver work through CUDA's sleeping policy first, rather
	// than busy-spinning inside that copy. Fully device-driven steps stay async.
	if (!m_data->m_pairsAreCapacity)
	{
		unsigned flags = 0;
		B4_CUDA_CHECK(cudaGetDeviceFlags(&flags));
		if ((flags & cudaDeviceScheduleMask) == cudaDeviceScheduleBlockingSync)
			B4_CUDA_CHECK(cudaStreamSynchronize(m_data->m_stream));
	}
	//	Pairs of bodies in different worlds, or of links of one robot, are not collided.
	prepareArticulations();
	//	Robots alone in their pair-filter worlds: the SAP broadphase tests only each robot's possible pairs (its
	//	links' pairs and its links against the other bodies, such as the ground), as MuJoCo Warp's NXN
	//	broadphase does, instead of the sweep and its sort. B4_ROBOT_PAIRS=0 turns it off.
	{
		static const bool robotPairs = !getenv("B4_ROBOT_PAIRS") || atoi(getenv("B4_ROBOT_PAIRS")) != 0;
		auto* sap = (m_data->m_broadphaseSap && m_data->m_broadphaseSap->getBroadphaseKind() == B4_BROADPHASE_SAP)
						? static_cast<b4_GpuSapBroadphaseCUDA*>(m_data->m_broadphaseSap)
						: nullptr;
		if (sap)
		{
			// Refresh borrowed pointers after upload, including when filters have been cleared.
			// The postfilter below still handles robot link exclusions and other broadphases.
			b4_cuda::SapPairFilter filter;
			auto* art = m_data->m_articulations;
			if (art && art->filtersPairs())
			{
				filter.worlds = art->getBodyWorldsGpu();
				filter.masks = art->getBodyFiltersGpu();
				filter.numBodies = m_data->m_narrowphase->getNumRigidBodies();
			}
			sap->setPairFilter(filter);
		}
		else if (m_data->m_broadphaseSap && m_data->m_broadphaseSap->getBroadphaseKind() == B4_BROADPHASE_LBVH)
		{
			b4_cuda::SapPairFilter filter;
			auto* art = m_data->m_articulations;
			if (art && art->filtersPairs())
			{
				filter.worlds = art->getBodyWorldsGpu();
				filter.masks = art->getBodyFiltersGpu();
				filter.numBodies = m_data->m_narrowphase->getNumRigidBodies();
			}
			static_cast<b4_GpuParallelLinearBvhBroadphaseCUDA*>(m_data->m_broadphaseSap)->setPairFilter(filter);
		}
#ifdef B4_CPU
		else if (m_data->m_broadphaseSap && m_data->m_broadphaseSap->getBroadphaseKind() == B4_BROADPHASE_DBVH)
		{
			b4_cuda::SapPairFilter filter;
			auto* art = m_data->m_articulations;
			if (art && art->filtersPairs())
			{
				filter.worlds = art->getBodyWorldsGpu();
				filter.masks = art->getBodyFiltersGpu();
				filter.numBodies = m_data->m_narrowphase->getNumRigidBodies();
			}
			static_cast<b4_DynamicBvhBroadphase*>(m_data->m_broadphaseSap)->setPairFilter(filter);
		}
#endif
		const unsigned version = m_data->m_articulations ? m_data->m_articulations->getVersion() + 1 : 0;
		if (sap && robotPairs && !b4_Capturing() &&
			(version != m_data->m_robotPairsVersion || sap->getProxyVersion() != m_data->m_robotPairsProxyVersion))
		{
			m_data->m_robotPairsVersion = version;
			m_data->m_robotPairsProxyVersion = sap->getProxyVersion();
			b4_Array<b4_cuInt2> pairs;
			if (m_data->m_articulations)
			{
				const b4_AlignedObjectArray<b4_SapAabbCUDA>& aabbs = sap->getAllAabbsCPU();
				b4_Array<int> bodies;
				bodies.reserve(aabbs.size());
				for (int i = 0; i < aabbs.size(); ++i)
					bodies.push_back(aabbs[i].m_minIndices[3]);
				m_data->m_articulations->robotPairCandidates(bodies.span(), pairs);
			}
			sap->setCandidatePairs(pairs.span());
		}
	}
	//	The robot broadphase: which bodies make each robot, and its own link pairs, whenever the robots or the
	//	bodies changed (outside a capture: it uploads them).
	if (m_data->m_broadphaseSap && m_data->m_broadphaseSap->getBroadphaseKind() == B4_BROADPHASE_ROBOT)
	{
		auto* robots = static_cast<b4_GpuRobotBroadphaseCUDA*>(m_data->m_broadphaseSap);
		const unsigned version = m_data->m_articulations ? m_data->m_articulations->getVersion() + 1 : 0;
		if (!b4_Capturing() &&
			(version != robots->aggregatesVersion() || robots->aggregatedProxies() != robots->numProxies()))
		{
			b4_Array<int> bodyRobot;
			b4_Array<b4_cuInt2> selfPairs;
			if (m_data->m_articulations)
				m_data->m_articulations->robotAggregates(robots->numProxies(), bodyRobot, selfPairs);
			robots->setAggregates(bodyRobot.span(), selfPairs.span(), version);
		}
	}
	m_data->m_broadphaseSap->calculateOverlappingPairs(m_data->m_config.m_maxBroadphasePairs);
	const int numPairs = m_data->m_broadphaseSap->getNumOverlap();
	if (numPairs && m_data->m_articulations)
		m_data->m_articulations->filterPairs(
			reinterpret_cast<b4_cuInt4*>(m_data->m_broadphaseSap->getOverlappingPairBuffer()), numPairs,
			m_data->m_broadphaseSap->getNumOverlapGpu(), m_data->m_stream);

	if (numPairs)
	{
		m_data->m_overlappingPairsGPU->resize(numPairs);
		//	mark the cached contact index of each pair as 'unused'
		b4_cuda::clearOverlappingPairsKernel(b4_PipelineBlocks(numPairs), B4_PIPELINE_WG_SIZE,
											m_data->m_broadphaseSap->getOverlappingPairBuffer(), numPairs,
											m_data->m_stream, m_data->m_broadphaseSap->getNumOverlapGpu());
	}
	//	Grow the launch width in coarse steps and never shrink it, so the grids the
	//	narrowphase launches stay byte-identical across steps unless the scene
	//	really has grown. (With the count on the device, numPairs is a capacity that
	//	does so already.)
	if (numPairs > m_data->m_pairsLaunchCapacity)
	{
		const int granularity = 8192;
		m_data->m_pairsLaunchCapacity =
			m_data->m_pairsAreCapacity ? numPairs : ((numPairs * 2) / granularity + 1) * granularity;
	}

	m_data->m_numPairs = numPairs;
	return numPairs;
}

const int* b4_GpuRigidBodyPipelineCUDA::getPairCountGpu() const
{
	return m_data->m_broadphaseSap->getNumOverlapGpu();
}

int b4_GpuRigidBodyPipelineCUDA::computeOverlappingPairsDevice(int capacity)
{
	if (capacity < 0)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Pair capacity must be nonnegative");
		return 0;
	}
	if (!m_data->m_broadphaseSap->setDeviceOnlyPairs(true, capacity))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "This broadphase does not support device-only pair counts");
		return 0;
	}
	struct RestorePairs
	{
		b4_GpuRigidBodyPipelineInternalDataCUDA* d;
		~RestorePairs() { d->m_pairsAreCapacity=false; d->m_broadphaseSap->setDeviceOnlyPairs(false); }
	} restore{m_data};
	m_data->m_pairsAreCapacity = true;
	return computeOverlappingPairs();
}

int b4_GpuRigidBodyPipelineCUDA::computeContacts(b4_Int4* pairs, int numPairs, const int* pairCountGpu)
{
	//	Defaults: the broadphase's own pair buffer and the count it last produced.
	if (numPairs < 0)
		numPairs = m_data->m_numPairs;
	if (!pairs)
		pairs = reinterpret_cast<b4_Int4*>(m_data->m_broadphaseSap->getOverlappingPairBuffer());

	B4_PROFILE("computeContacts");
	const int numBodies = m_data->m_narrowphase->getNumRigidBodies();
	//	When the pairs come from the broadphase we can hand the narrowphase the
	//	device-side count and a fixed launch width. A caller supplying its own pair
	//	buffer (the stage API) gets the old exact-size behaviour.
	const bool ownPairs = (pairs == reinterpret_cast<b4_Int4*>(m_data->m_broadphaseSap->getOverlappingPairBuffer()));
	const int* gNumPairs = pairCountGpu ? pairCountGpu : ownPairs ? m_data->m_broadphaseSap->getNumOverlapGpu() : 0;
	const int pairsLaunchCapacity = pairCountGpu ? numPairs : ownPairs ? m_data->m_pairsLaunchCapacity : 0;

#ifdef B4_CPU
	//	(the CPU backend's narrowphase asks the manifold solver's recycling test first: cpu/b4_CpuRecycle.h)
	m_data->m_narrowphase->setRecycleTest(manifoldModelActive() ? m_data->m_solver2->getRecycleTest()
																: b4_cpu::RecycleTest{nullptr, nullptr, nullptr});
#endif
	m_data->m_narrowphase->computeContacts(
		pairs, numPairs, reinterpret_cast<b4_Aabb*>(m_data->m_broadphaseSap->getAabbBufferWS()), numBodies,
		gNumPairs, pairsLaunchCapacity);
	return m_data->m_narrowphase->getNumContactSlots();
}

void b4_GpuRigidBodyPipelineCUDA::solveJoints(float timeStep, int iterations)
{
	// Routed joints must see the same predicted velocity and coupling sweeps.
	// Their solve is deferred to solveAndIntegrate, just as for world-wide DVI.
	if (!m_data->m_jointAssignments.empty() ||
		((manifoldModelActive() || m_data->m_stepSolver == m_data->m_newton) && !m_data->m_joints.size())) return;
	// DVI assembles joints against predicted velocities and couples them to
	// contacts in solveAndIntegrate; the separate PGS pass must be skipped.
	if (m_data->m_stepSolver == m_data->m_dvi) return;
	const int numJoints = m_data->m_joints.size() ? m_data->m_joints.size() : m_data->m_cpuConstraints.size();
	if (!useBullet2CpuSolver || !numJoints)
		return;

	//	Constraints are created on the host, and the original left it to the caller
	//	to push them across with writeAllInstancesToGpu() afterwards. Forgetting was
	//	not a missing joint but an illegal memory access: the joint count comes from
	//	the host array while the kernels read the device one, so the solver walked
	//	off the end of an empty buffer. Uploading here makes the two agree by
	//	construction, and costs nothing once they already do.
	if (m_data->m_constraintsDirty)
	{
		if (m_data->m_cpuConstraints.size())
			m_data->m_gpuConstraints->copyFromHost(m_data->m_cpuConstraints);
		else
			m_data->m_gpuConstraints->resize(0);
		m_data->m_constraintsDirty = false;
	}

	b4_CudaArray<b4_RigidBodyData> gpuBodies(m_data->m_stream);
	gpuBodies.setFromDeviceBuffer(m_data->m_narrowphase->getBodiesGpu(), m_data->m_narrowphase->getNumRigidBodies());
	b4_CudaArray<b4_InertiaData> gpuInertias(m_data->m_stream);
	gpuInertias.setFromDeviceBuffer(m_data->m_narrowphase->getBodyInertiasGpu(),
									m_data->m_narrowphase->getNumRigidBodies());

	const bool useGpu = m_data->m_joints.size() == 0;
	if (useGpu)
	{
		m_data->m_gpuSolver->solveJoints(m_data->m_narrowphase->getNumRigidBodies(), &gpuBodies, &gpuInertias,
										 numJoints, m_data->m_gpuConstraints, timeStep, iterations);
	}
	else
	{
		b4_AlignedObjectArray<b4_RigidBodyData> hostBodies;
		gpuBodies.copyToHost(hostBodies);
		b4_AlignedObjectArray<b4_InertiaData> hostInertias;
		gpuInertias.copyToHost(hostInertias);

		b4_TypedConstraint** joints = numJoints ? &m_data->m_joints[0] : 0;
		m_data->m_solver->solveContacts(m_data->m_narrowphase->getNumRigidBodies(), &hostBodies[0], &hostInertias[0], 0,
										0, numJoints, joints);
		gpuBodies.copyFromHost(hostBodies);
	}
}

void b4_GpuRigidBodyPipelineCUDA::batchContacts(int numContacts, b4_Contact4* contacts)
{
	validateSolverGroups();
	if (numContacts <= 0)
		return;

	//	When the contacts are the narrowphase's own we can hand the solver the
	//	device-side count, which lets it size every contact-indexed launch from the
	//	reserved capacity and keep those grids fixed across steps. A caller passing
	//	its own contact buffer (the stage API) gets the old exact-size behaviour.
	const int* gNumContacts = m_data->m_externalContactCountGpu;
	if (!contacts)
	{
		contacts = m_data->m_narrowphase->getContactsGpu();
		gNumContacts = m_data->m_narrowphase->getNumContactsGpuPtr();
	}

	m_data->m_solver2->prepareContacts(m_data->m_narrowphase->getNumRigidBodies(),
									   m_data->m_narrowphase->getBodiesGpu(),
									   m_data->m_narrowphase->getBodyInertiasGpu(), numContacts, contacts,
									   m_data->m_config, m_data->m_narrowphase->getStatic0Index(), gNumContacts,
									   m_data->m_narrowphase->getCollidableFlagsGpu());
	m_data->m_contactsPrepared = true;
	//	(the solver's: with manifold reduction, the reduced contacts' count)
	m_data->m_preparedNumContactsGpu = m_data->m_solver2->getPreparedNumContactsGpu();
}

void b4_GpuRigidBodyPipelineCUDA::solveBatchedContacts(int substep, int substeps)
{
	if (!m_data->m_contactsPrepared)
		return;
	m_data->m_solver2->solvePreparedContacts(substep);
	if (substep >= substeps - 1)
		m_data->m_contactsPrepared = false;
}

void b4_GpuRigidBodyPipelineCUDA::solveContacts(int numContacts, b4_Contact4* contacts)
{
	sortContactsForDeterminism(numContacts, contacts);
	batchContacts(numContacts, contacts);
	solveBatchedContacts();
}

void b4_GpuRigidBodyPipelineCUDA::sortContactsForDeterminism(int numContacts, b4_Contact4* contacts)
{
	if (numContacts <= 0)
		return;
	//	the narrowphase's contacts with their count on the device, as batchContacts
	const int* gNumContacts = m_data->m_externalContactCountGpu;
	if (!contacts)
	{
		contacts = m_data->m_narrowphase->getContactsGpu();
		gNumContacts = m_data->m_narrowphase->getNumContactsGpuPtr();
	}

	m_data->m_solver2->setContactsHaveChildIndices(m_data->m_narrowphase->getNumChildShapes() > 0);
	m_data->m_solver2->sortContactsForDeterminism(m_data->m_narrowphase->getNumRigidBodies(),
												  m_data->m_narrowphase->getBodiesGpu(),
												  m_data->m_narrowphase->getBodyInertiasGpu(), numContacts, contacts,
												  gNumContacts);
}

bool b4_GpuRigidBodyPipelineCUDA::manifoldModelActive() const
{
	return !m_data->m_stepSolver && m_data->m_solver2->getManifoldModel();
}

void b4_GpuRigidBodyPipelineCUDA::solveManifoldStep(int numContacts, float timeStep)
{
	prepareArticulations();
	b4_GpuStepSolverArgsCUDA args;
	args.numBodies = m_data->m_narrowphase->getNumRigidBodies();
	args.bodies = m_data->m_narrowphase->getBodiesGpu();
	args.inertias = m_data->m_narrowphase->getBodyInertiasGpu();
	args.numContacts = m_data->m_contactsPrepared && numContacts > 0 ? numContacts : 0;
	args.gNumContacts = args.numContacts ? m_data->m_preparedNumContactsGpu : nullptr;
	args.contacts = m_data->m_narrowphase->getContactsGpu();
	args.static0Index = m_data->m_narrowphase->getStatic0Index();
	args.localAabbs = m_data->m_narrowphase->getAabbLocalSpaceBufferGpu();
	args.collidableFlags = m_data->m_narrowphase->getCollidableFlagsGpu();
	args.gravity[0] = m_data->m_gravity.x;
	args.gravity[1] = m_data->m_gravity.y;
	args.gravity[2] = m_data->m_gravity.z;
	args.timeStep = timeStep;
	args.angularDamping = m_data->m_angularDamping;
	args.stream = m_data->m_stream;
	args.contactsSortedByBodies = m_data->m_solver2->getSortContactsForDeterminism();
	if (m_data->m_trackActiveBodies && m_data->m_activeBodies && m_data->m_activeBodies->ready())
	{
		//	(the solver's passes over bodies only over those that can move)
		args.bodyList = m_data->m_activeBodies->listedBodies();
		args.gNumListed = m_data->m_activeBodies->numListedGpu();
		args.prepareAll = m_data->m_activeBodies->builtThisStep();
	}
	m_data->m_solver2->stepManifold(args);
	m_data->m_contactsPrepared = false;
}

void b4_GpuRigidBodyPipelineCUDA::integrate(float timeStep, float damping)
{
	B4_PROFILE("integrate");
	//integrate
	int numBodies = m_data->m_narrowphase->getNumRigidBodies();
	if (!numBodies)
		return;

	const float angularDamp = damping == 1.f ? m_data->m_angularDamping : b4_Pow(m_data->m_angularDamping, damping);

	b4_cuFloat4 gravity = b4_cuMakeFloat4(m_data->m_gravity.x, m_data->m_gravity.y, m_data->m_gravity.z, 0.f);

	b4_cuda::integrateTransformsKernel(
		b4_PipelineBlocks(numBodies), B4_PIPELINE_WG_SIZE,
		reinterpret_cast<b4_cuRigidBodyData_t*>(m_data->m_narrowphase->getBodiesGpu()), numBodies, timeStep, angularDamp,
		gravity, m_data->m_stream);
	m_data->m_solver2->postIntegrate(m_data->m_narrowphase->getBodiesGpu(), numBodies);
}

void b4_GpuRigidBodyPipelineCUDA::setupGpuAabbsFull()
{
	int numBodies = m_data->m_narrowphase->getNumRigidBodies();
	if (!numBodies)
		return;

	b4_cuda::initializeGpuAabbsFull(
		b4_PipelineBlocks(numBodies), B4_PIPELINE_WG_SIZE, numBodies,
		reinterpret_cast<b4_cuRigidBodyData_t*>(m_data->m_narrowphase->getBodiesGpu()),
		reinterpret_cast<b4_cuCollidable_t*>(m_data->m_narrowphase->getCollidablesGpu()),
		reinterpret_cast<b4_cuAabb_t*>(m_data->m_narrowphase->getAabbLocalSpaceBufferGpu()),
		reinterpret_cast<b4_cuAabb_t*>(m_data->m_broadphaseSap->getAabbBufferWS()), m_data->m_stream,
		b4_cuSpeculative{m_data->m_narrowphase->getConvexSpeculativeDistance(),
						  m_data->m_narrowphase->getSphereSpeculativeDistance(), 0,
						  m_data->m_narrowphase->getConvexSpeculativeGpu(),
							  m_data->m_narrowphase->getConvexSpeculativeBodiesGpu()});
}

b4_RigidBodyData* b4_GpuRigidBodyPipelineCUDA::getBodiesGpu()
{
	return m_data->m_narrowphase->getBodiesGpu();
}

namespace
{
//	Upload one body's host copy (stream-ordered, so after anything queued before and before the next step)
void writeOneBodyToGpu(b4_GpuRigidBodyPipelineInternalDataCUDA& d, int bodyIndex)
{
	b4_AlignedObjectArray<b4_RigidBodyData>& cpu = *d.m_narrowphase->getInternalData()->m_bodyBufferCPU;
	//	(pageable host memory: the async copy stages the data before returning, so the host copy may change right after)
	B4_CUDA_CHECK(cudaMemcpyAsync(d.m_narrowphase->getBodiesGpu() + bodyIndex, &cpu[bodyIndex], sizeof(b4_RigidBodyData),
								  cudaMemcpyHostToDevice, d.m_stream));
}
//	Upload one body's inertia element
void writeOneInertiaToGpu(b4_GpuRigidBodyPipelineInternalDataCUDA& d, int bodyIndex)
{
	b4_AlignedObjectArray<b4_InertiaData>& inertias = *d.m_narrowphase->getInternalData()->m_inertiaBufferCPU;
	b4_CudaArray<b4_InertiaData>* gpu = d.m_narrowphase->getInternalData()->m_inertiaBufferGPU;
	if (gpu && bodyIndex < (int)gpu->size() && bodyIndex < inertias.size())
		B4_CUDA_CHECK(cudaMemcpyAsync(gpu->getDeviceBuffer() + bodyIndex, &inertias[bodyIndex], sizeof(b4_InertiaData),
									  cudaMemcpyHostToDevice, d.m_stream));
}

//	readbackAllBodiesToCpu copies the bodies only: before a full writeAllBodiesToGpu (which also uploads every
//	inertia) bring the host inertias up to date too, or the device's current world inertias get overwritten
void readbackInertiasToCpu(b4_GpuRigidBodyPipelineInternalDataCUDA& d)
{
	b4_AlignedObjectArray<b4_InertiaData>& inertias = *d.m_narrowphase->getInternalData()->m_inertiaBufferCPU;
	b4_CudaArray<b4_InertiaData>* gpu = d.m_narrowphase->getInternalData()->m_inertiaBufferGPU;
	const int n = gpu ? (int)gpu->size() : 0;
	if (n > 0 && n <= inertias.size())
		gpu->copyToHostPointer(&inertias[0], n);
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::setBodyVelocity(int bodyIndex, const float* linVel, const float* angVel)
{
	auto& d = *m_data;
	if (bodyIndex < 0 || bodyIndex >= d.m_narrowphase->getNumRigidBodies())
		return;
	b4_RigidBodyData& b = d.m_narrowphase->getInternalData()->m_bodyBufferCPU->at(bodyIndex);
	if (linVel)
		b.m_linVel = b4_MakeFloat4(linVel[0], linVel[1], linVel[2], 0.f);
	if (angVel)
		b.m_angVel = b4_MakeFloat4(angVel[0], angVel[1], angVel[2], 0.f);
	writeOneBodyToGpu(d, bodyIndex);
}

void b4_GpuRigidBodyPipelineCUDA::setBodyPose(int bodyIndex, const float* position, const float* orientation)
{
	auto& d = *m_data;
	if (bodyIndex < 0 || bodyIndex >= d.m_narrowphase->getNumRigidBodies())
		return;
	b4_RigidBodyData& b = d.m_narrowphase->getInternalData()->m_bodyBufferCPU->at(bodyIndex);
	//	body frame -> center of mass (the body origin stays put when only the orientation is given)
	const b4_Vector3 c = bodyLocalCenter(d, bodyIndex);
	const b4_Vector3 origin = position ? b4_MakeVector3(position[0], position[1], position[2])
									   : b4_MakeVector3(b.m_pos.x, b.m_pos.y, b.m_pos.z) - b4_QuatRotate(b.m_quat, c);
	if (orientation)
		b.m_quat = b4_Quaternion(orientation[0], orientation[1], orientation[2], orientation[3]);
	if (position || orientation)
	{
		const b4_Vector3 com = origin + b4_QuatRotate(b.m_quat, c);
		b.m_pos = b4_MakeFloat4(com.x, com.y, com.z, 0.f);
	}
	writeOneBodyToGpu(d, bodyIndex);
	if (orientation)
	{
		b4_AlignedObjectArray<b4_InertiaData>& inertias = *d.m_narrowphase->getInternalData()->m_inertiaBufferCPU;
		if (bodyIndex < inertias.size())
		{
			const b4_Matrix3x3 rot(b.m_quat);
			inertias[bodyIndex].m_invInertiaWorld = rot * inertias[bodyIndex].m_initInvInertia * rot.transpose();
			writeOneInertiaToGpu(d, bodyIndex);
		}
	}
	if (d.m_raycaster)
		d.m_raycaster->invalidateBvh();
}

bool b4_GpuRigidBodyPipelineCUDA::setBodyMassProperties(int bodyIndex, float mass, const float* inertia,
														  const float* center)
{
	auto& d = *m_data;
	if (bodyIndex < 0 || bodyIndex >= d.m_narrowphase->getNumRigidBodies() || !(mass > 0.f) || !inertia)
		return false;
	b4_Matrix3x3 I(inertia[0], inertia[1], inertia[2], inertia[3], inertia[4], inertia[5], inertia[6], inertia[7],
				   inertia[8]);
	if (!(I.determinant() > 0.f))
		return false;
	b4_GpuNarrowPhaseCUDA* np = d.m_narrowphase;
	b4_AlignedObjectArray<b4_InertiaData>& inertias = *np->getInternalData()->m_inertiaBufferCPU;
	if (bodyIndex >= inertias.size())
		return false;
	b4_RigidBodyData& body = np->getInternalData()->m_bodyBufferCPU->at(bodyIndex);
	b4_InertiaData& inertiaData = inertias[bodyIndex];
	//	Uploaded bodies are the device's (stepped since): they come back first, all of them when a new collidable
	//	(a center of mass moved) may need the full upload. Ones registered but not uploaded yet (mass properties from
	//	a file, set while loading) are the host's, and go up with the others.
	const bool bodyOnDevice = bodyIndex < np->getNumBodiesGpu();
	const bool inertiaOnDevice = bodyIndex < np->getNumBodyInertiasGpu();
	const bool moveCenter = center && comOffsetsOn(d);
	if (bodyOnDevice && moveCenter)
	{
		np->readbackAllBodiesToCpu();
		readbackInertiasToCpu(d);
	}
	else
	{
		if (bodyOnDevice || inertiaOnDevice)
			B4_CUDA_CHECK(cudaStreamSynchronize(d.m_stream));
		if (bodyOnDevice)
			B4_CUDA_CHECK(cudaMemcpy(&body, np->getBodiesGpu() + bodyIndex, sizeof(b4_RigidBodyData),
									 cudaMemcpyDeviceToHost));
		if (inertiaOnDevice)
			B4_CUDA_CHECK(cudaMemcpy(&inertiaData, np->getBodyInertiasGpu() + bodyIndex, sizeof(b4_InertiaData),
									 cudaMemcpyDeviceToHost));
	}
	if (!(body.m_invMass > 0.f))
		return false;  //	static or kinematic: setBodyMotionType(B4_BODY_DYNAMIC) first
	const int collidablesBefore = np->getInternalData()->m_collidablesCPU.size();
	if (moveCenter)
		moveBodyCenter(bodyIndex, body, center);
	else if (center)
	{
		//	offsets off: the body origin is its center of mass, so the inertia is taken about it (parallel axis)
		b4_MassProperties m;
		m.mass = mass;
		for (int k = 0; k < 3; k++)
			m.center[k] = center[k];
		for (int k = 0; k < 9; k++)
			m.inertia[k] = inertia[k];
		const float origin[3] = {0.f, 0.f, 0.f};
		float shifted[9];
		b4_InertiaAboutPoint(m, origin, shifted);
		I.setValue(shifted[0], shifted[1], shifted[2], shifted[3], shifted[4], shifted[5], shifted[6], shifted[7],
				   shifted[8]);
	}
	body.m_invMass = 1.f / mass;
	inertiaData.m_initInvInertia = I.inverse();
	const b4_Matrix3x3 rotation(body.m_quat);
	inertiaData.m_invInertiaWorld = rotation * inertiaData.m_initInvInertia * rotation.transpose();
	if (bodyOnDevice && moveCenter && np->getInternalData()->m_collidablesCPU.size() != collidablesBefore)
		np->writeAllBodiesToGpu();  //	(the new collidable's data too; the host copy was just read back)
	else
	{
		if (bodyOnDevice)
			writeOneBodyToGpu(d, bodyIndex);
		if (inertiaOnDevice)
			writeOneInertiaToGpu(d, bodyIndex);
	}
	if (moveCenter)
	{
		if (d.m_activeBodies)
			d.m_activeBodies->invalidate();
		if (d.m_raycaster)
			d.m_raycaster->invalidateBvh();
	}
	return true;
}

int b4_GpuRigidBodyPipelineCUDA::recenteredCollidable(int base, const float center[3])
{
	auto& d = *m_data;
	if (center[0] == 0.f && center[1] == 0.f && center[2] == 0.f)
		return base;
	for (int i = 0; i < d.m_recenteredCollidables.size(); i++)
	{
		const auto& r = d.m_recenteredCollidables[i];
		if (r.base == base && r.center[0] == center[0] && r.center[1] == center[1] && r.center[2] == center[2])
			return r.collidable;
	}
	b4_GpuNarrowPhaseCUDA* np = d.m_narrowphase;
	b4_GpuNarrowPhaseInternalDataCUDA* data = np->getInternalData();
	if (base < 0 || base >= data->m_collidablesCPU.size())
		return base;
	const b4_Collidable col = np->getCollidableCpu(base);
	const b4_Vector3 c = b4_MakeVector3(center[0], center[1], center[2]);
	int out = -1;
	switch (col.m_shapeType)
	{
		case SHAPE_CONVEX_HULL:
		{
			const b4_ConvexPolyhedronData hull = data->m_convexPolyhedra[col.m_shapeIndex];
			b4_Array<float> vertices;
			vertices.resize((size_t)hull.m_numVertices * 4);
			for (int i = 0; i < hull.m_numVertices; i++)
			{
				const b4_Vector3 v = data->m_convexVertices[hull.m_vertexOffset + i] - c;
				vertices[4 * i + 0] = v.x;
				vertices[4 * i + 1] = v.y;
				vertices[4 * i + 2] = v.z;
				vertices[4 * i + 3] = 0.f;
			}
			const float unit[4] = {1.f, 1.f, 1.f, 1.f};
			out = np->registerConvexHullShape(vertices.data(), 4 * sizeof(float), hull.m_numVertices, unit);
			break;
		}
		case SHAPE_COMPOUND_OF_CONVEX_HULLS:
		{
			b4_AlignedObjectArray<b4_GpuChildShape> children;
			for (int i = 0; i < col.m_numChildShapes; i++)
			{
				b4_GpuChildShape child = data->m_cpuChildShapes[col.m_shapeIndex + i];
				child.m_childPosition = b4_MakeVector3(child.m_childPosition.x - c.x, child.m_childPosition.y - c.y,
													   child.m_childPosition.z - c.z);
				children.push_back(child);
			}
			out = np->registerCompoundShape(&children);
			break;
		}
		case SHAPE_SPHERE:
		case SHAPE_CAPSULE:
		{
			//	a one-child compound holding the shape off its origin
			b4_AlignedObjectArray<b4_GpuChildShape> children;
			b4_GpuChildShape child;
			memset(&child, 0, sizeof(child));
			child.m_childPosition = b4_MakeVector3(-c.x, -c.y, -c.z);
			child.m_childOrientation.setValue(0.f, 0.f, 0.f, 1.f);
			child.m_shapeIndex = base;
			child.m_radius = col.m_radius;
			if (col.m_shapeType == SHAPE_SPHERE)
				child.m_shapeType = SHAPE_SPHERE;
			else
			{
				child.m_shapeType = SHAPE_CAPSULE;
				child.m_height = col.m_height;
			}
			children.push_back(child);
			out = np->registerCompoundShape(&children);
			break;
		}
		default:
			return base;  //	meshes, height fields, planes: static in practice, never re-centered
	}
	if (out < 0)
		return base;
	np->setCollidableFlags(out, np->getCollidableFlags(base));
	b4_GpuRigidBodyPipelineInternalDataCUDA::RecenteredCollidable entry;
	entry.base = base;
	for (int k = 0; k < 3; k++)
		entry.center[k] = center[k];
	entry.collidable = out;
	d.m_recenteredCollidables.push_back(entry);
	return out;
}

void b4_GpuRigidBodyPipelineCUDA::moveBodyCenter(int bodyIndex, b4_RigidBodyData& body, const float newCenter[3])
{
	auto& d = *m_data;
	while (d.m_bodyLocalCenter.size() <= bodyIndex)
	{
		d.m_bodyLocalCenter.push_back(b4_MakeVector3(0.f, 0.f, 0.f));
		d.m_bodyBaseCollidable.push_back(-1);
	}
	const b4_Vector3 oldC = d.m_bodyLocalCenter[bodyIndex];
	const b4_Vector3 newC = b4_MakeVector3(newCenter[0], newCenter[1], newCenter[2]);
	const b4_Vector3 delta = newC - oldC;
	if (delta.x == 0.f && delta.y == 0.f && delta.z == 0.f)
		return;
	if (d.m_bodyBaseCollidable[bodyIndex] < 0)
		d.m_bodyBaseCollidable[bodyIndex] = body.m_collidableIdx;  //	(registered centered: its own is the base)
	//	the body frame stays: the center of mass moves within it, and its velocity is the new point's
	const b4_Vector3 shift = b4_QuatRotate(body.m_quat, delta);
	body.m_pos = b4_MakeFloat4(body.m_pos.x + shift.x, body.m_pos.y + shift.y, body.m_pos.z + shift.z, body.m_pos.w);
	const b4_Vector3 w = b4_MakeVector3(body.m_angVel.x, body.m_angVel.y, body.m_angVel.z);
	const b4_Vector3 dv = w.cross(shift);
	body.m_linVel = b4_MakeFloat4(body.m_linVel.x + dv.x, body.m_linVel.y + dv.y, body.m_linVel.z + dv.z, body.m_linVel.w);
	body.m_collidableIdx = recenteredCollidable(d.m_bodyBaseCollidable[bodyIndex], newCenter);
	d.m_bodyLocalCenter[bodyIndex] = newC;
	//	joint pivots are relative to the center of mass
	for (int i = 0; i < d.m_cpuConstraints.size(); i++)
	{
		b4_GpuGenericConstraint& c = d.m_cpuConstraints[i];
		if (c.m_rbA == bodyIndex)
			c.m_pivotInA = c.m_pivotInA - delta;
		if (c.m_rbB == bodyIndex)
			c.m_pivotInB = c.m_pivotInB - delta;
		if (c.m_rbA == bodyIndex || c.m_rbB == bodyIndex)
			d.m_constraintsDirty = true;
	}
}

namespace
{
//	Whether the narrowphase has room for a re-centered copy of a collidable (it reports errors when it has none).
bool roomForRecenteredCopy(b4_GpuNarrowPhaseInternalDataCUDA* data, const b4_Collidable& col)
{
	const b4_Config& cfg = data->m_config;
	if (data->m_collidablesCPU.size() + 1 > cfg.m_maxConvexShapes)
		return false;
	switch (col.m_shapeType)
	{
		case SHAPE_CONVEX_HULL:
		{
			const b4_ConvexPolyhedronData& hull = data->m_convexPolyhedra[col.m_shapeIndex];
			int indices = 0;
			for (int f = 0; f < hull.m_numFaces; f++)
				indices += data->m_convexFaces[hull.m_faceOffset + f].m_numIndices;
			return data->m_convexFaces.size() + hull.m_numFaces <= cfg.m_maxConvexShapes * cfg.m_maxFacesPerShape &&
				   data->m_convexVertices.size() + hull.m_numVertices <= cfg.m_maxConvexVertices &&
				   data->m_convexIndices.size() + indices <= cfg.m_maxConvexIndices &&
				   data->m_uniqueEdges.size() + hull.m_numUniqueEdges <= cfg.m_maxConvexUniqueEdges;
		}
		case SHAPE_COMPOUND_OF_CONVEX_HULLS:
			return data->m_cpuChildShapes.size() + col.m_numChildShapes < cfg.m_maxCompoundChildShapes;
		case SHAPE_SPHERE:
		case SHAPE_CAPSULE:
			return data->m_cpuChildShapes.size() + 1 < cfg.m_maxCompoundChildShapes;
	}
	return false;
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::applyCenterOfMassOffsets()
{
	auto& d = *m_data;
	if (d.m_pendingCenterBodies.size() == 0)
		return;
	b4_GpuNarrowPhaseCUDA* np = d.m_narrowphase;
	b4_GpuNarrowPhaseInternalDataCUDA* data = np->getInternalData();
	//	robot links stay centered (the articulations write their link poses to the body buffers)
	b4_HashMap<int, unsigned char> robotLinks;
	if (d.m_articulations)
	{
		const b4_Array<b4_cuda::articulation::Proxy>& proxies = d.m_articulations->getProxies();
		for (size_t i = 0; i < proxies.size(); i++)
			robotLinks.insert(proxies[i].body, 1);
	}
	const bool onDevice = np->getNumBodiesGpu() > 0;
	if (onDevice)
	{
		np->readbackAllBodiesToCpu();
		readbackInertiasToCpu(d);
	}
	b4_AlignedObjectArray<b4_RigidBodyData>& bodies = *data->m_bodyBufferCPU;
	b4_AlignedObjectArray<b4_InertiaData>& inertias = *data->m_inertiaBufferCPU;
	bool changed = false;
	for (int i = 0; i < d.m_pendingCenterBodies.size(); i++)
	{
		const int bodyIndex = d.m_pendingCenterBodies[i];
		if (bodyIndex < 0 || bodyIndex >= np->getNumRigidBodies() || robotLinks.find(bodyIndex))
			continue;
		b4_RigidBodyData& body = bodies[bodyIndex];
		if (!(body.m_invMass > 0.f) || bodyLocalCenter(d, bodyIndex).length2() > 0.f)
			continue;  //	no longer dynamic, or given a center since (setBodyMassProperties)
		const b4_Collidable col = np->getCollidableCpu(body.m_collidableIdx);
		if (!roomForRecenteredCopy(data, col))
		{
			if (!d.m_warnedNoRoomForCenter)
				b4_Warning("center of mass offsets: no room in the narrowphase's capacities (b4_Config) for re-centered "
						   "collidables; such bodies keep their origin as center of mass\n");
			d.m_warnedNoRoomForCenter = true;
			continue;
		}
		const b4_Vector3 c = d.m_pendingCenters[i];
		const float center[3] = {c.x, c.y, c.z};
		moveBodyCenter(bodyIndex, body, center);
		//	the inertia about the center of mass now (it was taken about the origin)
		b4_MassProperties m;
		if (bodyIndex < inertias.size() && computeCollidableMassProperties(body.m_collidableIdx, 1.f, m) && m.mass > 0.f)
		{
			b4_ScaleMass(m, 1.f / body.m_invMass);
			const b4_Matrix3x3 I(m.inertia[0], m.inertia[1], m.inertia[2], m.inertia[3], m.inertia[4], m.inertia[5],
								 m.inertia[6], m.inertia[7], m.inertia[8]);
			if (I.determinant() > 0.f)
			{
				inertias[bodyIndex].m_initInvInertia = I.inverse();
				const b4_Matrix3x3 rotation(body.m_quat);
				inertias[bodyIndex].m_invInertiaWorld = rotation * inertias[bodyIndex].m_initInvInertia * rotation.transpose();
			}
		}
		changed = true;
	}
	d.m_pendingCenterBodies.clear();
	d.m_pendingCenters.clear();
	if (!changed)
		return;
	if (onDevice)
		np->writeAllBodiesToGpu();  //	(the bodies, their inertias and the new collidables; the host was just read back)
	if (d.m_activeBodies)
		d.m_activeBodies->invalidate();
	if (d.m_raycaster)
		d.m_raycaster->invalidateBvh();
}

void b4_GpuRigidBodyPipelineCUDA::keepRobotLinksCentered()
{
	auto& d = *m_data;
	if (!d.m_articulations)
		return;
	const b4_Array<b4_cuda::articulation::Proxy>& proxies = d.m_articulations->getProxies();
	for (int i = d.m_comProxiesChecked; i < (int)proxies.size(); i++)
	{
		const int bodyIndex = proxies[(size_t)i].body;
		const b4_Vector3 c = bodyLocalCenter(d, bodyIndex);
		if (c.x == 0.f && c.y == 0.f && c.z == 0.f)
			continue;
		b4_RigidBodyData& body = d.m_narrowphase->getInternalData()->m_bodyBufferCPU->at(bodyIndex);
		fetchBody(d, bodyIndex, body);
		const float zero[3] = {0.f, 0.f, 0.f};
		moveBodyCenter(bodyIndex, body, zero);
		if (bodyIndex < d.m_narrowphase->getNumBodiesGpu())
			writeOneBodyToGpu(d, bodyIndex);
	}
	d.m_comProxiesChecked = (int)proxies.size();
}

void b4_GpuRigidBodyPipelineCUDA::setCenterOfMassOffsets(bool enabled) { m_data->m_comOffsets = enabled; }

bool b4_GpuRigidBodyPipelineCUDA::getCenterOfMassOffsets() const { return comOffsetsOn(*m_data); }

void b4_GpuRigidBodyPipelineCUDA::getBodyLocalCenter(int bodyIndex, float center[3]) const
{
	const b4_Vector3 c = bodyLocalCenter(*m_data, bodyIndex);
	center[0] = c.x;
	center[1] = c.y;
	center[2] = c.z;
}

void b4_GpuRigidBodyPipelineCUDA::getBodyPoseFromState(int bodyIndex, const b4_RigidBodyData& state, float position[3],
														  float orientation[4]) const
{
	const b4_Vector3 origin =
		b4_MakeVector3(state.m_pos.x, state.m_pos.y, state.m_pos.z) - b4_QuatRotate(state.m_quat, bodyLocalCenter(*m_data, bodyIndex));
	position[0] = origin.x;
	position[1] = origin.y;
	position[2] = origin.z;
	orientation[0] = state.m_quat.x;
	orientation[1] = state.m_quat.y;
	orientation[2] = state.m_quat.z;
	orientation[3] = state.m_quat.w;
}

void b4_GpuRigidBodyPipelineCUDA::getBodyPose(int bodyIndex, float position[3], float orientation[4]) const
{
	if (bodyIndex < 0 || bodyIndex >= m_data->m_narrowphase->getNumRigidBodies())
		return;
	b4_RigidBodyData state;
	fetchBody(*m_data, bodyIndex, state);
	getBodyPoseFromState(bodyIndex, state, position, orientation);
}

void b4_GpuRigidBodyPipelineCUDA::getBodyWorldCenterOfMass(int bodyIndex, float center[3]) const
{
	if (bodyIndex < 0 || bodyIndex >= m_data->m_narrowphase->getNumRigidBodies())
		return;
	b4_RigidBodyData state;
	fetchBody(*m_data, bodyIndex, state);
	center[0] = state.m_pos.x;
	center[1] = state.m_pos.y;
	center[2] = state.m_pos.z;
}

b4_InertiaData* b4_GpuRigidBodyPipelineCUDA::getBodyInertiasGpu()
{
	return m_data->m_narrowphase->getBodyInertiasGpu();
}

b4_Contact4* b4_GpuRigidBodyPipelineCUDA::getContactsGpu()
{
	return m_data->m_narrowphase->getContactsGpu();
}

int b4_GpuRigidBodyPipelineCUDA::getNumContactsGpu() const
{
	//	(read back if the step kept the count on the device)
	return m_data->m_narrowphase->getNumContactsGpu();
}

b4_Int4* b4_GpuRigidBodyPipelineCUDA::getOverlappingPairsGpu()
{
	return reinterpret_cast<b4_Int4*>(m_data->m_broadphaseSap->getOverlappingPairBuffer());
}

void b4_GpuRigidBodyPipelineCUDA::getDroppedCounts(long long* pairs, long long* compoundPairs, long long* concavePairs, long long* contacts)
{
	*pairs = m_data->m_broadphaseSap->getDroppedPairs();
	m_data->m_narrowphase->getDropped(compoundPairs, concavePairs, contacts);
}

int b4_GpuRigidBodyPipelineCUDA::getNumOverlappingPairs() const
{
	//	(read back if the step kept the count on the device)
	return m_data->m_broadphaseSap->readNumOverlap();
}

b4_Aabb* b4_GpuRigidBodyPipelineCUDA::getWorldSpaceAabbsGpu()
{
	return reinterpret_cast<b4_Aabb*>(m_data->m_broadphaseSap->getAabbBufferWS());
}

b4_GpuNarrowPhaseCUDA* b4_GpuRigidBodyPipelineCUDA::getNarrowphase() { return m_data->m_narrowphase; }
cudaStream_t b4_GpuRigidBodyPipelineCUDA::getStream() const { return m_data->m_stream; }
bool b4_GpuRigidBodyPipelineCUDA::stagesCapturable() const
{
	return B4_HAS_CUDA_GRAPHS && m_data->m_stream && manifoldModelActive() && !m_data->m_joints.size() &&
		   !m_data->m_cpuConstraints.size() && m_data->m_jointAssignments.empty() &&
		   (!m_data->m_articulations || m_data->m_articulations->capturable());
}

int b4_GpuRigidBodyPipelineCUDA::getStatic0Index() const
{
	return m_data->m_narrowphase->getStatic0Index();
}

b4_RigidBodyData* b4_GpuRigidBodyPipelineCUDA::getBodyBuffer()
{
	return m_data->m_narrowphase->getBodiesGpu();
}

int b4_GpuRigidBodyPipelineCUDA::getNumBodies() const
{
	return m_data->m_narrowphase->getNumRigidBodies();
}

void b4_GpuRigidBodyPipelineCUDA::setSortContactsForDeterminism(bool sort)
{
	m_data->m_solver2->setSortContactsForDeterminism(sort);
}

void b4_GpuRigidBodyPipelineCUDA::setBatchingMode(b4_BatchingModeCUDA mode)
{
	m_data->m_jointBatchingMode = mode;
	for (auto& batch : m_data->m_jointBatches) batch.value->pgs.setBatchingMode(mode);
	m_data->m_solver2->setBatchingMode(mode);
	m_data->m_gpuSolver->setBatchingMode(mode);
}

namespace
{
//	Solver groups against the pair filter (b4_GpuArticulationsCUDA's worlds, contype and conaffinity, and robots): two
//	dynamic bodies that the filter lets touch must be in one group, or a manifold of theirs would cross groups - which
//	the device only finds by asserting, mid-step. The link bodies of one robot are one articulation, solved together,
//	and so need one group too. Without worlds every pair may touch, and the groups are then only the caller's promise
//	that bodies of different groups stay apart (set_solver_groups' first use, such as clocks side by side): the
//	device checks that one. O(bodies), with a pair check per world of the few filter classes present.
bool checkSolverGroupsAgainstPairFilter(const b4_Array<int>& groups, const b4_RigidBodyData* bodies,
										const b4_GpuArticulationsCUDA* articulations)
{
	if (!articulations)
		return true;
	const int n = (int)groups.size();
	const auto dynamic = [&](int b) { return b >= 0 && b < n && bodies[b].m_invMass != 0.f; };
	const auto pairError = [&](int a, int b, const char* why) -> bool {
		b4_ReportErrorf(B4_ERR_INVALID_ARG, "bodies %d and %d %s but are in solver groups %d and %d", a, b, why,
						groups[(size_t)a], groups[(size_t)b]);
		return false;
	};
	{
		//	one group per robot: a link body of each robot's
		b4_HashMap<int, int> firstLink;
		for (const auto& p : articulations->getProxies())
		{
			if (!dynamic(p.body))
				continue;
			const int* firstBody = firstLink.insertIfAbsent(p.instance, p.body);
			if (groups[(size_t)*firstBody] != groups[(size_t)p.body])
				return pairError(*firstBody, p.body, "are links of one robot");
		}
	}
	const b4_Array<int>& worlds = articulations->getBodyWorldsHost();
	bool haveWorlds = false;
	for (int w : worlds)
		haveWorlds = haveWorlds || w >= 0;
	if (!haveWorlds)
		return true;
	//	the filter classes, (contype, conaffinity), of the dynamic bodies ((-1, -1) without a filter: all bits)
	const b4_Array<b4_cuInt2>& filters = articulations->getBodyFiltersHost();
	b4_Array<b4_cuInt2> classes;
	b4_Array<int> classOf((size_t)n, -1);
	for (int b = 0; b < n; ++b)
	{
		if (!dynamic(b))
			continue;
		const b4_cuInt2 f = b < (int)filters.size() ? filters[(size_t)b] : b4_cuInt2{-1, -1};
		int c = 0;
		while (c < (int)classes.size() && (classes[(size_t)c].x != f.x || classes[(size_t)c].y != f.y))
			++c;
		if (c == (int)classes.size())
			classes.push_back(f);
		classOf[(size_t)b] = c;
	}
	const int numClasses = (int)classes.size();
	const auto touch = [&](int c, int d) {
		return ((classes[(size_t)c].x & classes[(size_t)d].y) | (classes[(size_t)d].x & classes[(size_t)c].y)) != 0;
	};
	//	per world (-1: all worlds) and class, the first body seen. Each body is checked against the first of every
	//	class it may touch, in its world and in all worlds, and a body of all worlds against the first of its own
	//	class there too (when anything may touch that class): by transitivity every pair that may touch is checked.
	b4_HashMap<long long, int> first;
	const auto key = [&](int world, int c) { return (long long)(world + 1) * numClasses + c; };
	const auto worldOf = [&](int b) { return b < (int)worlds.size() ? worlds[(size_t)b] : -1; };
	for (int b = 0; b < n; ++b)
		if (classOf[(size_t)b] >= 0)
			first.insertIfAbsent(key(worldOf(b), classOf[(size_t)b]), b);
	b4_Array<char> touched((size_t)numClasses, 0);  // (every class has a body)
	for (int c = 0; c < numClasses; ++c)
		for (int d = 0; d < numClasses; ++d)
			touched[(size_t)d] = touched[(size_t)d] || touch(c, d);
	const auto check = [&](int b, int world, int c, const char* why) -> bool {
		const int* it = first.find(key(world, c));
		if (it && groups[(size_t)*it] != groups[(size_t)b])
			return pairError(*it, b, why);
		return true;
	};
	for (int b = 0; b < n; ++b)
	{
		const int c = classOf[(size_t)b], w = worldOf(b);
		if (c < 0)
			continue;
		if (w < 0 && touched[(size_t)c])
			if (!check(b, -1, c, "are both in all worlds, of a class something may touch,"))
				return false;
		for (int d = 0; d < numClasses; ++d)
		{
			if (!touch(c, d))
				continue;
			if (w >= 0)
				if (!check(b, w, d, "may touch (one world)"))
					return false;
			if (!check(b, -1, d, "may touch (one of them in all worlds)"))
				return false;
		}
	}
	return true;
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::setSolverGroups(const int* groups, int count)
{
	auto& d = *m_data;
	if (count < 0 || (count && (!groups || count != getNumBodies())))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "solver groups must have one entry per registered body, or be empty");
		return;
	}
	if (count && (!manifoldModelActive() || d.m_joints.size()))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Independent solver groups require rigid bodies with PGS manifold contacts and GPU joints");
		return;
	}
	const auto* bodies = d.m_narrowphase->getBodiesCpu();
	b4_Array<int> next;
	next.reserve((size_t)count);
	int numGroups = 0;
	for (int i = 0; i < count; ++i)
	{
		if (groups[i] < -1 || groups[i] >= 65536 || (bodies[i].m_invMass && groups[i] < 0))
		{
			b4_ReportError(B4_ERR_INVALID_ARG, "Dynamic solver groups must be in [0,65535]; static bodies may use -1");
			return;
		}
		next.push_back(groups[i]);
		if (bodies[i].m_invMass) numGroups = std::max(numGroups, groups[i] + 1);
	}
	if (numGroups)
		for (int i = 0; i < d.m_cpuConstraints.size(); ++i)
		{
			const auto& joint = d.m_cpuConstraints[i];
			if (bodies[joint.m_rbA].m_invMass && bodies[joint.m_rbB].m_invMass &&
				next[(size_t)joint.m_rbA] != next[(size_t)joint.m_rbB])
			{
				b4_ReportError(B4_ERR_INVALID_ARG, "Dynamic joint crosses independent solver groups");
				return;
			}
		}
	if (numGroups && !checkSolverGroupsAgainstPairFilter(next, bodies, d.m_articulations))
		return;
	B4_CUDA_CHECK(cudaStreamSynchronize(d.m_stream));
	if (!d.m_bodySolverGroups) d.m_bodySolverGroups = new b4_CudaArray<int>(d.m_stream);
	d.m_bodySolverGroups->resize(count);
	if (count) d.m_bodySolverGroups->copyFromHostPointer(groups, count);
	d.m_bodySolverGroupsHost = static_cast<b4_Array<int>&&>(next);
	d.m_numSolverGroups = numGroups;
	d.m_solverGroupsFilterVersion = d.m_articulations ? d.m_articulations->getPairFilterVersion() : 0;
	d.m_solver2->setIndependentGroups(numGroups ? d.m_bodySolverGroups->getDeviceBuffer() : nullptr, numGroups);
	for (auto& entry : d.m_jointBatches)
		delete entry.value;
	d.m_jointBatches.clear();
	d.m_jointRoutingKey.clear();
	d.m_solveGraph.reset();
}

void b4_GpuRigidBodyPipelineCUDA::setSolverGroupsFromWorlds()
{
	auto& d = *m_data;
	const int n = getNumBodies();
	const auto* bodies = d.m_narrowphase->getBodiesCpu();
	const b4_Array<int> none;
	const b4_Array<int>& worlds = d.m_articulations ? d.m_articulations->getBodyWorldsHost() : none;
	//	the worlds of the dynamic bodies, numbered in order: the groups launched are the worlds that have any
	b4_Array<int> used;
	for (int b = 0; b < n; ++b)
	{
		if (!bodies[b].m_invMass)
			continue;
		const int w = b < (int)worlds.size() ? worlds[(size_t)b] : -1;
		if (w < 0)
		{
			b4_ReportErrorf(B4_ERR_INVALID_ARG,
							"dynamic body %d is in all worlds (-1): it would join every world's solver group "
							"(set_body_worlds, or set_solver_groups by hand)",
							b);
			return;
		}
		used.push_back(w);
	}
	b4_Sort(used.begin(), used.end());
	if (!used.empty())
	{
		size_t w = 1;
		for (size_t i = 1; i < used.size(); ++i)
			if (used[i] != used[w - 1])
				used[w++] = used[i];
		used.resize(w);
	}
	if (used.size() > 65536)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "more than 65536 worlds with dynamic bodies: too many solver groups");
		return;
	}
	b4_Array<int> groups((size_t)n, -1);
	for (int b = 0; b < n; ++b)
		if (bodies[b].m_invMass)
		{
			const int target = worlds[(size_t)b];
			size_t lo = 0, hi = used.size();
			while (lo < hi)
			{
				const size_t mid = lo + (hi - lo) / 2;
				if (used[mid] < target) lo = mid + 1;
				else hi = mid;
			}
			groups[(size_t)b] = (int)lo;
		}
	setSolverGroups(groups.data(), n);
}

int b4_GpuRigidBodyPipelineCUDA::getNumSolverGroups() const { return m_data->m_numSolverGroups; }

void b4_GpuRigidBodyPipelineCUDA::setExternalContacts(const b4_Contact4* contacts, int capacity, const int* countGpu)
{
	if (contacts && capacity > 0 && !countGpu)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "External contacts need their count on the device");
		return;
	}
	if (capacity < 0)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "External contacts' capacity must not be negative");
		return;
	}
	const bool on = contacts && capacity > 0;
	m_data->m_externalContacts = on ? contacts : nullptr;
	m_data->m_externalCapacity = on ? capacity : 0;
	m_data->m_externalCountGpu = on ? countGpu : nullptr;
}

void b4_GpuRigidBodyPipelineCUDA::validateSolverGroups() const
{
	const auto& d = *m_data;
	if (!d.m_numSolverGroups) return;
	if (getNumBodies() != (int)d.m_bodySolverGroupsHost.size())
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Update solver groups after registering new bodies");
		return;
	}
	if (!manifoldModelActive() || d.m_joints.size())
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Independent solver groups require rigid bodies with PGS manifold contacts and GPU joints");
		return;
	}
	//	(again when the pair filter changed since: new worlds, filters or robots)
	if (d.m_articulations && d.m_articulations->getPairFilterVersion() != d.m_solverGroupsFilterVersion)
	{
		if (checkSolverGroupsAgainstPairFilter(d.m_bodySolverGroupsHost, d.m_narrowphase->getBodiesCpu(), d.m_articulations))
			m_data->m_solverGroupsFilterVersion = d.m_articulations->getPairFilterVersion();
	}
}

void b4_GpuRigidBodyPipelineCUDA::validateSolverGroupJoint(int a, int b) const
{
	const auto& d = *m_data;
	if (!d.m_numSolverGroups) return;
	if (a < 0 || b < 0 || a >= (int)d.m_bodySolverGroupsHost.size() || b >= (int)d.m_bodySolverGroupsHost.size())
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Update solver groups after registering new bodies");
		return;
	}
	const auto* bodies = d.m_narrowphase->getBodiesCpu();
	if (bodies[a].m_invMass && bodies[b].m_invMass &&
		d.m_bodySolverGroupsHost[(size_t)a] != d.m_bodySolverGroupsHost[(size_t)b])
		b4_ReportError(B4_ERR_INVALID_ARG, "Dynamic joint crosses independent solver groups");
}

void b4_GpuRigidBodyPipelineCUDA::setSolverGridDimensions(int x, int y, int z)
{
	// Grid dimensions and buffer addresses are baked into captured graphs.
	m_data->m_solveGraph.reset();
	m_data->m_solver2->setGridDimensions(x, y, z);
	const int jy = y < 2 ? 2 : y;
	m_data->m_gpuSolver->setGridDimensions(x, jy, z);
	for (auto& batch : m_data->m_jointBatches) batch.value->pgs.setGridDimensions(x, jy, z);
}

b4_cuInt4 b4_GpuRigidBodyPipelineCUDA::getSolverGridDimensions() const
{
	return m_data->m_solver2->getGridDimensions();
}

void b4_GpuRigidBodyPipelineCUDA::setBatchCellSize(float cellSize)
{
	m_data->m_solver2->setBatchCellSize(cellSize);
	m_data->m_gpuSolver->setBatchCellSize(cellSize);
	for (auto& batch : m_data->m_jointBatches) batch.value->pgs.setBatchCellSize(cellSize);
}

float b4_GpuRigidBodyPipelineCUDA::getBatchCellSize() const
{
	return m_data->m_solver2->getBatchCellSize();
}

float b4_GpuRigidBodyPipelineCUDA::getLargestDynamicBodyExtent(int* bodyIndex) const
{
	const b4_GpuNarrowPhaseCUDA* np = m_data->m_narrowphase;
	const b4_RigidBodyData* bodies = np->getBodiesCpu();
	float largest = 0.f;
	int index = -1;
	for (int i = 0; i < np->getNumRigidBodies(); i++)
	{
		if (bodies[i].m_invMass == 0.f)
			continue;
		const b4_Aabb& aabb = np->getLocalSpaceAabb(bodies[i].m_collidableIdx);
		for (int axis = 0; axis < 3; axis++)
		{
			const float extent = aabb.m_max[axis] - aabb.m_min[axis];
			if (extent > largest)
			{
				largest = extent;
				index = i;
			}
		}
	}
	if (bodyIndex)
		*bodyIndex = index;
	return largest;
}

int b4_GpuRigidBodyPipelineCUDA::getNumSolverIterations() const { return m_data->m_solver2->getNumIterations(); }

void b4_GpuRigidBodyPipelineCUDA::setNumSolverIterations(int numIterations)
{
	m_data->m_solver2->setNumIterations(numIterations);
}

///	Angular velocity is multiplied by this once per step. The original hardcodes
///	0.99, which is a great deal more than it looks: at 240 Hz it removes 91% of a
///	body's spin every second, so anything that rolls reaches a low terminal speed
///	instead of accelerating. Kept at 0.99 by default so behaviour is unchanged;
///	set it to 1.0 for no damping.
void b4_GpuRigidBodyPipelineCUDA::setAngularDamping(float damping)
{
	m_data->m_angularDamping = damping;
}

float b4_GpuRigidBodyPipelineCUDA::getAngularDamping() const
{
	return m_data->m_angularDamping;
}

void b4_GpuRigidBodyPipelineCUDA::setGravity(const float* grav)
{
	m_data->m_gravity.setValue(grav[0], grav[1], grav[2]);
}

void b4_GpuRigidBodyPipelineCUDA::copyConstraintsToHost()
{
	m_data->m_gpuConstraints->copyToHost(m_data->m_cpuConstraints);
	m_data->m_jointRoutingKey.clear();
}

b4_GpuGenericConstraint* b4_GpuRigidBodyPipelineCUDA::getConstraintsGpu()
{
	if (m_data->m_constraintsDirty)
	{
		if (m_data->m_cpuConstraints.size())
			m_data->m_gpuConstraints->copyFromHost(m_data->m_cpuConstraints);
		else
			m_data->m_gpuConstraints->resize(0);
		m_data->m_constraintsDirty = false;
	}
	return m_data->m_gpuConstraints->getDeviceBuffer();
}

int b4_GpuRigidBodyPipelineCUDA::getNumConstraints() const
{
	return m_data->m_cpuConstraints.size();
}

void b4_GpuRigidBodyPipelineCUDA::writeAllInstancesToGpu()
{
	if (m_data->m_activeBodies)
		m_data->m_activeBodies->invalidate();
	m_data->m_allAabbsGPU->copyFromHost(m_data->m_allAabbsCPU);
	m_data->m_gpuConstraints->copyFromHost(m_data->m_cpuConstraints);
	m_data->m_constraintsDirty = false;
}

int b4_GpuRigidBodyPipelineCUDA::registerPhysicsInstance(float mass, const float* position, const float* orientation,
														int collidableIndex, int userIndex, bool writeInstanceToGpu)
{
	(void)userIndex;
	(void)writeInstanceToGpu;
	b4_Vector3 aabbMin = b4_MakeVector3(0, 0, 0), aabbMax = b4_MakeVector3(0, 0, 0);

	//	The pose is the body frame's. A dynamic body whose shape is off its center of mass is simulated at its center
	//	of mass from the next step on (applyCenterOfMassOffsets): its center is noted here.
	const int baseCollidable = collidableIndex;
	const float localCenter[3] = {0.f, 0.f, 0.f};
	float pendingCenter[3] = {0.f, 0.f, 0.f};
	bool centerPending = false;
	if (mass != 0.f && collidableIndex >= 0 && comOffsetsOn(*m_data))
	{
		b4_MassProperties shapeMass;
		if (computeCollidableMassProperties(collidableIndex, 1.f, shapeMass) && shapeMass.mass > 0.f)
		{
			const b4_Aabb local = m_data->m_narrowphase->getLocalSpaceAabb(collidableIndex);
			const float size = b4_MakeVector3(local.m_max[0] - local.m_min[0], local.m_max[1] - local.m_min[1],
											  local.m_max[2] - local.m_min[2]).length();
			const b4_Vector3 c = b4_MakeVector3(shapeMass.center[0], shapeMass.center[1], shapeMass.center[2]);
			if (c.length() > 1e-5f * size)
			{
				for (int k = 0; k < 3; k++)
					pendingCenter[k] = shapeMass.center[k];
				centerPending = true;
			}
		}
	}

	if (collidableIndex >= 0)
	{
		b4_Aabb localAabb = m_data->m_narrowphase->getLocalSpaceAabb(collidableIndex);
		b4_Vector3 localAabbMin = b4_MakeVector3(localAabb.m_min[0], localAabb.m_min[1], localAabb.m_min[2]);
		b4_Vector3 localAabbMax = b4_MakeVector3(localAabb.m_max[0], localAabb.m_max[1], localAabb.m_max[2]);

		b4_Scalar margin = m_data->m_bodyRegistrationMargin;
		b4_Transform t;
		t.setIdentity();
		t.setOrigin(b4_MakeVector3(position[0], position[1], position[2]));
		t.setRotation(b4_Quaternion(orientation[0], orientation[1], orientation[2], orientation[3]));
		b4_TransformAabb(localAabbMin, localAabbMax, margin, t, aabbMin, aabbMax);
	}
	else
	{
		b4_Error("registerPhysicsInstance using invalid collidableIndex\n");
		return -1;
	}

	bool writeToGpu = false;
	int bodyIndex = m_data->m_narrowphase->registerRigidBody(collidableIndex, mass, position, orientation,
															 &aabbMin.getX(), &aabbMax.getX(), writeToGpu);

	if (bodyIndex >= 0 && mass != 0.f)
	{
		//	The narrowphase registers Bullet 3's inflated inertia (a box twice its world AABB); bodies get the shape's
		//	own instead: exact (B4_INERTIA_EXACT, the default), or (B4_INERTIA_AABB) a box of the local AABB for every
		//	shape but spheres and capsules. setBodyMassProperties overrides either (inertia from a file).
		const int model = effectiveInertiaModel(m_data->m_inertiaModel);
		const b4_Collidable& shapeCol = m_data->m_narrowphase->getCollidableCpu(collidableIndex);
		b4_MassProperties exact;
		const bool exactShape = model != B4_INERTIA_AABB &&
								(shapeCol.m_shapeType == SHAPE_CONVEX_HULL ||
								 shapeCol.m_shapeType == SHAPE_COMPOUND_OF_CONVEX_HULLS) &&
								computeCollidableMassProperties(collidableIndex, 1.f, exact) && exact.mass > 0.f;
		if (exactShape)
		{
			//	the full tensor at this mass, about the body origin (the center of mass of a Bullet 4 body)
			b4_ScaleMass(exact, mass);
			const float origin[3] = {0.f, 0.f, 0.f};
			float I[9];
			b4_InertiaAboutPoint(exact, origin, I);
			const b4_Matrix3x3 inertia(I[0], I[1], I[2], I[3], I[4], I[5], I[6], I[7], I[8]);
			if (inertia.determinant() > 0.f)
			{
				b4_InertiaData& data = m_data->m_narrowphase->getInternalData()->m_inertiaBufferCPU->at(bodyIndex);
				data.m_initInvInertia = inertia.inverse();
				const b4_Matrix3x3 rotation(b4_Quaternion(orientation[0], orientation[1], orientation[2], orientation[3]));
				data.m_invInertiaWorld = rotation * data.m_initInvInertia * rotation.transpose();
			}
		}
		else
		{
			const b4_Collidable& col = shapeCol;
			b4_Vector3 inertia;
			if (col.m_shapeType == SHAPE_SPHERE)
			{
				const float i = 0.4f * mass * col.m_radius * col.m_radius;
				inertia.setValue(i, i, i);
			}
			else if (col.m_shapeType == SHAPE_CAPSULE)
			{
				//	a solid capsule along z: a cylinder of length 2 h and two hemispheres, of equal density
				const float r = col.m_radius, h = col.m_height;
				const float cylinder = 2.f * h * r * r, sphere = 4.f / 3.f * r * r * r;  // (volumes / pi)
				const float mc = mass * cylinder / (cylinder + sphere), ms = mass - mc;
				const float iz = mc * 0.5f * r * r + ms * 0.4f * r * r;
				const float ix = mc * (r * r / 4.f + h * h / 3.f) + ms * (0.4f * r * r + h * h + 0.75f * h * r);
				inertia.setValue(ix, ix, iz);
			}
			else
			{
				const b4_Aabb& local = m_data->m_narrowphase->getLocalSpaceAabb(collidableIndex);
				const float lx = local.m_max[0] - local.m_min[0];
				const float ly = local.m_max[1] - local.m_min[1];
				const float lz = local.m_max[2] - local.m_min[2];
				inertia.setValue(mass / 12.f * (ly * ly + lz * lz), mass / 12.f * (lx * lx + lz * lz),
								 mass / 12.f * (lx * lx + ly * ly));
			}
			if (inertia.x > 0.f && inertia.y > 0.f && inertia.z > 0.f)
			{
				const b4_Vector3 inv = b4_MakeVector3(1.f / inertia.x, 1.f / inertia.y, 1.f / inertia.z);
				b4_InertiaData& data = m_data->m_narrowphase->getInternalData()->m_inertiaBufferCPU->at(bodyIndex);
				data.m_initInvInertia.setValue(inv.x, 0, 0, 0, inv.y, 0, 0, 0, inv.z);
				const b4_Matrix3x3 rotation(b4_Quaternion(orientation[0], orientation[1], orientation[2], orientation[3]));
				data.m_invInertiaWorld = rotation.scaled(inv) * rotation.transpose();
			}
		}
	}

	if (bodyIndex >= 0)
	{
		auto& d = *m_data;
		while (d.m_bodyLocalCenter.size() <= bodyIndex)
		{
			d.m_bodyLocalCenter.push_back(b4_MakeVector3(0.f, 0.f, 0.f));
			d.m_bodyBaseCollidable.push_back(-1);
		}
		d.m_bodyLocalCenter[bodyIndex] = b4_MakeVector3(localCenter[0], localCenter[1], localCenter[2]);
		d.m_bodyBaseCollidable[bodyIndex] = baseCollidable;
		if (centerPending)
		{
			d.m_pendingCenterBodies.push_back(bodyIndex);
			d.m_pendingCenters.push_back(b4_MakeVector3(pendingCenter[0], pendingCenter[1], pendingCenter[2]));
		}
	}

	if (bodyIndex >= 0)
	{
		if (mass)
		{
			m_data->m_broadphaseSap->createProxy(aabbMin, aabbMax, bodyIndex, 1, 1);
		}
		else
		{
			m_data->m_broadphaseSap->createLargeProxy(aabbMin, aabbMax, bodyIndex, 1, 1);
		}
	}

	return bodyIndex;
}

void b4_GpuRigidBodyPipelineCUDA::castRays(const b4_AlignedObjectArray<b4_RayInfo>& rays,
										  b4_AlignedObjectArray<b4_RayHit>& hitResults)
{
	castRays(rays, hitResults, b4_RayCastOptions());
}

void b4_GpuRigidBodyPipelineCUDA::castRaysDevice(b4_RayInfo* raysGpu, b4_RayHit* hitResultsGpu, int numRays)
{
	castRaysDevice(raysGpu, hitResultsGpu, numRays, b4_RayCastOptions());
}

namespace
{
//	What ray filters read of the bodies: their properties and environments, on the device.
b4_RayCastBodyFilter rayBodyFilter(b4_GpuRigidBodyPipelineCUDA& pipeline, const b4_GpuRigidBodyPipelineInternalDataCUDA& d)
{
	b4_RayCastBodyFilter f;
	f.m_props = pipeline.getBodyPropertiesGpu();
	f.m_numProps = f.m_props ? (int)d.m_bodyPropsGpu->size() : 0;
	f.m_propsVersion = d.m_bodyPropsVersion;
	f.m_envs = pipeline.getBodyEnvironmentsGpu(&f.m_numEnvs);
	return f;
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::refreshQueryAabbs()
{
	if (m_data->m_queryAabbsStale)
		computeAabbs();
}

void b4_GpuRigidBodyPipelineCUDA::castRays(const b4_AlignedObjectArray<b4_RayInfo>& rays,
										  b4_AlignedObjectArray<b4_RayHit>& hitResults, const b4_RayCastOptions& options)
{
	refreshQueryAabbs();
	const b4_RayCastBodyFilter bodyFilter = rayBodyFilter(*this, *m_data);
	m_data->m_raycaster->castRays(rays, hitResults, m_data->m_narrowphase->getInternalData(), m_data->m_broadphaseSap,
								  options, bodyFilter);
}

void b4_GpuRigidBodyPipelineCUDA::castRaysDevice(b4_RayInfo* raysGpu, b4_RayHit* hitResultsGpu, int numRays,
												const b4_RayCastOptions& options)
{
	refreshQueryAabbs();
	const b4_RayCastBodyFilter bodyFilter = rayBodyFilter(*this, *m_data);
	m_data->m_raycaster->castRaysDevice(raysGpu, hitResultsGpu, numRays, m_data->m_narrowphase->getInternalData(),
										m_data->m_broadphaseSap, options, bodyFilter);
}

namespace
{
//	What batched shape queries read of the world (the rays' view of it) and the trees they walk; the trees are empty
//	when there is nothing to hit.
void shapeQueryWorld(b4_GpuRigidBodyPipelineCUDA& pipeline, b4_GpuRigidBodyPipelineInternalDataCUDA& d,
					 b4_cuda::RayCastWorld& world, b4_cuda::RayCastTrees& trees)
{
	pipeline.refreshQueryAabbs();
	const b4_RayCastBodyFilter bodyFilter = rayBodyFilter(pipeline, d);
	const b4_GpuNarrowPhaseInternalDataCUDA* np = d.m_narrowphase->getInternalData();
	world.bodies = reinterpret_cast<const b4_cuda::RayCastBody*>(np->m_bodyBufferGPU->getDeviceBuffer());
	world.collidables = reinterpret_cast<const b4_cuda::RayCastCollidable*>(np->m_collidablesGPU->getDeviceBuffer());
	world.faces = reinterpret_cast<const b4_cuda::RayCastGpuFace*>(np->m_convexFacesGPU->getDeviceBuffer());
	world.convexShapes = reinterpret_cast<const b4_cuda::RayCastConvexPolyhedron*>(np->m_convexPolyhedraGPU->getDeviceBuffer());
	world.childShapes = reinterpret_cast<const b4_cuda::RayCastChildShape*>(np->m_gpuChildShapes->getDeviceBuffer());
	world.meshes = b4_cuda::RayCastMeshes{
		reinterpret_cast<const b4_cuda::RayCastBvhInfo*>(np->m_bvhInfoGPU->getDeviceBuffer()),
		reinterpret_cast<const b4_cuda::RayCastBvhNode*>(np->m_treeNodesGPU->getDeviceBuffer()),
		reinterpret_cast<const b4_cuFloat4*>(np->m_convexVerticesGPU->getDeviceBuffer()), np->m_convexIndicesGPU->getDeviceBuffer()};
	world.props = bodyFilter.m_props;
	world.numProps = bodyFilter.m_props ? bodyFilter.m_numProps : 0;
	world.bodyEnvs = bodyFilter.m_envs;
	world.numBodyEnvs = bodyFilter.m_envs ? bodyFilter.m_numEnvs : 0;
	const bool any = d.m_broadphaseSap->getAllAabbsGPU().size() > 0 &&
					 d.m_raycaster->prepareQueryTrees(d.m_broadphaseSap, bodyFilter, &trees);
	if (!any)
	{
		trees.small.nodes = nullptr;
		trees.small.tree.numLeaves = 0;
		trees.large = trees.small;
		trees.largeIsTree = 0;
		trees.largeList.aabbs = nullptr;
		trees.largeList.count = 0;
	}
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::castShapesDevice(const b4_BatchShapeCast* castsGpu, b4_BatchShapeCastHit* resultsGpu,
												   int numCasts, const b4_BatchShapeQueryOptions& options)
{
	if (numCasts <= 0)
		return;
	b4_cuda::RayCastWorld world;
	b4_cuda::RayCastTrees trees;
	shapeQueryWorld(*this, *m_data, world, trees);
	b4_cuda::ShapeQueryBatch batch = {};
	batch.casts = castsGpu;
	batch.castResults = resultsGpu;
	batch.count = numCasts;
	batch.filters = options.m_filters;
	batch.filter = options.m_filter;
	batch.anyHit = options.m_anyHit;
	b4_cuda::castShapesBatch(batch, world, trees, m_data->m_stream);
}

void b4_GpuRigidBodyPipelineCUDA::castShapes(const b4_BatchShapeCast* casts, int numCasts, b4_BatchShapeCastHit* results,
											 const b4_BatchShapeQueryOptions& options)
{
	if (numCasts <= 0)
		return;
	b4_CudaArray<b4_BatchShapeCast> castsGpu(m_data->m_stream);
	b4_CudaArray<b4_BatchShapeCastHit> resultsGpu(m_data->m_stream);
	b4_CudaArray<b4_QueryFilter> filtersGpu(m_data->m_stream);
	castsGpu.resize((size_t)numCasts, false);
	resultsGpu.resize((size_t)numCasts, false);
	castsGpu.copyFromHostPointer(casts, (size_t)numCasts);
	b4_BatchShapeQueryOptions o = options;
	if (options.m_filters)
	{
		filtersGpu.resize((size_t)numCasts, false);
		filtersGpu.copyFromHostPointer(options.m_filters, (size_t)numCasts);
		o.m_filters = filtersGpu.getDeviceBuffer();
	}
	castShapesDevice(castsGpu.getDeviceBuffer(), resultsGpu.getDeviceBuffer(), numCasts, o);
	resultsGpu.copyToHostPointer(results, (size_t)numCasts);
}

void b4_GpuRigidBodyPipelineCUDA::overlapShapesDevice(const b4_BatchShape* shapesGpu, int numShapes, int maxHitsPerShape,
													  int* hitBodiesGpu, int* hitCountsGpu,
													  const b4_BatchShapeQueryOptions& options)
{
	if (numShapes <= 0)
		return;
	b4_cuda::RayCastWorld world;
	b4_cuda::RayCastTrees trees;
	shapeQueryWorld(*this, *m_data, world, trees);
	b4_cuda::ShapeQueryBatch batch = {};
	batch.shapes = shapesGpu;
	batch.hitBodies = hitBodiesGpu;
	batch.hitCounts = hitCountsGpu;
	batch.maxHits = maxHitsPerShape > 0 ? maxHitsPerShape : 0;
	batch.count = numShapes;
	batch.filters = options.m_filters;
	batch.filter = options.m_filter;
	batch.anyHit = options.m_anyHit;
	b4_cuda::overlapShapesBatch(batch, world, trees, m_data->m_stream);
}

void b4_GpuRigidBodyPipelineCUDA::overlapShapes(const b4_BatchShape* shapes, int numShapes, int maxHitsPerShape,
												int* hitBodies, int* hitCounts, const b4_BatchShapeQueryOptions& options)
{
	if (numShapes <= 0)
		return;
	const int maxHits = maxHitsPerShape > 0 ? maxHitsPerShape : 0;
	b4_CudaArray<b4_BatchShape> shapesGpu(m_data->m_stream);
	b4_CudaArray<int> bodiesGpu(m_data->m_stream);
	b4_CudaArray<int> countsGpu(m_data->m_stream);
	b4_CudaArray<b4_QueryFilter> filtersGpu(m_data->m_stream);
	shapesGpu.resize((size_t)numShapes, false);
	bodiesGpu.resize((size_t)numShapes * (size_t)(maxHits > 0 ? maxHits : 1), false);
	countsGpu.resize((size_t)numShapes, false);
	shapesGpu.copyFromHostPointer(shapes, (size_t)numShapes);
	b4_BatchShapeQueryOptions o = options;
	if (options.m_filters)
	{
		filtersGpu.resize((size_t)numShapes, false);
		filtersGpu.copyFromHostPointer(options.m_filters, (size_t)numShapes);
		o.m_filters = filtersGpu.getDeviceBuffer();
	}
	overlapShapesDevice(shapesGpu.getDeviceBuffer(), numShapes, maxHits, bodiesGpu.getDeviceBuffer(),
						countsGpu.getDeviceBuffer(), o);
	countsGpu.copyToHostPointer(hitCounts, (size_t)numShapes);
	if (maxHits > 0 && hitBodies)
		bodiesGpu.copyToHostPointer(hitBodies, (size_t)numShapes * (size_t)maxHits);
}

void b4_GpuRigidBodyPipelineCUDA::setBodyEnvironments(const int* envIds, int count)
{
	auto& d = *m_data;
	if (count <= 0 || !envIds)
	{
		d.m_bodyEnvHost.clear();
		d.m_bodyEnvDirty = false;
		return;
	}
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	d.m_bodyEnvHost.resize((size_t)(count > numBodies ? count : numBodies), -1);
	for (int i = 0; i < count; ++i)
		d.m_bodyEnvHost[i] = envIds[i];
	for (int i = count; i < (int)d.m_bodyEnvHost.size(); ++i)
		d.m_bodyEnvHost[i] = -1;
	d.m_bodyEnvDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyEnvironment(int bodyIndex, int envId)
{
	auto& d = *m_data;
	if (bodyIndex < 0)
		return;
	if ((int)d.m_bodyEnvHost.size() <= bodyIndex)
	{
		if (envId < 0 && d.m_bodyEnvHost.empty())
			return;  //	(-1 is what an unset body has anyway)
		const int numBodies = d.m_narrowphase->getNumRigidBodies();
		d.m_bodyEnvHost.resize((size_t)(bodyIndex + 1 > numBodies ? bodyIndex + 1 : numBodies), -1);
	}
	d.m_bodyEnvHost[bodyIndex] = envId;
	d.m_bodyEnvDirty = true;
}

const int* b4_GpuRigidBodyPipelineCUDA::getBodyEnvironmentsGpu(int* count)
{
	auto& d = *m_data;
	if (count)
		*count = 0;
	if (d.m_bodyEnvHost.empty())
		return nullptr;
	//	bodies added since: shared
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	if ((int)d.m_bodyEnvHost.size() < numBodies)
	{
		d.m_bodyEnvHost.resize((size_t)numBodies, -1);
		d.m_bodyEnvDirty = true;
	}
	if (d.m_bodyEnvDirty || !d.m_bodyEnvGpu)
	{
		if (!d.m_bodyEnvGpu)
			d.m_bodyEnvGpu = new b4_CudaArray<int>(d.m_stream);
		d.m_bodyEnvGpu->resize(d.m_bodyEnvHost.size(), false);
		d.m_bodyEnvGpu->copyFromHostPointer(d.m_bodyEnvHost.data(), d.m_bodyEnvHost.size(), 0, true);
		d.m_bodyEnvDirty = false;
	}
	if (count)
		*count = (int)d.m_bodyEnvHost.size();
	return d.m_bodyEnvGpu->getDeviceBuffer();
}

namespace
{
b4_String softJointsName(const b4_JointKeyCUDA& key)
{
	return b4_String::format("joints.soft.%d.%d", key.first, key.second);
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::exportWarmState(b4_SolverWarmStateCUDA& state)
{
	auto& d = *m_data;
	B4_CUDA_CHECK(cudaStreamSynchronize(d.m_stream));
	d.m_solver2->exportWarmState(state);
	//	The joints as the device has them: a kernel may have broken them (m_flags) or set their motors' targets.
	state.values["size.GpuGenericConstraint"] = sizeof(b4_GpuGenericConstraint);
	state.values["size.SoftJointState"] = b4_GpuPgsConstraintSolverCUDA::softJointStateSize();
	if (!d.m_constraintsDirty && d.m_gpuConstraints->size() &&
		(int)d.m_gpuConstraints->size() == d.m_cpuConstraints.size())
	{
		b4_Array<unsigned char>& bytes = state.bytes["joints.constraints"];
		bytes.resize(d.m_gpuConstraints->size() * sizeof(b4_GpuGenericConstraint));
		d.m_gpuConstraints->copyToHostPointer(reinterpret_cast<b4_GpuGenericConstraint*>(bytes.data()),
											  d.m_gpuConstraints->size(), 0, true);
	}
	//	Each joint batch's soft joints (their accumulated impulses), by the batch's key (solver, iterations); those
	//	imported for batches this pipeline has not made yet, as they are.
	for (const auto& entry : d.m_pendingSoftJoints)
		state.bytes[softJointsName(entry.key)] = entry.value;
	for (const auto& entry : d.m_jointBatches)
	{
		b4_Array<unsigned char> bytes;
		if (entry.value->pgs.exportSoftJoints(bytes))
			state.bytes[softJointsName(entry.key)] = static_cast<b4_Array<unsigned char>&&>(bytes);
	}
	if (d.m_articulations)
		d.m_articulations->exportWarmState(state);
}

void b4_GpuRigidBodyPipelineCUDA::importWarmState(const b4_SolverWarmStateCUDA& state)
{
	auto& d = *m_data;
	for (const char* name : {"GpuGenericConstraint", "SoftJointState"})
	{
		const long long given = state.value(b4_String("size.") + name, -1);
		const long long here = name[0] == 'G' ? (long long)sizeof(b4_GpuGenericConstraint)
											  : (long long)b4_GpuPgsConstraintSolverCUDA::softJointStateSize();
		if (given != -1 && given != here)
		{
			b4_ReportErrorf(B4_ERR_INVALID_ARG, "warm starts of another layout: %s has %lld bytes there, %lld here",
							name, given, here);
			return;
		}
	}
	d.m_solver2->importWarmState(state);
	if (d.m_articulations)
		d.m_articulations->importWarmState(state);
	B4_CUDA_CHECK(cudaStreamSynchronize(d.m_stream));
	const b4_Array<unsigned char>* constraints = state.find("joints.constraints");
	if (constraints && constraints->size() == (size_t)d.m_cpuConstraints.size() * sizeof(b4_GpuGenericConstraint) &&
		d.m_cpuConstraints.size())
	{
		//	(the host's first, as the next step would upload them, then the device's over them)
		if (d.m_constraintsDirty)
			d.m_gpuConstraints->copyFromHost(d.m_cpuConstraints);
		d.m_constraintsDirty = false;
		d.m_gpuConstraints->copyFromHostPointer(reinterpret_cast<const b4_GpuGenericConstraint*>(constraints->data()),
												d.m_cpuConstraints.size(), 0, true);
	}
	d.m_pendingSoftJoints.clear();
	const char* prefix = "joints.soft.";
	const size_t prefixLen = std::strlen(prefix);
	for (const auto& entry : state.bytes)
	{
		if (entry.key.size() < prefixLen || std::memcmp(entry.key.c_str(), prefix, prefixLen) != 0)
			continue;
		int solver = 0, iterations = 0;
		if (sscanf(entry.key.c_str() + prefixLen, "%d.%d", &solver, &iterations) != 2)
			continue;
		//	(given to the batch after the next step's routing, which may make the batches anew)
		d.m_pendingSoftJoints[b4_JointKeyCUDA{solver, iterations}] = entry.value;
	}
}

namespace
{
inline b4_BodyProperties defaultBodyProperties()
{
	b4_BodyProperties p;
	p.m_tangentVelocity = b4_cuMakeFloat4(0.f, 0.f, 0.f, 0.f);
	p.m_frictionAxis = b4_cuMakeFloat4(0.f, 0.f, 0.f, 1.f);
	p.m_collisionGroup = 0xFFFFFFFFu;
	p.m_collisionMask = 0xFFFFFFFFu;
	p.m_flags = B4_BODY_FLAG_NONE;
	p.m_allowedDofs = B4_DOF_ALL;
	p.m_gravityFactor = 1.f;
	p.m_linearDamping = -1.f;
	p.m_angularDamping = -1.f;
	p.m_pad = 0.f;
	return p;
}

inline void ensureBodyPropsHost(b4_GpuRigidBodyPipelineInternalDataCUDA* d, int minSize)
{
	const int numBodies = d->m_narrowphase->getNumRigidBodies();
	const int target = numBodies > minSize ? numBodies : minSize;
	if ((int)d->m_bodyPropsHost.size() < target)
	{
		const size_t oldSize = d->m_bodyPropsHost.size();
		d->m_bodyPropsHost.resize((size_t)target);
		const b4_BodyProperties def = defaultBodyProperties();
		for (size_t i = oldSize; i < (size_t)target; ++i)
			d->m_bodyPropsHost[i] = def;
		d->m_bodyPropsDirty = true;
	}
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::setBodyKinematic(int bodyIndex, bool isKinematic)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	if (isKinematic)
	{
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_flags |= B4_BODY_FLAG_KINEMATIC;
		m_data->m_hasSolverBodyProps = true;
	}
	else
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~B4_BODY_FLAG_KINEMATIC;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyKinematicVelocity(int bodyIndex, const float linVel[3], const float angVel[3])
{
	if (bodyIndex < 0 || bodyIndex >= m_data->m_narrowphase->getNumRigidBodies())
		return;
	setBodyKinematic(bodyIndex, true);
	b4_RigidBodyData* bodiesCpu = const_cast<b4_RigidBodyData*>(m_data->m_narrowphase->getBodiesCpu());
	bodiesCpu[bodyIndex].m_linVel = b4_MakeFloat4(linVel[0], linVel[1], linVel[2], 0.f);
	bodiesCpu[bodyIndex].m_angVel = b4_MakeFloat4(angVel[0], angVel[1], angVel[2], 0.f);
	b4_RigidBodyData* bodiesGpu = m_data->m_narrowphase->getBodiesGpu();
	if (bodiesGpu)
	{
		B4_CUDA_CHECK(cudaMemcpyAsync(bodiesGpu + bodyIndex, bodiesCpu + bodyIndex, sizeof(b4_RigidBodyData),
									  cudaMemcpyHostToDevice, m_data->m_stream));
	}
}

void b4_GpuRigidBodyPipelineCUDA::setBodyRollingResistance(int bodyIndex, float rollingResistance)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	m_data->m_bodyPropsHost[(size_t)bodyIndex].m_tangentVelocity.w = rollingResistance > 0.f ? rollingResistance : 0.f;
	if (rollingResistance > 0.f)
		m_data->m_hasSolverBodyProps = true;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyAnisotropicFriction(int bodyIndex, const float axis[3], float scaleAlong)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	float ax = axis ? axis[0] : 0.f;
	float ay = axis ? axis[1] : 0.f;
	float az = axis ? axis[2] : 0.f;
	const float len2 = ax * ax + ay * ay + az * az;
	if (len2 > 1e-12f)
	{
		const float invLen = 1.f / sqrtf(len2);
		const float s = scaleAlong > 1e-3f ? scaleAlong : 1e-3f;
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_frictionAxis =
			b4_cuMakeFloat4(ax * invLen, ay * invLen, az * invLen, s);
		m_data->m_hasSolverBodyProps = true;
	}
	else
	{
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_frictionAxis = b4_cuMakeFloat4(0.f, 0.f, 0.f, 1.f);
	}
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyTangentVelocity(int bodyIndex, const float tangentVel[3])
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	b4_cuFloat4& tv = m_data->m_bodyPropsHost[(size_t)bodyIndex].m_tangentVelocity;
	tv.x = tangentVel[0];
	tv.y = tangentVel[1];
	tv.z = tangentVel[2];
	if (tangentVel[0] != 0.f || tangentVel[1] != 0.f || tangentVel[2] != 0.f)
		m_data->m_hasSolverBodyProps = true;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyGravityFactor(int bodyIndex, float gravityFactor)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	m_data->m_bodyPropsHost[(size_t)bodyIndex].m_gravityFactor = gravityFactor;
	if (gravityFactor != 1.f)
		m_data->m_hasSolverBodyProps = true;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyDamping(int bodyIndex, float linearDamping, float angularDamping)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	m_data->m_bodyPropsHost[(size_t)bodyIndex].m_linearDamping = linearDamping;
	m_data->m_bodyPropsHost[(size_t)bodyIndex].m_angularDamping = angularDamping;
	if (linearDamping >= 0.f || angularDamping >= 0.f)
		m_data->m_hasSolverBodyProps = true;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyAllowedDofs(int bodyIndex, unsigned int allowedDofsMask)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	const unsigned int masked = allowedDofsMask & B4_DOF_ALL;
	m_data->m_bodyPropsHost[(size_t)bodyIndex].m_allowedDofs = masked;
	if (masked != B4_DOF_ALL)
		m_data->m_hasSolverBodyProps = true;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyCollisionFilter(int bodyIndex, unsigned int group, unsigned int mask)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	m_data->m_bodyPropsHost[(size_t)bodyIndex].m_collisionGroup = group;
	m_data->m_bodyPropsHost[(size_t)bodyIndex].m_collisionMask = mask;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodySensor(int bodyIndex, bool isSensor)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	if (isSensor)
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_flags |= B4_BODY_FLAG_SENSOR;
	else
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~B4_BODY_FLAG_SENSOR;
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyEnabled(int bodyIndex, bool enabled)
{
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	if (enabled)
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~B4_BODY_FLAG_DISABLED;
	else
	{
		m_data->m_bodyPropsHost[(size_t)bodyIndex].m_flags |= B4_BODY_FLAG_DISABLED;
		m_data->m_hasSolverBodyProps = true;
	}
	m_data->m_bodyPropsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::addCollisionFilterPair(int bodyA, int bodyB)
{
	if (bodyA < 0 || bodyB < 0 || bodyA == bodyB)
		return;
	const unsigned int lo = (unsigned int)(bodyA < bodyB ? bodyA : bodyB);
	const unsigned int hi = (unsigned int)(bodyA < bodyB ? bodyB : bodyA);
	const unsigned long long key = ((unsigned long long)lo << 32) | (unsigned long long)hi;
	m_data->m_filterPairsHost.push_back(key);
	m_data->m_filterPairsDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::clearCollisionFilterPairs()
{
	m_data->m_filterPairsHost.clear();
	if (m_data->m_filterPairsGpu)
		m_data->m_filterPairsGpu->resize(0);
	m_data->m_filterPairsDirty = false;
	m_data->m_bodyGenerations.clear();
	m_data->m_freeBodySlots.clear();
	m_data->m_savedDynamicMass.clear();
	m_data->m_savedLocalInvInertia.clear();
	m_data->m_pendingMutations.clear();
	m_data->m_triTangentVelsHost.clear();
	m_data->m_bodyTriTangentOffsetsHost.clear();
	m_data->m_bodyTriTangentCountsHost.clear();
	if (m_data->m_triTangentVelsGpu)
		m_data->m_triTangentVelsGpu->resize(0);
	if (m_data->m_bodyTriTangentOffsetsGpu)
		m_data->m_bodyTriTangentOffsetsGpu->resize(0);
	if (m_data->m_bodyTriTangentCountsGpu)
		m_data->m_bodyTriTangentCountsGpu->resize(0);
	m_data->m_triTangentDirty = false;
	m_data->m_solver2->setTriTangentVelocitiesGpu(nullptr, nullptr, nullptr);
	m_data->m_bulletBodies.clear();
	m_data->m_bulletThresholds.clear();
	m_data->m_sleepTimers.clear();
	m_data->m_awakeBodyCount = 0;
	m_data->m_worldOriginOffset[0] = m_data->m_worldOriginOffset[1] = m_data->m_worldOriginOffset[2] = 0.0;
}

void b4_GpuRigidBodyPipelineCUDA::setEnableContactEvents(bool enable, float hitSpeedThreshold)
{
	m_data->m_enableContactEvents = enable;
	m_data->m_hitSpeedThreshold = hitSpeedThreshold > 0.f ? hitSpeedThreshold : 0.f;
	m_data->m_solver2->setRecordStepImpulses(enable);
	if (!enable)
	{
		m_data->m_sensorEventsHost.clear();
		m_data->m_contactBeginEventsHost.clear();
		m_data->m_contactEndEventsHost.clear();
		m_data->m_contactHitEventsHost.clear();
		m_data->m_prevContactPairs.clear();
	}
}

const b4_BodyProperties* b4_GpuRigidBodyPipelineCUDA::getBodyPropertiesGpu()
{
	prepareBodyProperties();
	return (m_data->m_bodyPropsGpu && m_data->m_bodyPropsGpu->size() > 0) ? m_data->m_bodyPropsGpu->getDeviceBuffer()
																		 : nullptr;
}

int b4_GpuRigidBodyPipelineCUDA::getSensorOverlaps(b4_Array<b4_ContactEvent>& outEvents) const
{
	outEvents = m_data->m_sensorEventsHost;
	return (int)outEvents.size();
}

int b4_GpuRigidBodyPipelineCUDA::getContactBeginEvents(b4_Array<b4_ContactEvent>& outEvents) const
{
	outEvents = m_data->m_contactBeginEventsHost;
	return (int)outEvents.size();
}

int b4_GpuRigidBodyPipelineCUDA::getContactPersistEvents(b4_Array<b4_ContactEvent>& outEvents) const
{
	outEvents = m_data->m_contactPersistEventsHost;
	return (int)outEvents.size();
}

int b4_GpuRigidBodyPipelineCUDA::getContactEndEvents(b4_Array<b4_ContactEvent>& outEvents) const
{
	outEvents = m_data->m_contactEndEventsHost;
	return (int)outEvents.size();
}

int b4_GpuRigidBodyPipelineCUDA::getContactHitEvents(b4_Array<b4_ContactEvent>& outEvents) const
{
	outEvents = m_data->m_contactHitEventsHost;
	return (int)outEvents.size();
}

void b4_GpuRigidBodyPipelineCUDA::prepareBodyProperties()
{
	auto& d = *m_data;
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	if (!d.m_bodyPropsHost.empty() && (int)d.m_bodyPropsHost.size() < numBodies)
	{
		ensureBodyPropsHost(m_data, numBodies);
	}
	if (d.m_bodyPropsDirty && !d.m_bodyPropsHost.empty())
	{
		if (!d.m_bodyPropsGpu)
			d.m_bodyPropsGpu = new b4_CudaArray<b4_BodyProperties>(d.m_stream);
		d.m_bodyPropsGpu->resize(d.m_bodyPropsHost.size(), false);
		d.m_bodyPropsGpu->copyFromHostPointer(d.m_bodyPropsHost.data(), d.m_bodyPropsHost.size(), 0, true);
		d.m_bodyPropsDirty = false;
		++d.m_bodyPropsVersion;
	}
	if (d.m_hasSolverBodyProps && d.m_bodyPropsGpu && d.m_bodyPropsGpu->size() > 0)
		d.m_solver2->setBodyPropertiesGpu(d.m_bodyPropsGpu->getDeviceBuffer());
	else
		d.m_solver2->setBodyPropertiesGpu(nullptr);

	if (d.m_filterPairsDirty)
	{
		if (!d.m_filterPairsHost.empty())
		{
			b4_Sort(d.m_filterPairsHost.begin(), d.m_filterPairsHost.end());
			size_t uniqueCount = 1;
			for (size_t i = 1; i < d.m_filterPairsHost.size(); ++i)
			{
				if (d.m_filterPairsHost[i] != d.m_filterPairsHost[uniqueCount - 1])
					d.m_filterPairsHost[uniqueCount++] = d.m_filterPairsHost[i];
			}
			d.m_filterPairsHost.resize(uniqueCount);
			if (!d.m_filterPairsGpu)
				d.m_filterPairsGpu = new b4_CudaArray<unsigned long long>(d.m_stream);
			d.m_filterPairsGpu->resize(d.m_filterPairsHost.size(), false);
			d.m_filterPairsGpu->copyFromHostPointer(d.m_filterPairsHost.data(), d.m_filterPairsHost.size(), 0, true);
		}
		else if (d.m_filterPairsGpu)
		{
			d.m_filterPairsGpu->resize(0);
		}
		d.m_filterPairsDirty = false;
	}

	if (d.m_enableContactEvents)
	{
		const int sensorCap = 4096;
		if (!d.m_sensorEventsGpu)
		{
			d.m_sensorEventsGpu = new b4_CudaArray<b4_ContactEvent>(d.m_stream);
			d.m_sensorEventsGpu->resize(sensorCap, false);
		}
		if (!d.m_sensorEventCountGpu)
		{
			d.m_sensorEventCountGpu = new b4_CudaArray<int>(d.m_stream);
			d.m_sensorEventCountGpu->resize(1, false);
		}
	}

	//	(also when bodies were added since the upload: the per-body offsets and counts are read for every contact's
	//	bodies, so arrays sized for fewer bodies were read past their end - a crash on the CPU, garbage belt
	//	velocities on a GPU - as in a sample that spawns bodies onto a conveyor mesh)
	const bool triTangentBodiesGrew = !d.m_triTangentVelsHost.empty() && numBodies > 0 &&
									  (!d.m_bodyTriTangentOffsetsGpu ||
									   (int)d.m_bodyTriTangentOffsetsGpu->size() < numBodies);
	if (d.m_triTangentDirty || triTangentBodiesGrew)
	{
		if (!d.m_triTangentVelsHost.empty() && numBodies > 0)
		{
			if ((int)d.m_bodyTriTangentOffsetsHost.size() < numBodies)
			{
				const size_t oldSz = d.m_bodyTriTangentOffsetsHost.size();
				d.m_bodyTriTangentOffsetsHost.resize((size_t)numBodies);
				d.m_bodyTriTangentCountsHost.resize((size_t)numBodies);
				for (size_t i = oldSz; i < (size_t)numBodies; ++i)
				{
					d.m_bodyTriTangentOffsetsHost[i] = -1;
					d.m_bodyTriTangentCountsHost[i] = 0;
				}
			}
			if (!d.m_triTangentVelsGpu)
				d.m_triTangentVelsGpu = new b4_CudaArray<b4_cuFloat4>(d.m_stream);
			if (!d.m_bodyTriTangentOffsetsGpu)
				d.m_bodyTriTangentOffsetsGpu = new b4_CudaArray<int>(d.m_stream);
			if (!d.m_bodyTriTangentCountsGpu)
				d.m_bodyTriTangentCountsGpu = new b4_CudaArray<int>(d.m_stream);
			d.m_triTangentVelsGpu->resize(d.m_triTangentVelsHost.size(), false);
			d.m_triTangentVelsGpu->copyFromHostPointer(d.m_triTangentVelsHost.data(), d.m_triTangentVelsHost.size(), 0,
													   true);
			d.m_bodyTriTangentOffsetsGpu->resize((size_t)numBodies, false);
			d.m_bodyTriTangentOffsetsGpu->copyFromHostPointer(d.m_bodyTriTangentOffsetsHost.data(), (size_t)numBodies,
															  0, true);
			d.m_bodyTriTangentCountsGpu->resize((size_t)numBodies, false);
			d.m_bodyTriTangentCountsGpu->copyFromHostPointer(d.m_bodyTriTangentCountsHost.data(), (size_t)numBodies, 0,
															 true);
			d.m_solver2->setTriTangentVelocitiesGpu(d.m_triTangentVelsGpu->getDeviceBuffer(),
													d.m_bodyTriTangentOffsetsGpu->getDeviceBuffer(),
													d.m_bodyTriTangentCountsGpu->getDeviceBuffer());
		}
		else
		{
			d.m_solver2->setTriTangentVelocitiesGpu(nullptr, nullptr, nullptr);
		}
		d.m_triTangentDirty = false;
	}
}

void b4_GpuRigidBodyPipelineCUDA::harvestContactEvents()
{
	auto& d = *m_data;
	B4_CUDA_CHECK(cudaStreamSynchronize(d.m_stream));

	// 1. Sensor overlaps captured by filterContacts()
	d.m_sensorEventsHost.clear();
	if (d.m_sensorEventCountGpu && d.m_sensorEventsGpu && d.m_sensorEventsGpu->size() > 0)
	{
		int count = 0;
		d.m_sensorEventCountGpu->copyToHostPointer(&count, 1, 0, true);
		if (count > (int)d.m_sensorEventsGpu->size())
			count = (int)d.m_sensorEventsGpu->size();
		if (count > 0)
		{
			d.m_sensorEventsHost.resize((size_t)count);
			d.m_sensorEventsGpu->copyToHostPointer(d.m_sensorEventsHost.data(), (size_t)count, 0, true);
		}
	}

	// 2. Contact begin / end / hit events from the manifold solver's active warm contacts & step impulses
	d.m_contactBeginEventsHost.clear();
	d.m_contactPersistEventsHost.clear();
	d.m_contactEndEventsHost.clear();
	d.m_contactHitEventsHost.clear();

	int numWarm = d.m_solver2->getNumWarm();
	const int* numWarmGpu = d.m_solver2->getNumWarmGpu();
	if (numWarmGpu)
	{
		int devWarm = 0;
		B4_CUDA_CHECK(cudaMemcpy(&devWarm, numWarmGpu, sizeof(int), cudaMemcpyDeviceToHost));
		if (devWarm < numWarm)
			numWarm = devWarm;
	}

	b4_HashMap<unsigned long long, b4_ContactEvent> curPairs;
	if (numWarm > 0 && d.m_solver2->getWarmContactsGpu())
	{
		b4_Array<b4_cuda::pgsmanifold::WarmContact> warmHost;
		warmHost.resize((size_t)numWarm);
		B4_CUDA_CHECK(cudaMemcpy(warmHost.data(), d.m_solver2->getWarmContactsGpu(),
								 (size_t)numWarm * sizeof(b4_cuda::pgsmanifold::WarmContact), cudaMemcpyDeviceToHost));

		b4_Array<b4_cuda::pgsmanifold::WarmImpulse> impHost;
		const void* stepImpGpu = d.m_solver2->getStepImpulsesGpu();
		if (stepImpGpu)
		{
			impHost.resize((size_t)numWarm);
			B4_CUDA_CHECK(cudaMemcpy(impHost.data(), stepImpGpu,
									 (size_t)numWarm * sizeof(b4_cuda::pgsmanifold::WarmImpulse),
									 cudaMemcpyDeviceToHost));
		}

		for (int i = 0; i < numWarm; ++i)
		{
			const b4_cuda::pgsmanifold::WarmContact& wc = warmHost[(size_t)i];
			const int pts = (int)wc.normal.w;
			if (pts <= 0 || wc.bodyA < 0 || wc.bodyB < 0)
				continue;
			const unsigned int lo = (unsigned int)(wc.bodyA < wc.bodyB ? wc.bodyA : wc.bodyB);
			const unsigned int hi = (unsigned int)(wc.bodyA < wc.bodyB ? wc.bodyB : wc.bodyA);
			const unsigned long long key = ((unsigned long long)lo << 32) | (unsigned long long)hi;

			float maxImp = 0.f;
			if (!impHost.empty())
			{
				const b4_cuFloat4& ni = impHost[(size_t)i].normal;
				maxImp = ni.x > ni.y ? ni.x : ni.y;
				if (ni.z > maxImp) maxImp = ni.z;
				if (ni.w > maxImp) maxImp = ni.w;
			}

			b4_ContactEvent* existing = curPairs.find(key);
			if (existing)
			{
				if (maxImp > existing->m_maxNormalImpulse)
					existing->m_maxNormalImpulse = maxImp;
			}
			else
			{
				b4_ContactEvent ev;
				ev.m_bodyA = wc.bodyA;
				ev.m_bodyB = wc.bodyB;
				ev.m_maxNormalImpulse = maxImp;
				ev.m_approachSpeed = maxImp;
				ev.m_point = b4_cuMakeFloat4(wc.anchorA[0].x, wc.anchorA[0].y, wc.anchorA[0].z, 0.f);
				ev.m_normal = b4_cuMakeFloat4(wc.normal.x, wc.normal.y, wc.normal.z, 0.f);
				curPairs[key] = ev;
			}
		}
	}

	for (const auto& kv : curPairs)
	{
		if (!d.m_prevContactPairs.find(kv.key))
			d.m_contactBeginEventsHost.push_back(kv.value);
		else
			d.m_contactPersistEventsHost.push_back(kv.value);
		if (kv.value.m_maxNormalImpulse >= d.m_hitSpeedThreshold && d.m_hitSpeedThreshold > 0.f)
			d.m_contactHitEventsHost.push_back(kv.value);
	}
	for (const auto& kv : d.m_prevContactPairs)
	{
		if (!curPairs.find(kv.key))
			d.m_contactEndEventsHost.push_back(kv.value);
	}
	d.m_prevContactPairs = curPairs;
}

int b4_GpuRigidBodyPipelineCUDA::createSoftDistanceConstraint(int bodyA, int bodyB, const float* pivotInA,
															  const float* pivotInB, float restLength, float minLength,
															  float maxLength, bool enableLimit, float springHertz,
															  float springDampingRatio, float breakingThreshold)
{
	int uid = createPoint2PointConstraint(bodyA, bodyB, pivotInA, pivotInB, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return -1;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	c.m_constraintType = B4_GPU_SOFT_DISTANCE_CONSTRAINT_TYPE;
	c.m_limit.setValue(minLength, maxLength, restLength);
	c.m_spring.setValue(springHertz, springDampingRatio, 0.f);
	if (enableLimit)
		c.m_flags |= B4_CONSTRAINT_FLAG_LIMIT;
	if (springHertz > 0.f)
		c.m_flags |= B4_CONSTRAINT_FLAG_SPRING;
	m_data->m_constraintsDirty = true;
	return uid;
}

int b4_GpuRigidBodyPipelineCUDA::createD6Constraint(int bodyA, int bodyB, const float* pivotInA, const float* pivotInB,
													const float* frameInA, unsigned int dofMask,
													float breakingThreshold)
{
	int uid = createPoint2PointConstraint(bodyA, bodyB, pivotInA, pivotInB, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return -1;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	c.m_constraintType = B4_GPU_D6_CONSTRAINT_TYPE;
	const b4_RigidBodyData* bodies = m_data->m_narrowphase->getBodiesCpu();
	c.m_relTargetAB = bodies[bodyA].m_quat.inverse() * bodies[bodyB].m_quat;
	if (frameInA)
		c.m_frameInA.setValue(frameInA[0], frameInA[1], frameInA[2], frameInA[3]);
	else
		c.m_frameInA.setValue(0.f, 0.f, 0.f, 1.f);
	c.m_limit.setValue(0.f, 0.f, 0.f);
	c.m_limit.setW((float)dofMask);
	c.m_spring.setValue(0.f, 0.f, 0.f);
	c.m_spring.setW(0.f);
	m_data->m_constraintsDirty = true;
	return uid;
}

int b4_GpuRigidBodyPipelineCUDA::createMotionLockConstraint(int bodyA, int bodyB, const float* pivotInA,
															const float* pivotInB, const float* frameInA,
															unsigned int lockMask, float breakingThreshold)
{
	return createD6Constraint(bodyA, bodyB, pivotInA, pivotInB, frameInA, lockMask & 0x3Fu, breakingThreshold);
}

int b4_GpuRigidBodyPipelineCUDA::createMotorConstraint(int bodyA, int bodyB, const float* pivotInA,
													   const float* pivotInB, float linearHertz,
													   float linearDampingRatio, float maxForce, float angularHertz,
													   float angularDampingRatio, float maxTorque,
													   float breakingThreshold)
{
	unsigned int dofMask = 0u;
	if (maxForce > 0.f)
		dofMask |= 0x07u;
	if (maxTorque > 0.f)
		dofMask |= 0x38u;
	int uid = createD6Constraint(bodyA, bodyB, pivotInA, pivotInB, nullptr, dofMask, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return -1;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	c.m_flags |= B4_CONSTRAINT_FLAG_MOTOR;
	c.m_spring.setValue(linearHertz, linearDampingRatio, angularHertz);
	c.m_spring.setW(angularDampingRatio);
	c.m_motor.setValue(maxForce, 0.f, 0.f);
	c.m_motor.setW(maxTorque);
	m_data->m_constraintsDirty = true;
	return uid;
}

int b4_GpuRigidBodyPipelineCUDA::createWheelConstraint(int bodyA, int bodyB, const float* pivotInA,
													   const float* pivotInB, const float* frameInA,
													   const float* suspAxisA, const float* spinAxisB,
													   float lowerLimit, float upperLimit, float springHertz,
													   float springDampingRatio, float breakingThreshold)
{
	// Lock 2 perpendicular translations (X, Z in frameA, leaving Y free for suspension) + 2 perpendicular rotations (X, Y, leaving Z spin free)
	unsigned int dofMask = (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 6) | (1u << 7);
	int uid = createD6Constraint(bodyA, bodyB, pivotInA, pivotInB, frameInA, dofMask, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return -1;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	c.m_axisInA.setValue(suspAxisA[0], suspAxisA[1], suspAxisA[2]);
	c.m_axisInA.normalize();
	c.m_axisInB.setValue(spinAxisB[0], spinAxisB[1], spinAxisB[2]);
	c.m_axisInB.normalize();
	c.m_limit.setValue(lowerLimit, upperLimit, 0.f);
	c.m_limit.setW((float)dofMask);
	c.m_spring.setValue(springHertz, springDampingRatio, 0.f);
	c.m_spring.setW(0.f);
	if (lowerLimit <= upperLimit)
		c.m_flags |= B4_CONSTRAINT_FLAG_LIMIT;
	if (springHertz > 0.f)
		c.m_flags |= B4_CONSTRAINT_FLAG_SPRING;
	m_data->m_constraintsDirty = true;
	return uid;
}

bool b4_GpuRigidBodyPipelineCUDA::setHingeLimits(int uid, float lowerAngle, float upperAngle, bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_HINGE_CONSTRAINT_TYPE)
		return false;
	c.m_limit.setX(lowerAngle);
	c.m_limit.setY(upperAngle);
	if (enabled)
		c.m_flags |= B4_CONSTRAINT_FLAG_LIMIT;
	else
		c.m_flags &= ~B4_CONSTRAINT_FLAG_LIMIT;
	m_data->m_constraintsDirty = true;
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setHingeSpring(int uid, float hertz, float dampingRatio, float targetAngle, bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_HINGE_CONSTRAINT_TYPE)
		return false;
	c.m_limit.setZ(targetAngle);
	c.m_spring.setX(hertz);
	c.m_spring.setY(dampingRatio);
	if (enabled && hertz > 0.f)
		c.m_flags |= B4_CONSTRAINT_FLAG_SPRING;
	else
		c.m_flags &= ~B4_CONSTRAINT_FLAG_SPRING;
	m_data->m_constraintsDirty = true;
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setSliderLimits(int uid, float lowerTranslation, float upperTranslation, bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_SLIDER_CONSTRAINT_TYPE)
		return false;
	c.m_limit.setX(lowerTranslation);
	c.m_limit.setY(upperTranslation);
	if (enabled)
		c.m_flags |= B4_CONSTRAINT_FLAG_LIMIT;
	else
		c.m_flags &= ~B4_CONSTRAINT_FLAG_LIMIT;
	m_data->m_constraintsDirty = true;
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setSliderSpring(int uid, float hertz, float dampingRatio, float targetTranslation,
												  bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_SLIDER_CONSTRAINT_TYPE)
		return false;
	c.m_limit.setZ(targetTranslation);
	c.m_spring.setX(hertz);
	c.m_spring.setY(dampingRatio);
	if (enabled && hertz > 0.f)
		c.m_flags |= B4_CONSTRAINT_FLAG_SPRING;
	else
		c.m_flags &= ~B4_CONSTRAINT_FLAG_SPRING;
	m_data->m_constraintsDirty = true;
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setSphericalLimits(int uid, const float* axisInA, const float* axisInB,
													 float swingConeAngle, float twistLower, float twistUpper,
													 bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_POINT2POINT_CONSTRAINT_TYPE)
		return false;
	const b4_RigidBodyData* bodies = m_data->m_narrowphase->getBodiesCpu();
	c.m_relTargetAB = bodies[c.m_rbA].m_quat.inverse() * bodies[c.m_rbB].m_quat;
	if (axisInA)
	{
		c.m_axisInA.setValue(axisInA[0], axisInA[1], axisInA[2]);
		c.m_axisInA.normalize();
	}
	if (axisInB)
	{
		c.m_axisInB.setValue(axisInB[0], axisInB[1], axisInB[2]);
		c.m_axisInB.normalize();
	}
	c.m_limit.setValue(swingConeAngle, twistLower, twistUpper);
	if (enabled)
		c.m_flags |= B4_CONSTRAINT_FLAG_LIMIT;
	else
		c.m_flags &= ~B4_CONSTRAINT_FLAG_LIMIT;
	m_data->m_constraintsDirty = true;
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setSphericalSpring(int uid, float hertz, float dampingRatio, bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_POINT2POINT_CONSTRAINT_TYPE)
		return false;
	const b4_RigidBodyData* bodies = m_data->m_narrowphase->getBodiesCpu();
	c.m_relTargetAB = bodies[c.m_rbA].m_quat.inverse() * bodies[c.m_rbB].m_quat;
	c.m_spring.setX(hertz);
	c.m_spring.setY(dampingRatio);
	if (enabled && hertz > 0.f)
		c.m_flags |= B4_CONSTRAINT_FLAG_SPRING;
	else
		c.m_flags &= ~B4_CONSTRAINT_FLAG_SPRING;
	m_data->m_constraintsDirty = true;
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setWheelMotor(int uid, float targetSpeed, float maxTorque, bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_D6_CONSTRAINT_TYPE)
		return false;
	c.m_motor.setY(targetSpeed);
	c.m_motor.setW(enabled ? maxTorque : 0.f);
	m_data->m_constraintsDirty = true;
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::setMotorTarget(int uid, const float* pivotInA, const float* relTargetAB)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (pivotInA)
		c.m_pivotInA = comPivot(*m_data, c.m_rbA, pivotInA);
	if (relTargetAB)
		c.m_relTargetAB.setValue(relTargetAB[0], relTargetAB[1], relTargetAB[2], relTargetAB[3]);
	m_data->m_constraintsDirty = true;
	return true;
}

b4_GpuBroadphaseInterfaceCUDA* b4_GpuRigidBodyPipelineCUDA::getBroadphase() { return m_data->m_broadphaseSap; }

bool b4_GpuRigidBodyPipelineCUDA::setSphericalMotor(int uid, const float* targetAngVelLocal, float maxTorque,
													bool enabled)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_POINT2POINT_CONSTRAINT_TYPE)
		return false;
	if (targetAngVelLocal)
		c.m_motor.setValue(targetAngVelLocal[0], targetAngVelLocal[1], targetAngVelLocal[2]);
	else
		c.m_motor.setValue(0.f, 0.f, 0.f);
	c.m_motor.setW(enabled ? maxTorque : 0.f);
	if (enabled && maxTorque > 0.f)
		c.m_flags |= B4_CONSTRAINT_FLAG_MOTOR;
	else
		c.m_flags &= ~B4_CONSTRAINT_FLAG_MOTOR;
	m_data->m_constraintsDirty = true;
	return true;
}

int b4_GpuRigidBodyPipelineCUDA::createParallelConstraint(int bodyA, int bodyB, const float* relTargetAB, float hertz,
														  float dampingRatio, float maxTorque, float breakingThreshold)
{
	const float zero[3] = {0.f, 0.f, 0.f};
	const float idQ[4] = {0.f, 0.f, 0.f, 1.f};
	int uid = createD6Constraint(bodyA, bodyB, zero, zero, idQ, 0x38u, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (idx)
	{
		b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
		if (relTargetAB)
			c.m_relTargetAB.setValue(relTargetAB[0], relTargetAB[1], relTargetAB[2], relTargetAB[3]);
		c.m_spring.setZ(hertz);
		c.m_spring.setW(dampingRatio);
		if (maxTorque > 0.f)
		{
			c.m_flags |= B4_CONSTRAINT_FLAG_MOTOR;
			c.m_motor.setValue(0.f, 0.f, 0.f);
			c.m_motor.setW(maxTorque);
		}
		m_data->m_constraintsDirty = true;
	}
	return uid;
}

bool b4_GpuRigidBodyPipelineCUDA::setParallelTarget(int uid, const float* relTargetAB)
{
	return setMotorTarget(uid, nullptr, relTargetAB);
}

int b4_GpuRigidBodyPipelineCUDA::createParallelAxisConstraint(int bodyA, int bodyB, const float* frameInA,
															  const float* relTargetAB, float hertz, float dampingRatio,
															  float maxTorque, float breakingThreshold)
{
	const float zero[3] = {0.f, 0.f, 0.f};
	const float idQ[4] = {0.f, 0.f, 0.f, 1.f};
	// D6 dof bits 3, 4: rotations about frameInA's X and Y
	int uid = createD6Constraint(bodyA, bodyB, zero, zero, frameInA ? frameInA : idQ, 0x18u, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (idx)
	{
		b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
		if (relTargetAB)
			c.m_relTargetAB.setValue(relTargetAB[0], relTargetAB[1], relTargetAB[2], relTargetAB[3]);
		c.m_spring.setZ(hertz > 0.f ? hertz : 0.f);
		c.m_spring.setW(dampingRatio);
		if (maxTorque > 0.f)
		{
			c.m_flags |= B4_CONSTRAINT_FLAG_MOTOR;
			c.m_motor.setValue(0.f, 0.f, 0.f);
			c.m_motor.setW(maxTorque);
		}
		m_data->m_constraintsDirty = true;
	}
	return uid;
}

b4_BodyHandle b4_GpuRigidBodyPipelineCUDA::createBodyHandle(float mass, const float* position, const float* orientation,
															int collidableIndex, int userIndex)
{
	auto& d = *m_data;
	b4_BodyHandle handle;
	int slot = -1;
	if (!d.m_freeBodySlots.empty())
	{
		slot = d.m_freeBodySlots.back();
		d.m_freeBodySlots.pop_back();
		d.m_narrowphase->readbackAllBodiesToCpu();
		readbackInertiasToCpu(d);  // (the full upload below also writes every inertia)
		b4_AlignedObjectArray<b4_RigidBodyData>& bodiesCpu = *d.m_narrowphase->getInternalData()->m_bodyBufferCPU;
		b4_AlignedObjectArray<b4_InertiaData>& inertiasCpu = *d.m_narrowphase->getInternalData()->m_inertiaBufferCPU;
		if (slot >= 0 && slot < bodiesCpu.size())
		{
			b4_RigidBodyData& b = bodiesCpu[slot];
			b.m_pos = b4_MakeFloat4(position[0], position[1], position[2], 0.f);
			b.m_quat = b4_Quaternion(orientation[0], orientation[1], orientation[2], orientation[3]);
			b.m_linVel = b4_MakeFloat4(0.f, 0.f, 0.f, 0.f);
			b.m_angVel = b4_MakeFloat4(0.f, 0.f, 0.f, 0.f);
			b.m_collidableIdx = collidableIndex;
			b.m_invMass = mass > 0.f ? (1.f / mass) : 0.f;
			b.m_frictionCoeff = 0.6f;
			b.m_restituitionCoeff = 0.f;

			b4_InertiaData inertia;
			inertia.m_initInvInertia.setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
			if (mass > 0.f)
			{
				const float invI = 1.f / (mass * 0.4f);
				inertia.m_initInvInertia.setValue(invI, 0.f, 0.f, 0.f, invI, 0.f, 0.f, 0.f, invI);
			}
			inertia.m_invInertiaWorld = inertia.m_initInvInertia;
			if (slot < inertiasCpu.size())
				inertiasCpu[slot] = inertia;

			if ((int)d.m_bodyPropsHost.size() > slot)
			{
				d.m_bodyPropsHost[(size_t)slot] = defaultBodyProperties();
				d.m_bodyPropsDirty = true;
			}
			d.m_narrowphase->writeAllBodiesToGpu();
			if (d.m_activeBodies)
				d.m_activeBodies->invalidate();
			if (d.m_raycaster)
				d.m_raycaster->invalidateBvh();
		}
	}
	else
	{
		d.m_narrowphase->readbackAllBodiesToCpu();
		readbackInertiasToCpu(d);  // (the full upload below also writes every inertia)
		slot = registerPhysicsInstance(mass, position, orientation, collidableIndex, userIndex, false);
		if (slot >= 0)
		{
			d.m_narrowphase->writeAllBodiesToGpu();
			d.m_broadphaseSap->writeAabbsToGpu();
			if (d.m_activeBodies)
				d.m_activeBodies->invalidate();
			if (d.m_raycaster)
				d.m_raycaster->invalidateBvh();
		}
	}
	if (slot < 0)
		return handle;
	if ((int)d.m_bodyGenerations.size() <= slot)
	{
		const size_t oldSz = d.m_bodyGenerations.size();
		d.m_bodyGenerations.resize((size_t)slot + 1);
		for (size_t i = oldSz; i < d.m_bodyGenerations.size(); ++i)
			d.m_bodyGenerations[i] = 1u;
	}
	handle.m_slot = (unsigned int)slot;
	handle.m_generation = d.m_bodyGenerations[(size_t)slot];
	return handle;
}

bool b4_GpuRigidBodyPipelineCUDA::removeBody(int bodyIndex)
{
	auto& d = *m_data;
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	if (bodyIndex < 0 || bodyIndex >= numBodies)
		return false;

	ensureBodyPropsHost(m_data, numBodies);
	if ((d.m_bodyPropsHost[(size_t)bodyIndex].m_flags & B4_BODY_FLAG_DELETED) != 0u)
		return false;

	// Madrona-style tombstone: mark deleted+disabled, zero velocities/invMass, collapse AABB,
	// disable incident constraints, bump generation, push slot onto free-list.
	d.m_bodyPropsHost[(size_t)bodyIndex].m_flags |= (B4_BODY_FLAG_DELETED | B4_BODY_FLAG_DISABLED);
	d.m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~B4_BODY_FLAG_KINEMATIC;
	d.m_bodyPropsDirty = true;
	d.m_hasSolverBodyProps = true;

	d.m_narrowphase->readbackAllBodiesToCpu();
	b4_AlignedObjectArray<b4_RigidBodyData>& bodiesCpu = *d.m_narrowphase->getInternalData()->m_bodyBufferCPU;
	b4_AlignedObjectArray<b4_InertiaData>& inertiasCpu = *d.m_narrowphase->getInternalData()->m_inertiaBufferCPU;
	bodiesCpu[bodyIndex].m_invMass = 0.f;
	bodiesCpu[bodyIndex].m_linVel = b4_MakeFloat4(0.f, 0.f, 0.f, 0.f);
	bodiesCpu[bodyIndex].m_angVel = b4_MakeFloat4(0.f, 0.f, 0.f, 0.f);
	bodiesCpu[bodyIndex].m_pos = b4_MakeFloat4(1e6f, -1e6f, 1e6f, 0.f);
	if (bodyIndex < inertiasCpu.size())
	{
		inertiasCpu[bodyIndex].m_initInvInertia.setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
		inertiasCpu[bodyIndex].m_invInertiaWorld.setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
	}
	//	(this body only: a full upload would also rewrite every other body's inertia with the host copy)
	writeOneBodyToGpu(d, bodyIndex);
	writeOneInertiaToGpu(d, bodyIndex);

	// Disable any constraints referencing this slot
	for (int i = 0; i < d.m_cpuConstraints.size(); ++i)
	{
		if (d.m_cpuConstraints[i].m_rbA == bodyIndex || d.m_cpuConstraints[i].m_rbB == bodyIndex)
		{
			d.m_cpuConstraints[i].m_flags = 0;
			d.m_constraintsDirty = true;
		}
	}

	// Invalidate warm-start cache for this body slot
	b4_CudaArray<int> clearFlags(d.m_stream);
	b4_AlignedObjectArray<int> hostFlags;
	hostFlags.resize(numBodies, 0);
	hostFlags[bodyIndex] = 1;
	clearFlags.copyFromHost(hostFlags);
	d.m_solver2->clearBodyWarm(clearFlags.getDeviceBuffer(), numBodies);

	if ((int)d.m_bodyGenerations.size() <= bodyIndex)
	{
		const size_t oldSz = d.m_bodyGenerations.size();
		d.m_bodyGenerations.resize((size_t)bodyIndex + 1);
		for (size_t i = oldSz; i < d.m_bodyGenerations.size(); ++i)
			d.m_bodyGenerations[i] = 1u;
	}
	d.m_bodyGenerations[(size_t)bodyIndex] += 1u;
	d.m_freeBodySlots.push_back(bodyIndex);
	if (d.m_activeBodies)
		d.m_activeBodies->invalidate();
	if (d.m_raycaster)
		d.m_raycaster->invalidateBvh();
	return true;
}

bool b4_GpuRigidBodyPipelineCUDA::removeBodyHandle(b4_BodyHandle handle)
{
	if (!isBodyValid(handle))
		return false;
	return removeBody((int)handle.m_slot);
}

bool b4_GpuRigidBodyPipelineCUDA::isBodyValid(b4_BodyHandle handle) const
{
	if (!handle.isValid())
		return false;
	const int slot = (int)handle.m_slot;
	if (slot < 0 || slot >= m_data->m_narrowphase->getNumRigidBodies())
		return false;
	if ((int)m_data->m_bodyGenerations.size() > slot && m_data->m_bodyGenerations[(size_t)slot] != handle.m_generation)
		return false;
	if ((int)m_data->m_bodyPropsHost.size() > slot &&
		(m_data->m_bodyPropsHost[(size_t)slot].m_flags & B4_BODY_FLAG_DELETED) != 0u)
		return false;
	return true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyMotionType(int bodyIndex, b4_BodyMotionType motionType, float massIfDynamic)
{
	auto& d = *m_data;
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	if (bodyIndex < 0 || bodyIndex >= numBodies)
		return;

	ensureBodyPropsHost(m_data, numBodies);
	if ((int)d.m_savedDynamicMass.size() < numBodies)
	{
		const size_t oldSz = d.m_savedDynamicMass.size();
		d.m_savedDynamicMass.resize((size_t)numBodies);
		d.m_savedLocalInvInertia.resize((size_t)numBodies);
		for (size_t i = oldSz; i < (size_t)numBodies; ++i)
		{
			d.m_savedDynamicMass[i] = 0.f;
			d.m_savedLocalInvInertia[i].setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
		}
	}

	d.m_narrowphase->readbackAllBodiesToCpu();
	b4_AlignedObjectArray<b4_RigidBodyData>& bodiesCpu = *d.m_narrowphase->getInternalData()->m_bodyBufferCPU;
	b4_AlignedObjectArray<b4_InertiaData>& inertiasCpu = *d.m_narrowphase->getInternalData()->m_inertiaBufferCPU;
	b4_RigidBodyData& body = bodiesCpu[bodyIndex];

	// Cache original dynamic mass/inertia if currently dynamic
	if (body.m_invMass > 0.f)
	{
		d.m_savedDynamicMass[(size_t)bodyIndex] = 1.f / body.m_invMass;
		if (bodyIndex < inertiasCpu.size())
			d.m_savedLocalInvInertia[(size_t)bodyIndex] = inertiasCpu[bodyIndex].m_initInvInertia;
	}

	if (motionType == B4_BODY_STATIC)
	{
		body.m_invMass = 0.f;
		body.m_linVel = b4_MakeFloat4(0.f, 0.f, 0.f, 0.f);
		body.m_angVel = b4_MakeFloat4(0.f, 0.f, 0.f, 0.f);
		if (bodyIndex < inertiasCpu.size())
		{
			inertiasCpu[bodyIndex].m_initInvInertia.setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
			inertiasCpu[bodyIndex].m_invInertiaWorld.setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
		}
		d.m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~(B4_BODY_FLAG_KINEMATIC | B4_BODY_FLAG_SLEEPING);
	}
	else if (motionType == B4_BODY_KINEMATIC)
	{
		body.m_invMass = 0.f;
		if (bodyIndex < inertiasCpu.size())
		{
			inertiasCpu[bodyIndex].m_initInvInertia.setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
			inertiasCpu[bodyIndex].m_invInertiaWorld.setValue(0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
		}
		d.m_bodyPropsHost[(size_t)bodyIndex].m_flags |= B4_BODY_FLAG_KINEMATIC;
		d.m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~B4_BODY_FLAG_SLEEPING;
		d.m_hasSolverBodyProps = true;
	}
	else  // B4_BODY_DYNAMIC
	{
		float useMass = massIfDynamic > 0.f ? massIfDynamic : d.m_savedDynamicMass[(size_t)bodyIndex];
		if (useMass <= 0.f)
			useMass = 1.f;
		body.m_invMass = 1.f / useMass;
		if (bodyIndex < inertiasCpu.size())
		{
			const b4_Matrix3x3& savedI = d.m_savedLocalInvInertia[(size_t)bodyIndex];
			if (savedI[0][0] > 0.f || savedI[1][1] > 0.f || savedI[2][2] > 0.f)
			{
				inertiasCpu[bodyIndex].m_initInvInertia = savedI;
			}
			else
			{
				const float invI = 1.f / (useMass * 0.4f);
				inertiasCpu[bodyIndex].m_initInvInertia.setValue(invI, 0.f, 0.f, 0.f, invI, 0.f, 0.f, 0.f, invI);
			}
			inertiasCpu[bodyIndex].m_invInertiaWorld = inertiasCpu[bodyIndex].m_initInvInertia;
		}
		d.m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~(B4_BODY_FLAG_KINEMATIC | B4_BODY_FLAG_SLEEPING);
	}

	d.m_bodyPropsDirty = true;
	//	(this body only: a full upload would also rewrite every other body's inertia with the host copy)
	writeOneBodyToGpu(d, bodyIndex);
	writeOneInertiaToGpu(d, bodyIndex);
	if (d.m_activeBodies)
		d.m_activeBodies->invalidate();
	if (d.m_raycaster)
		d.m_raycaster->invalidateBvh();
}

void b4_GpuRigidBodyPipelineCUDA::setBodyShape(int bodyIndex, int newCollidableIndex)
{
	auto& d = *m_data;
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	if (bodyIndex < 0 || bodyIndex >= numBodies || newCollidableIndex < 0)
		return;
	d.m_narrowphase->readbackAllBodiesToCpu();
	b4_AlignedObjectArray<b4_RigidBodyData>& bodiesCpu = *d.m_narrowphase->getInternalData()->m_bodyBufferCPU;
	bodiesCpu[bodyIndex].m_collidableIdx = newCollidableIndex;
	writeOneBodyToGpu(d, bodyIndex);
	if (d.m_activeBodies)
		d.m_activeBodies->invalidate();
	if (d.m_raycaster)
		d.m_raycaster->invalidateBvh();
}

void b4_GpuRigidBodyPipelineCUDA::queueBodyMutation(const b4_BodyMutationCmd& cmd)
{
	m_data->m_pendingMutations.push_back(cmd);
}

void b4_GpuRigidBodyPipelineCUDA::flushBodyMutations()
{
	auto& d = *m_data;
	if (d.m_pendingMutations.empty())
		return;
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	bool bodiesTouched = false;
	for (size_t i = 0; i < d.m_pendingMutations.size(); ++i)
	{
		const b4_BodyMutationCmd& c = d.m_pendingMutations[i];
		if (c.m_bodyIndex < 0 || c.m_bodyIndex >= numBodies)
			continue;
		if (c.m_mask & B4_MUTATE_MOTION_TYPE)
			setBodyMotionType(c.m_bodyIndex, (b4_BodyMotionType)c.m_motionType, c.m_mass);
		if (c.m_mask & B4_MUTATE_SHAPE)
			setBodyShape(c.m_bodyIndex, c.m_collidableIndex);
		if (c.m_mask & B4_MUTATE_ENABLED)
			setBodyEnabled(c.m_bodyIndex, c.m_enabled != 0);
		if (c.m_mask & (B4_MUTATE_POSE | B4_MUTATE_VELOCITY))
		{
			if (!bodiesTouched)
			{
				d.m_narrowphase->readbackAllBodiesToCpu();
				bodiesTouched = true;
			}
			b4_RigidBodyData& b = d.m_narrowphase->getInternalData()->m_bodyBufferCPU->at(c.m_bodyIndex);
			if (c.m_mask & B4_MUTATE_POSE)
			{
				b.m_pos = b4_MakeFloat4(c.m_pos.x, c.m_pos.y, c.m_pos.z, 0.f);
				b.m_quat = b4_Quaternion(c.m_quat.x, c.m_quat.y, c.m_quat.z, c.m_quat.w);
			}
			if (c.m_mask & B4_MUTATE_VELOCITY)
			{
				b.m_linVel = b4_MakeFloat4(c.m_linVel.x, c.m_linVel.y, c.m_linVel.z, 0.f);
				b.m_angVel = b4_MakeFloat4(c.m_angVel.x, c.m_angVel.y, c.m_angVel.z, 0.f);
			}
			writeOneBodyToGpu(d, c.m_bodyIndex);
		}
	}
	if (bodiesTouched && d.m_raycaster)
		d.m_raycaster->invalidateBvh();
	d.m_pendingMutations.clear();
}

void b4_GpuRigidBodyPipelineCUDA::setBodyTriangleTangentVelocities(int bodyIndex, const b4_Vector3* triTangents,
																   int numTriangles)
{
	auto& d = *m_data;
	if (bodyIndex < 0 || !triTangents || numTriangles <= 0)
		return;
	const int reqSize = bodyIndex + 1;
	if ((int)d.m_bodyTriTangentOffsetsHost.size() < reqSize)
	{
		const size_t oldSz = d.m_bodyTriTangentOffsetsHost.size();
		d.m_bodyTriTangentOffsetsHost.resize((size_t)reqSize);
		d.m_bodyTriTangentCountsHost.resize((size_t)reqSize);
		for (size_t i = oldSz; i < (size_t)reqSize; ++i)
		{
			d.m_bodyTriTangentOffsetsHost[i] = -1;
			d.m_bodyTriTangentCountsHost[i] = 0;
		}
	}
	const int startOff = (int)d.m_triTangentVelsHost.size();
	d.m_triTangentVelsHost.resize((size_t)(startOff + numTriangles));
	for (int t = 0; t < numTriangles; ++t)
	{
		d.m_triTangentVelsHost[(size_t)(startOff + t)] =
			b4_cuMakeFloat4(triTangents[t].x, triTangents[t].y, triTangents[t].z, 0.f);
	}
	d.m_bodyTriTangentOffsetsHost[(size_t)bodyIndex] = startOff;
	d.m_bodyTriTangentCountsHost[(size_t)bodyIndex] = numTriangles;
	d.m_triTangentDirty = true;
}

void b4_GpuRigidBodyPipelineCUDA::setBodyBullet(int bodyIndex, bool isBullet, float ccdMotionThreshold)
{
	auto& d = *m_data;
	if (bodyIndex < 0)
		return;
	ensureBodyPropsHost(m_data, bodyIndex + 1);
	if (isBullet)
		d.m_bodyPropsHost[(size_t)bodyIndex].m_flags |= B4_BODY_FLAG_BULLET;
	else
		d.m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~B4_BODY_FLAG_BULLET;
	d.m_bodyPropsDirty = true;

	for (size_t i = 0; i < d.m_bulletBodies.size(); ++i)
	{
		if (d.m_bulletBodies[i] == bodyIndex)
		{
			if (!isBullet)
			{
				d.m_bulletBodies[i] = d.m_bulletBodies.back();
				d.m_bulletThresholds[i] = d.m_bulletThresholds.back();
				d.m_bulletBodies.pop_back();
				d.m_bulletThresholds.pop_back();
			}
			else
			{
				d.m_bulletThresholds[i] = ccdMotionThreshold;
			}
			return;
		}
	}
	if (isBullet)
	{
		d.m_bulletBodies.push_back(bodyIndex);
		d.m_bulletThresholds.push_back(ccdMotionThreshold);
	}
}

namespace
{
//	CCD pre-pass targets: static and kinematic bodies only (Box3D's continuous: dynamic vs static). Dynamic-vs-dynamic
//	impacts are left to speculative contacts; sweeping against them stalled jointed chains (ragdolls) on their own
//	neighbours.
bool ccdTargetFilter(int bodyIndex, void* user)
{
	const b4_AlignedObjectArray<b4_RigidBodyData>* bodies = static_cast<const b4_AlignedObjectArray<b4_RigidBodyData>*>(user);
	return bodyIndex >= 0 && bodyIndex < bodies->size() && (*bodies)[bodyIndex].m_invMass == 0.f;
}
}  // namespace

void b4_GpuRigidBodyPipelineCUDA::runSweptCcdPrePass(float deltaTime)
{
	auto& d = *m_data;
	if (d.m_bulletBodies.empty() || deltaTime <= 0.f)
		return;
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	//	One query snapshot for all bullets (it reads the bodies back once): per-query readbacks were O(N) each and
	//	overwrote the positions/velocities of bullets this loop had already advanced in the host copy.
	//	(everything queued so far - the previous step, body-property uploads - must have landed before the host copy
	//	is read, edited and written back whole)
	B4_CUDA_CHECK(cudaStreamSynchronize(d.m_stream));
	b4_SpatialQueryBatch ccdSnapshot(*this);
	//	The CCD sweeps' cast: the GJK ray cast (query/shape_cast.h), or the conservative-advancement GJK + EPA sweep
	//	for A/B runs. Env B4_CCD_CAST=gjk|legacy; unset, the spatial queries' default (B4_SQ_CAST).
	{
		static int ccdCast = -1;
		if (ccdCast < 0)
		{
			const char* e = getenv("B4_CCD_CAST");
			ccdCast = !e ? b4_SpatialQuery::getDefaultCastMethod()
						 : ((strcmp(e, "legacy") == 0 || strcmp(e, "1") == 0) ? B4_SQ_CAST_LEGACY : B4_SQ_CAST_GJK);
		}
		ccdSnapshot.m_castMethod = ccdCast;
	}
	b4_AlignedObjectArray<b4_RigidBodyData>& bodiesCpu = *d.m_narrowphase->getInternalData()->m_bodyBufferCPU;
	const b4_Collidable* cols = d.m_narrowphase->getCollidablesCpu();
	const int numCols = d.m_narrowphase->getInternalData()->m_collidablesCPU.size();
	const b4_GpuNarrowPhaseInternalDataCUDA* np = d.m_narrowphase->getInternalData();

	bool modified = false;
	for (size_t bi = 0; bi < d.m_bulletBodies.size(); ++bi)
	{
		const int idx = d.m_bulletBodies[bi];
		if (idx < 0 || idx >= numBodies)
			continue;
		b4_RigidBodyData& b = bodiesCpu[idx];
		if (b.m_invMass <= 0.f || b.m_collidableIdx < 0 || b.m_collidableIdx >= numCols)
			continue;
		const b4_Vector3 vel = b4_MakeVector3(b.m_linVel.x, b.m_linVel.y, b.m_linVel.z);
		const b4_Vector3 disp = vel * deltaTime;
		const float speedDist = disp.length();

		const b4_Collidable& col = cols[b.m_collidableIdx];
		float sweepR = 0.05f;
		if (col.m_shapeType == B4_CU_SHAPE_SPHERE || col.m_shapeType == B4_CU_SHAPE_CAPSULE)
			sweepR = col.m_radius;
		else if (col.m_shapeType == B4_CU_SHAPE_CONVEX_HULL || col.m_shapeType == SHAPE_COMPOUND_OF_CONVEX_HULLS)
		{
			//	the sphere swept is about the shape's inner one: half its smallest local extent (from the local AABB;
			//	b4_ConvexPolyhedronData::m_extents is not computed for every hull, so it is not used)
			const b4_Aabb local = m_data->m_narrowphase->getLocalSpaceAabb(b.m_collidableIdx);
			const float ex = local.m_max[0] - local.m_min[0], ey = local.m_max[1] - local.m_min[1],
						ez = local.m_max[2] - local.m_min[2];
			sweepR = fmaxf(0.02f, 0.5f * fminf(ex, fminf(ey, ez)));
		}
		const float thresh = d.m_bulletThresholds[bi] > 0.f ? d.m_bulletThresholds[bi] : (0.5f * sweepR);
		if (speedDist <= thresh)
			continue;

		const b4_Vector3 pos = b4_MakeVector3(b.m_pos.x, b.m_pos.y, b.m_pos.z);
		unsigned int mask = 0xFFFFFFFFu;
		if ((int)d.m_bodyPropsHost.size() > idx)
			mask = d.m_bodyPropsHost[(size_t)idx].m_collisionMask;

		b4_ShapeCastHit hit;
		bool didHit = false;
		if (col.m_shapeType == B4_CU_SHAPE_CONVEX_HULL && col.m_shapeIndex >= 0 &&
			col.m_shapeIndex < np->m_convexPolyhedra.size())
		{
			const b4_ConvexPolyhedronData& poly = np->m_convexPolyhedra[col.m_shapeIndex];
			b4_Array<b4_Vector3> localVerts;
			localVerts.resize((size_t)poly.m_numVertices);
			for (int v = 0; v < poly.m_numVertices; ++v)
			{
				const b4_Float4& fv = np->m_convexVertices[poly.m_vertexOffset + v];
				localVerts[(size_t)v] = b4_MakeVector3(fv.x, fv.y, fv.z);
			}
			didHit = b4_SpatialQuery::castConvex(*this, localVerts.data(), poly.m_numVertices, pos, b.m_quat, disp,
												 mask, hit, idx, ccdTargetFilter, &bodiesCpu);
		}
		else
		{
			didHit = b4_SpatialQuery::castSphere(*this, pos, disp, sweepR, mask, hit, idx, ccdTargetFilter, &bodiesCpu);
		}

		static const bool debugCcd = getenv("B4_DEBUG_CCD") != nullptr;
		if (debugCcd && didHit)
			b4_Printf("ccd body %d speedDist %.3f thresh %.3f hit body %d frac %.3f n (%.2f %.2f %.2f) pos (%.3f %.3f %.3f) v (%.2f %.2f %.2f)\n",
					  idx, speedDist, thresh, hit.m_bodyIndex, hit.m_fraction, hit.m_normal.x, hit.m_normal.y, hit.m_normal.z,
					  pos.x, pos.y, pos.z, vel.x, vel.y, vel.z);
		if (didHit && hit.m_fraction > 0.f && hit.m_fraction < 1.f)
		{
			// Advance bullet safely to slightly before TOI and clamp velocity into the surface so
			// the contact solver resolves the impact cleanly with zero tunneling!
			const float safeT = fmaxf(0.f, hit.m_fraction - 0.02f);
			const b4_Vector3 newPos = pos + disp * safeT;
			b.m_pos = b4_MakeFloat4(newPos.x, newPos.y, newPos.z, 0.f);
			const float vn = vel.dot(hit.m_normal);
			if (vn < 0.f)
			{
				const float rest = fmaxf(b.m_restituitionCoeff,
										 (hit.m_bodyIndex >= 0 && hit.m_bodyIndex < numBodies)
											 ? bodiesCpu[hit.m_bodyIndex].m_restituitionCoeff
											 : 0.f);
				const b4_Vector3 newVel = vel - hit.m_normal * ((1.f + rest) * vn);
				b.m_linVel = b4_MakeFloat4(newVel.x, newVel.y, newVel.z, 0.f);
			}
			modified = true;
			//	(only this body: re-uploading the whole host copy would also rewrite every other body)
			writeOneBodyToGpu(d, idx);
		}
	}
	if (modified && d.m_raycaster)
		d.m_raycaster->invalidateBvh();
}

void b4_GpuRigidBodyPipelineCUDA::setEnableSleeping(bool enable, float linThreshold, float angThreshold,
													float timeToSleep)
{
	auto& d = *m_data;
	d.m_enableSleeping = enable;
	d.m_sleepLinThreshold = linThreshold;
	d.m_sleepAngThreshold = angThreshold;
	d.m_timeToSleep = timeToSleep;
	if (!enable && !d.m_bodyPropsHost.empty())
	{
		for (size_t i = 0; i < d.m_bodyPropsHost.size(); ++i)
			d.m_bodyPropsHost[i].m_flags &= ~B4_BODY_FLAG_SLEEPING;
		d.m_bodyPropsDirty = true;
	}
}

bool b4_GpuRigidBodyPipelineCUDA::isSleepingEnabled() const { return m_data->m_enableSleeping; }

void b4_GpuRigidBodyPipelineCUDA::wakeBody(int bodyIndex)
{
	auto& d = *m_data;
	if (bodyIndex < 0)
		return;
	if ((int)d.m_sleepTimers.size() > bodyIndex)
		d.m_sleepTimers[(size_t)bodyIndex] = 0.f;
	if ((int)d.m_bodyPropsHost.size() > bodyIndex &&
		(d.m_bodyPropsHost[(size_t)bodyIndex].m_flags & B4_BODY_FLAG_SLEEPING) != 0u)
	{
		d.m_bodyPropsHost[(size_t)bodyIndex].m_flags &= ~B4_BODY_FLAG_SLEEPING;
		d.m_bodyPropsDirty = true;
	}
}

int b4_GpuRigidBodyPipelineCUDA::getAwakeBodyCount() const { return m_data->m_awakeBodyCount; }

void b4_GpuRigidBodyPipelineCUDA::updateSleeping(float deltaTime)
{
	auto& d = *m_data;
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	if (numBodies <= 0 || deltaTime <= 0.f)
		return;
	ensureBodyPropsHost(m_data, numBodies);
	if ((int)d.m_sleepTimers.size() < numBodies)
	{
		const size_t oldSz = d.m_sleepTimers.size();
		d.m_sleepTimers.resize((size_t)numBodies);
		for (size_t i = oldSz; i < (size_t)numBodies; ++i)
			d.m_sleepTimers[i] = 0.f;
	}

	d.m_narrowphase->readbackAllBodiesToCpu();
	const b4_RigidBodyData* bodies = d.m_narrowphase->getBodiesCpu();
	const float linSq = d.m_sleepLinThreshold * d.m_sleepLinThreshold;
	const float angSq = d.m_sleepAngThreshold * d.m_sleepAngThreshold;

	// Wake any sleeping body that is in contact with an awake dynamic body
	const int numContacts = d.m_narrowphase->getNumContactsGpu();
	if (numContacts > 0)
	{
		const b4_Contact4* contacts = d.m_narrowphase->getContactsCPU();
		if (contacts)
		{
			for (int c = 0; c < numContacts; ++c)
			{
				const int a = contacts[c].getBodyA();
				const int b = contacts[c].getBodyB();
				if (a < 0 || a >= numBodies || b < 0 || b >= numBodies)
					continue;
				const bool aDynAwake = (bodies[a].m_invMass > 0.f) &&
									   ((d.m_bodyPropsHost[(size_t)a].m_flags & B4_BODY_FLAG_SLEEPING) == 0u);
				const bool bDynAwake = (bodies[b].m_invMass > 0.f) &&
									   ((d.m_bodyPropsHost[(size_t)b].m_flags & B4_BODY_FLAG_SLEEPING) == 0u);
				if (aDynAwake && (d.m_bodyPropsHost[(size_t)b].m_flags & B4_BODY_FLAG_SLEEPING) != 0u)
				{
					const float lv = bodies[a].m_linVel.x * bodies[a].m_linVel.x +
									 bodies[a].m_linVel.y * bodies[a].m_linVel.y +
									 bodies[a].m_linVel.z * bodies[a].m_linVel.z;
					if (lv > linSq * 4.f)
						wakeBody(b);
				}
				if (bDynAwake && (d.m_bodyPropsHost[(size_t)a].m_flags & B4_BODY_FLAG_SLEEPING) != 0u)
				{
					const float lv = bodies[b].m_linVel.x * bodies[b].m_linVel.x +
									 bodies[b].m_linVel.y * bodies[b].m_linVel.y +
									 bodies[b].m_linVel.z * bodies[b].m_linVel.z;
					if (lv > linSq * 4.f)
						wakeBody(a);
				}
			}
		}
	}

	int awake = 0;
	bool changed = false;
	for (int i = 0; i < numBodies; ++i)
	{
		if (bodies[i].m_invMass <= 0.f)
			continue;
		unsigned int& flags = d.m_bodyPropsHost[(size_t)i].m_flags;
		if ((flags & (B4_BODY_FLAG_DISABLED | B4_BODY_FLAG_DELETED)) != 0u)
			continue;
		const float lvSq = bodies[i].m_linVel.x * bodies[i].m_linVel.x +
						   bodies[i].m_linVel.y * bodies[i].m_linVel.y +
						   bodies[i].m_linVel.z * bodies[i].m_linVel.z;
		const float avSq = bodies[i].m_angVel.x * bodies[i].m_angVel.x +
						   bodies[i].m_angVel.y * bodies[i].m_angVel.y +
						   bodies[i].m_angVel.z * bodies[i].m_angVel.z;
		if (lvSq < linSq && avSq < angSq)
		{
			d.m_sleepTimers[(size_t)i] += deltaTime;
			if (d.m_sleepTimers[(size_t)i] >= d.m_timeToSleep)
			{
				if ((flags & B4_BODY_FLAG_SLEEPING) == 0u)
				{
					flags |= B4_BODY_FLAG_SLEEPING;
					changed = true;
				}
				continue;
			}
		}
		else
		{
			d.m_sleepTimers[(size_t)i] = 0.f;
			if ((flags & B4_BODY_FLAG_SLEEPING) != 0u)
			{
				flags &= ~B4_BODY_FLAG_SLEEPING;
				changed = true;
			}
		}
		++awake;
	}
	d.m_awakeBodyCount = awake;
	if (changed)
	{
		d.m_bodyPropsDirty = true;
		d.m_hasSolverBodyProps = true;
	}
}

void b4_GpuRigidBodyPipelineCUDA::setEnableRestitutionPropagation(bool enable)
{
	b4_GpuPgsContactSolverCUDA::Options opt = m_data->m_solver2->getOptions();
	opt.restitutionPropagation = enable;
	m_data->m_solver2->setOptions(opt);
}

void b4_GpuRigidBodyPipelineCUDA::setWorldOriginOffset(const double origin[3])
{
	if (!origin)
		return;
	m_data->m_worldOriginOffset[0] = origin[0];
	m_data->m_worldOriginOffset[1] = origin[1];
	m_data->m_worldOriginOffset[2] = origin[2];
}

void b4_GpuRigidBodyPipelineCUDA::getWorldOriginOffset(double outOrigin[3]) const
{
	if (!outOrigin)
		return;
	outOrigin[0] = m_data->m_worldOriginOffset[0];
	outOrigin[1] = m_data->m_worldOriginOffset[1];
	outOrigin[2] = m_data->m_worldOriginOffset[2];
}

void b4_GpuRigidBodyPipelineCUDA::shiftWorldOrigin(const double delta[3])
{
	auto& d = *m_data;
	if (!delta)
		return;
	d.m_worldOriginOffset[0] += delta[0];
	d.m_worldOriginOffset[1] += delta[1];
	d.m_worldOriginOffset[2] += delta[2];
	const int numBodies = d.m_narrowphase->getNumRigidBodies();
	if (numBodies <= 0)
		return;
	d.m_narrowphase->readbackAllBodiesToCpu();
	readbackInertiasToCpu(d);  // (the full upload below also writes every inertia)
	b4_AlignedObjectArray<b4_RigidBodyData>& bodiesCpu = *d.m_narrowphase->getInternalData()->m_bodyBufferCPU;
	for (int i = 0; i < numBodies; ++i)
	{
		bodiesCpu[i].m_pos.x -= (float)delta[0];
		bodiesCpu[i].m_pos.y -= (float)delta[1];
		bodiesCpu[i].m_pos.z -= (float)delta[2];
	}
	d.m_narrowphase->writeAllBodiesToGpu();
	if (d.m_activeBodies)
		d.m_activeBodies->invalidate();
	if (d.m_raycaster)
		d.m_raycaster->invalidateBvh();
}

// --- Gear / Rack / multi-axis D6 (PEEL) ---
//	The rows are solved in soft_joint_solver_cuda.cuh (solveSoftCouplingJoint, solveSoftD6Limits).

static bool b4_UnitAxis(const float* axis, b4_Vector3& out)
{
	if (!axis)
		return false;
	out.setValue(axis[0], axis[1], axis[2]);
	const float len2 = out.length2();
	if (!std::isfinite(len2) || !(len2 > 1e-12f))
		return false;
	out /= std::sqrt(len2);
	return true;
}

int b4_GpuRigidBodyPipelineCUDA::createGearConstraint(int bodyA, int bodyB, const float* axisInA, const float* axisInB,
													   float gearRatio, float breakingThreshold)
{
	const int nb = m_data->m_narrowphase->getNumRigidBodies();
	b4_Vector3 axA, axB;
	if (bodyA < 0 || bodyB < 0 || bodyA >= nb || bodyB >= nb || bodyA == bodyB || !b4_UnitAxis(axisInA, axA) ||
		!b4_UnitAxis(axisInB, axB) || !std::isfinite(gearRatio) || !(breakingThreshold > 0))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Gear joints need distinct valid bodies, nonzero axes, a finite ratio and a "
										   "positive breaking threshold");
		return -1;
	}
	const float zero[3] = {0.f, 0.f, 0.f};
	const int uid = createPoint2PointConstraint(bodyA, bodyB, zero, zero, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return -1;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	c.m_constraintType = B4_GPU_GEAR_CONSTRAINT_TYPE;
	c.m_axisInA = axA;
	c.m_axisInB = axB;
	c.m_limit.setValue(gearRatio, 0.f, 0.f);
	c.m_limit.setW(0.f);
	m_data->m_constraintsDirty = true;
	return uid;
}

int b4_GpuRigidBodyPipelineCUDA::createRackAndPinionConstraint(int pinionBody, int rackBody, const float* pinionPivotInA,
																const float* pinionAxisInA, const float* rackPivotInB,
																const float* rackAxisInB, float ratio,
																float breakingThreshold)
{
	const int nb = m_data->m_narrowphase->getNumRigidBodies();
	b4_Vector3 axA, axB;
	if (pinionBody < 0 || rackBody < 0 || pinionBody >= nb || rackBody >= nb || pinionBody == rackBody ||
		!b4_UnitAxis(pinionAxisInA, axA) || !b4_UnitAxis(rackAxisInB, axB) || !std::isfinite(ratio) ||
		!(breakingThreshold > 0))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Rack and pinion joints need distinct valid bodies, nonzero axes, a finite "
										   "ratio and a positive breaking threshold");
		return -1;
	}
	const float zero[3] = {0.f, 0.f, 0.f};
	const float* pivotA = pinionPivotInA ? pinionPivotInA : zero;
	const float* pivotB = rackPivotInB ? rackPivotInB : zero;
	const int uid = createPoint2PointConstraint(pinionBody, rackBody, pivotA, pivotB, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return -1;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	//	PhysX's sign (RackAndPinionJointSolverPrep's Coeff), once from the creation pose: the direction the pinion's
	//	rim at the rack anchor moves for a positive turn, along the rack axis.
	const b4_RigidBodyData* bodies = m_data->m_narrowphase->getBodiesCpu();
	const b4_Quaternion qA = bodies[pinionBody].m_quat, qB = bodies[rackBody].m_quat;
	const b4_Vector3 anchorA = bodies[pinionBody].m_pos + b4_QuatRotate(qA, c.m_pivotInA);
	const b4_Vector3 anchorB = bodies[rackBody].m_pos + b4_QuatRotate(qB, c.m_pivotInB);
	const b4_Vector3 delta = anchorB - anchorA;
	float sign = 1.f;
	const float eps = 0.001f;
	if (delta.length2() > eps * eps)
	{
		const b4_Vector3 rim = b4_Cross(b4_QuatRotate(qA, axA), delta);
		if (rim.length2() > eps * eps)
		{
			const float dp = b4_Dot(rim, b4_QuatRotate(qB, axB));
			sign = std::fabs(dp) > eps ? (dp < 0.f ? -1.f : 1.f) : 1.f;
		}
	}
	c.m_constraintType = B4_GPU_RACK_AND_PINION_CONSTRAINT_TYPE;
	c.m_axisInA = axA;
	c.m_axisInB = axB;
	c.m_limit.setValue(ratio * sign, ratio, sign);
	c.m_limit.setW(0.f);
	m_data->m_constraintsDirty = true;
	return uid;
}

float b4_GpuRigidBodyPipelineCUDA::rackAndPinionRatio(unsigned int nbRackTeeth, unsigned int nbPinionTeeth,
													  float rackLength)
{
	if (!nbRackTeeth || !nbPinionTeeth || !(rackLength > 0.f) || !std::isfinite(rackLength))
		return 0.f;
	return (6.28318531f * (float)nbRackTeeth) / (rackLength * (float)nbPinionTeeth);
}

bool b4_GpuRigidBodyPipelineCUDA::setD6Limits(int uid, const float* linearLower, const float* linearUpper,
											  float twistLower, float twistUpper, float swingY, float swingZ)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_D6_CONSTRAINT_TYPE)
		return false;
	const unsigned int dofMask = (unsigned int)c.m_limit.getW();
	bool valid = linearLower && linearUpper && !std::isnan(twistLower) && !std::isnan(twistUpper) &&
				 std::isfinite(swingY) && std::isfinite(swingZ);
	for (int k = 0; valid && k < 3; ++k)
		valid = !std::isnan(linearLower[k]) && !std::isnan(linearUpper[k]);
	if (!valid || (dofMask & 0xC0u))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "D6 limits: need lower/upper arrays, no NaN, finite swings; not for wheels");
		return false;
	}
	unsigned int locked = 0u, limited = 0u;
	for (int k = 0; k < 3; ++k)
	{
		if (linearLower[k] == linearUpper[k])
			locked |= 1u << k;
		else if (linearLower[k] < linearUpper[k])
			limited |= 1u << k;
	}
	if (twistLower == twistUpper)
		locked |= 1u << 3;
	else if (twistLower < twistUpper && twistUpper - twistLower < 6.2830f)
		limited |= 1u << 3;
	if (swingY == 0.f)
		locked |= 1u << 4;
	else if (swingY > 0.f)
		limited |= 1u << 4;
	if (swingZ == 0.f)
		locked |= 1u << 5;
	else if (swingZ > 0.f)
		limited |= 1u << 5;
	const float big = 2e18f;  //	(PEEL's +-FLT_MAX bounds, clamped: open sides, kept finite)
	const auto clampBound = [big](float v) { return v < -big ? -big : (v > big ? big : v); };
	c.m_axisInA.setValue(clampBound(linearLower[0]), clampBound(linearLower[1]), clampBound(linearLower[2]));
	c.m_axisInA.setW(clampBound(twistLower));
	c.m_axisInB.setValue(clampBound(linearUpper[0]), clampBound(linearUpper[1]), clampBound(linearUpper[2]));
	c.m_axisInB.setW(clampBound(twistUpper));
	c.m_limit.setValue(swingY > 0.f ? swingY : 0.f, swingZ > 0.f ? swingZ : 0.f, (float)limited);
	c.m_limit.setW((float)(locked | (dofMask & ~0x3Fu)));
	c.m_flags |= B4_CONSTRAINT_FLAG_D6_LIMITS;
	m_data->m_constraintsDirty = true;
	return true;
}

int b4_GpuRigidBodyPipelineCUDA::createAngularDriveConstraint(int bodyA, int bodyB, const float* frameInA,
															  const float* relRestAB, float breakingThreshold)
{
	const int nb = m_data->m_narrowphase->getNumRigidBodies();
	if (bodyA < 0 || bodyB < 0 || bodyA >= nb || bodyB >= nb || bodyA == bodyB || !(breakingThreshold > 0))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Angular drives need distinct valid bodies and a positive breaking threshold");
		return -1;
	}
	const float zero[3] = {0.f, 0.f, 0.f};
	const int uid = createD6Constraint(bodyA, bodyB, zero, zero, frameInA, 0u, breakingThreshold);
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return -1;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	c.m_flags |= B4_CONSTRAINT_FLAG_ANGULAR_DRIVE;
	if (relRestAB)
	{
		b4_Quaternion rest(relRestAB[0], relRestAB[1], relRestAB[2], relRestAB[3]);
		if (rest.length2() > 1e-12f)
			c.m_relTargetAB = rest.normalized();
	}
	c.m_axisInA.setValue(0.f, 0.f, 0.f);
	c.m_axisInA.setW(0.f);  //	(both groups off)
	c.m_axisInB.setValue(0.f, 0.f, 0.f);
	c.m_axisInB.setW(1.f);
	c.m_motor.setValue(0.f, 0.f, 0.f);
	c.m_motor.setW(0.f);
	m_data->m_constraintsDirty = true;
	return uid;
}

bool b4_GpuRigidBodyPipelineCUDA::setAngularDrive(int uid, const float* targetRotation, const float* targetAngVel,
												  const b4_AngularDriveGroup& twist, const b4_AngularDriveGroup& swing)
{
	const int* idx = m_data->m_constraintIndices.find(uid);
	if (!idx)
		return false;
	b4_GpuGenericConstraint& c = m_data->m_cpuConstraints[*idx];
	if (c.m_constraintType != B4_GPU_D6_CONSTRAINT_TYPE || !(c.m_flags & B4_CONSTRAINT_FLAG_ANGULAR_DRIVE))
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "setAngularDrive needs a constraint from createAngularDriveConstraint");
		return false;
	}
	const auto validGroup = [](const b4_AngularDriveGroup& g) {
		return std::isfinite(g.hertz) && g.hertz >= 0.f && std::isfinite(g.dampingRatio) && g.dampingRatio >= 0.f &&
			   !std::isnan(g.maxTorque) && g.maxTorque >= 0.f;
	};
	b4_Quaternion target(0.f, 0.f, 0.f, 1.f);
	if (targetRotation)
		target.setValue(targetRotation[0], targetRotation[1], targetRotation[2], targetRotation[3]);
	float vel[3] = {0.f, 0.f, 0.f};
	if (targetAngVel)
		for (int k = 0; k < 3; ++k) vel[k] = targetAngVel[k];
	bool valid = validGroup(twist) && validGroup(swing) && std::isfinite(target.length2()) && target.length2() > 1e-12f;
	for (int k = 0; valid && k < 3; ++k) valid = std::isfinite(vel[k]);
	if (!valid)
	{
		b4_ReportError(B4_ERR_INVALID_ARG, "Angular drive: finite target, nonnegative hertz / damping / torque");
		return false;
	}
	target.normalize();
	const float maxTorque = 1e30f;  //	(an infinite limit, kept finite for the kernels' clamps)
	const unsigned int modes = (twist.position ? 1u : 0u) | (twist.velocity ? 2u : 0u) | (swing.position ? 4u : 0u) |
							   (swing.velocity ? 8u : 0u);
	c.m_axisInA.setValue(vel[0], vel[1], vel[2]);
	c.m_axisInA.setW((float)modes);
	c.m_axisInB.setValue(target.getX(), target.getY(), target.getZ());
	c.m_axisInB.setW(target.getW());
	c.m_spring.setValue(twist.hertz, twist.dampingRatio, swing.hertz);
	c.m_spring.setW(swing.dampingRatio);
	c.m_limit.setValue(std::min(twist.maxTorque, maxTorque), std::min(swing.maxTorque, maxTorque), 0.f);
	c.m_limit.setW(0.f);
	m_data->m_constraintsDirty = true;
	return true;
}
