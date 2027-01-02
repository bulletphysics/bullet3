// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "gpu_step_solver_cuda.h"

class b4_GpuArticulationsCUDA;
struct b4_GpuGenericConstraint;

// TDS primal contact model on Bullet 4's general two-body contact graph,
// coupled with reduced-coordinate articulated robots (b4_GpuArticulationsCUDA).
class b4_GpuPrimalNewtonSolverCUDA final : public b4_GpuStepSolverCUDA
{
public:
	struct Settings
	{
		int iterations = 8;
		int cgIterations = 24;
		float tolerance = 1.e-5f;
		float restOffset = 0.f;  // pair clearance [m]
		float solref[2] = {0.02f, 1.f};
		float solimp[5] = {0.9f, 0.95f, 0.001f, 0.5f, 2.f};
	};
	explicit b4_GpuPrimalNewtonSolverCUDA(cudaStream_t stream = 0);
	~b4_GpuPrimalNewtonSolverCUDA() override;
	b4_GpuPrimalNewtonSolverCUDA(const b4_GpuPrimalNewtonSolverCUDA&) = delete;
	b4_GpuPrimalNewtonSolverCUDA& operator=(const b4_GpuPrimalNewtonSolverCUDA&) = delete;
	const char* getName() const override { return "primal_newton"; }
	const Settings& settings() const { return m_settings; }
	void setSettings(const Settings& settings);
	void setArticulations(b4_GpuArticulationsCUDA* articulations);
	void setPoint2PointJoints(const b4_GpuGenericConstraint* joints, int numJoints);
	void solveAndIntegrate(const b4_GpuStepSolverArgsCUDA& args) override;
	// Call once before any joint coupling sweeps. The reference acceleration
	// depends on the velocity at the start of the step.
	void predict(const b4_GpuStepSolverArgsCUDA& args);
	void solveVelocities(const b4_GpuStepSolverArgsCUDA& args);
	void reset() override;
private:
	struct Data;
	Data* m_data;
	Settings m_settings;
};
