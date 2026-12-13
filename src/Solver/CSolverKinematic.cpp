/** ***********************************************************************************************
* @brief		Implementation of CSolverKinematic
* @details		Details:
				- docs/dev/design/kinematicsInverseDynamics.md, section 9.2
				- R(x, t) is the residual of the static solver, x = [q, y, lambda]; J = dR/dx its Jacobian
				- velocities: J xDot = -R_t; accelerations: J xDDot = -d^2/ds^2 R(x + s xDot, t + s);
				  multipliers: one Newton correction of R with the velocities and the inertia loads M qDDot
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-06 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */

#include <pybind11/pybind11.h>

#include "Utilities/ExceptionsTemplates.h"
#include "Linalg/BasicLinalg.h"
#include "Main/CSystem.h"
#include "Solver/CSolverKinematic.h"

const SimulationSettings& CSolverKinematic::SetSettings(const SimulationSettings& simulationSettings)
{
	if (&simulationSettings == &settings) { return settings; }

	const KinematicSolverSettings& kinematic = simulationSettings.kinematicSolver;
	if (!(kinematic.endTime > kinematic.startTime))
	{
		PyError("kinematic solver: kinematicSolver.endTime = " + EXUstd::ToString(kinematic.endTime) +
			" must be larger than kinematicSolver.startTime = " + EXUstd::ToString(kinematic.startTime), PyErrorType::valueError);
	}
	settings = simulationSettings;
	StaticSolverSettings& s = settings.staticSolver;
	s.newton = kinematic.newton;
	s.discontinuous = kinematic.discontinuous;
	s.numberOfLoadSteps = kinematic.numberOfSteps;
	s.loadStepStart = kinematic.startTime;
	s.loadStepDuration = kinematic.endTime - kinematic.startTime;
	s.loadStepGeometric = false;
	s.useLoadFactor = false;			//the loads act at their values of the time
	s.stabilizerODE2term = 0.;
	s.adaptiveStep = false;				//a fixed grid: a dead point is not stepped over
	s.computeLoadsJacobian = true;		//the tangent of the equilibrium with all forces
	s.constrainODE1Coordinates = true;	//ODE1 coordinates held at their initial values
	s.verboseMode = kinematic.verboseMode;
	s.verboseModeFile = kinematic.verboseModeFile;
	s.stepInformation = kinematic.stepInformation;
	return settings;
}

bool CSolverKinematic::SolveSystem(CSystem& computationalSystem, const SimulationSettings& simulationSettings)
{
	return CSolverStatic::SolveSystem(computationalSystem, SetSettings(simulationSettings));
}

bool CSolverKinematic::InitializeSolver(CSystem& computationalSystem, const SimulationSettings& simulationSettings)
{
	//constraints at velocity level (nonholonomic) do not determine positions
	const ResizableArray<CObject*>& objects = computationalSystem.GetSystemData().GetCObjects();
	for (Index i = 0; i < objects.NumberOfItems(); i++)
	{
		if (((Index)objects[i]->GetType() & (Index)CObjectType::Constraint) && objects[i]->IsActive()
			&& ((const CObjectConstraint*)objects[i])->UsesVelocityLevel())
		{
			PyError("kinematic solver: object " + EXUstd::ToString(i) + " is a constraint at velocity level, but the "
				"kinematic solver evaluates the constraints at position level; use a dynamic solver for this model",
				PyErrorType::modelError);
		}
	}
	return CSolverStatic::InitializeSolver(computationalSystem, SetSettings(simulationSettings));
}

bool CSolverKinematic::SolveSteps(CSystem& computationalSystem, const SimulationSettings& simulationSettings)
{
	return CSolverStatic::SolveSteps(computationalSystem, SetSettings(simulationSettings));
}

void CSolverKinematic::FinalizeSolver(CSystem& computationalSystem, const SimulationSettings& simulationSettings)
{
	CSolverStatic::FinalizeSolver(computationalSystem, SetSettings(simulationSettings));
}

void CSolverKinematic::InitializeSolverInitialConditions(CSystem& computationalSystem, const SimulationSettings& simulationSettings)
{
	CSolverStatic::InitializeSolverInitialConditions(computationalSystem, simulationSettings);

	CSystemState& state = computationalSystem.GetSystemData().GetCData().currentState;
	state.ODE2Coords_t.SetNumberOfItems(data.nODE2);
	state.ODE2Coords_t.SetAll(0.);
	state.ODE2Coords_tt.SetNumberOfItems(data.nODE2);
	state.ODE2Coords_tt.SetAll(0.);
	state.ODE1Coords_t.SetNumberOfItems(data.nODE1);
	state.ODE1Coords_t.SetAll(0.);

	//the rows of the algebraic equations that are no constraints carry coordinates, not forces
	const CSystemData& systemData = computationalSystem.GetSystemData();
	isMultiplier.assign(data.nAE, true);
	for (Index j : systemData.objectsWithAlgebraicEquations)
	{
		const CObject& object = *(systemData.GetCObjects()[j]);
		if (((Index)object.GetType() & (Index)CObjectType::Constraint) == 0) { continue; }
		const ArrayIndex& ltgAE = systemData.GetLocalToGlobalAE()[j];
		for (Index k = 0; k < ltgAE.NumberOfItems(); k++)
		{
			if (!((const CObjectConstraint&)object).IsConstraintEquation(k)) { isMultiplier[ltgAE[k]] = false; }
		}
	}
}

void CSolverKinematic::InitializeStep(CSystem& computationalSystem, const SimulationSettings& simulationSettings)
{
	CSystemState& state = computationalSystem.GetSystemData().GetCData().currentState;
	const Real h = it.currentStepSize;
	for (Index i = 0; i < data.nODE2; i++)
	{
		state.ODE2Coords[i] += h * state.ODE2Coords_t[i] + 0.5 * h * h * state.ODE2Coords_tt[i];
	}
	state.ODE2Coords_t.SetAll(0.);	//the positions are the equilibrium at rest
	state.ODE2Coords_tt.SetAll(0.);

	CSolverStatic::InitializeStep(computationalSystem, simulationSettings);
}

void CSolverKinematic::FinishStep(CSystem& computationalSystem, const SimulationSettings& simulationSettings, bool writeSolution)
{
	if (it.currentStepIndex == 0) //the call for the initial state: the positions at the start time first
	{
		CData& cData = computationalSystem.GetSystemData().GetCData();
		cData.currentState.ODE2Coords_t.SetAll(0.);
		cData.startOfStepState = cData.currentState;
		computationalSystem.GetSolverData().loadFactor = 1.;
		if (!DiscontinuousIteration(computationalSystem, simulationSettings))
		{
			SysError("kinematic solver: no solution of the constraints at the start time t = " + EXUstd::ToString(it.currentTime) +
				"; check the initial configuration and the drives", PyErrorType::solverError);
		}
	}
	ComputeKinematics(computationalSystem, simulationSettings);
	CSolverStatic::FinishStep(computationalSystem, simulationSettings, writeSolution);
}

void CSolverKinematic::GetSystemCoordinates(const CSystem& computationalSystem, Vector& x) const
{
	const CSystemState& state = computationalSystem.GetSystemData().GetCData().currentState;
	x.SetNumberOfItems(data.nSys);
	for (Index i = 0; i < data.nODE2; i++) { x[i] = state.ODE2Coords[i]; }
	for (Index i = 0; i < data.nODE1; i++) { x[data.nODE2 + i] = state.ODE1Coords[i]; }
	for (Index i = 0; i < data.nAE; i++) { x[data.startAE + i] = state.AECoords[i]; }
}

void CSolverKinematic::SetSystemCoordinates(CSystem& computationalSystem, const Vector& x)
{
	CSystemState& state = computationalSystem.GetSystemData().GetCData().currentState;
	for (Index i = 0; i < data.nODE2; i++) { state.ODE2Coords[i] = x[i]; }
	for (Index i = 0; i < data.nODE1; i++) { state.ODE1Coords[i] = x[data.nODE2 + i]; }
	for (Index i = 0; i < data.nAE; i++) { state.AECoords[i] = x[data.startAE + i]; }
}

void CSolverKinematic::PathDerivative(CSystem& computationalSystem, const SimulationSettings& simulationSettings,
	Index order, const Vector& xDot, const Vector& xDDot, Vector& derivative)
{
	CSystemState& state = computationalSystem.GetSystemData().GetCData().currentState;
	const Real t0 = state.time;
	const Real itTime0 = it.currentTime;
	const Real h = simulationSettings.kinematicSolver.differenceTimeStep;
	//central differences of fourth order at s = -2h, -h, h, 2h; the value at s = 0 is residual0
	const Real points[4] = { -2., -1., 1., 2. };
	const Real first[4] = { 1. / 12., -8. / 12., 8. / 12., -1. / 12. };
	const Real second[4] = { -1. / 12., 16. / 12., 16. / 12., -1. / 12. };
	const Real* factors = (order == 1) ? first : second;
	const Real scale = (order == 1) ? 1. / h : 1. / (h * h);

	derivative.SetNumberOfItems(data.nSys);
	derivative.SetAll(0.);
	Vector x(data.nSys);
	try
	{
		for (Index l = 0; l < 4; l++)
		{
			const Real ds = points[l] * h;
			x.CopyFrom(stateStart);
			x.MultAdd(ds, xDot);
			x.MultAdd(0.5 * ds * ds, xDDot);
			SetSystemCoordinates(computationalSystem, x);
			state.time = t0 + ds;
			it.currentTime = t0 + ds;
			ComputeNewtonResidual(computationalSystem, simulationSettings);
			residualTemp.CopyFrom(data.systemResidual);
			residualTemp -= residual0;
			derivative.MultAdd(factors[l] * scale, residualTemp);
		}
	}
	catch (...)
	{
		state.time = t0; it.currentTime = itTime0;
		SetSystemCoordinates(computationalSystem, stateStart);
		throw;
	}
	state.time = t0;
	it.currentTime = itTime0;
	SetSystemCoordinates(computationalSystem, stateStart);
}

void CSolverKinematic::SolveFactorized(Vector& rhsVector, Vector& solution)
{
	solution.SetNumberOfItems(data.nSys);
	if (scalingAE == 1.) { data.systemJacobian->Solve(rhsVector, solution); return; }
	//the Jacobian is D J D with D = diag(1, scalingAE) of the ODE and AE rows, as in CSolverBase::Newton
	for (Index i = 0; i < data.nAE; i++) { rhsVector[data.startAE + i] *= scalingAE; }
	data.systemJacobian->Solve(rhsVector, solution);
	for (Index i = 0; i < data.nAE; i++)
	{
		rhsVector[data.startAE + i] *= 1. / scalingAE;
		solution[data.startAE + i] *= scalingAE;
	}
}

void CSolverKinematic::ComputeKinematics(CSystem& computationalSystem, const SimulationSettings& simulationSettings)
{
	CSystemState& state = computationalSystem.GetSystemData().GetCData().currentState;
	const KinematicSolverSettings& kinematic = simulationSettings.kinematicSolver;
	const Real t0 = state.time;
	const Index nSys = data.nSys;
	if (nSys == 0) { return; }

	state.ODE2Coords_t.SetAll(0.);
	state.ODE2Coords_tt.SetAll(0.);
	GetSystemCoordinates(computationalSystem, stateStart);

	//the Jacobian of the static residual at the converged state, with the derivative of the reaction forces, which the
	//tangent of a mechanism with flexible components needs
	const bool reactionDerivative = newton.numericalDifferentiation.constraintReactionDerivative;
	newton.numericalDifferentiation.constraintReactionDerivative = true;
	Index factorizeOutput = -1;
	try
	{
		ComputeNewtonJacobian(computationalSystem, simulationSettings);
		STARTTIMER(timer.factorization);
		data.systemJacobian->FinalizeMatrix();
		factorizeOutput = data.systemJacobian->FactorizeNew();
		if (factorizeOutput != -1 && scalingAE != 1.)
		{
			SuspendScalingAE();
			STOPTIMER(timer.factorization);
			ComputeNewtonJacobian(computationalSystem, simulationSettings);
			STARTTIMER(timer.factorization);
			data.systemJacobian->FinalizeMatrix();
			factorizeOutput = data.systemJacobian->FactorizeNew();
		}
		STOPTIMER(timer.factorization);
	}
	catch (...) { newton.numericalDifferentiation.constraintReactionDerivative = reactionDerivative; throw; }
	newton.numericalDifferentiation.constraintReactionDerivative = reactionDerivative;
	it.newtonJacobiCount++;
	conv.jacobianUpdateRequested = true; //the next Newton starts with its own Jacobian
	if (factorizeOutput != -1)
	{
		STDstring s = "kinematic solver: the Jacobian of the constraints and forces is singular at t = " + EXUstd::ToString(t0);
		if (factorizeOutput < nSys) { s += ", causing system equation (coordinate) number " + EXUstd::ToString(factorizeOutput); }
		s += "; a dead point of the mechanism, a redundant constraint, or a coordinate held by neither a constraint nor a "
			"stiffness (a degree of freedom without a drive)";
		SysError(s, PyErrorType::solverError);
	}

	//velocities: R(x + s xDot, t + s) = 0 along the path, so its first derivative by s is zero: J xDot = -R_t for
	//xDot = 0, and one correction with the derivative along the path, as J may be a numerical Jacobian
	ComputeNewtonResidual(computationalSystem, simulationSettings);
	residual0.CopyFrom(data.systemResidual);
	Vector zero(nSys, 0.);
	stateDerivative.CopyFrom(zero);
	for (Index k = 0; k < 2; k++)
	{
		PathDerivative(computationalSystem, simulationSettings, 1, stateDerivative, zero, rhs);
		SolveFactorized(rhs, residualTemp);
		stateDerivative -= residualTemp;
	}
	for (Index i = 0; i < data.nODE2; i++) { state.ODE2Coords_t[i] = stateDerivative[i]; }

	if (!kinematic.computeAccelerations) { return; }

	//accelerations: the second derivative of R(x + s xDot + s^2/2 xDDot, t + s) by s is zero; for xDDot = 0 it is
	//J xDDot plus the second derivative along the straight path; one correction as for the velocities
	state.ODE2Coords_t.SetAll(0.); //the residual of the path at rest
	stateDerivative2.CopyFrom(zero);
	for (Index k = 0; k < 2; k++)
	{
		PathDerivative(computationalSystem, simulationSettings, 2, stateDerivative, stateDerivative2, rhs);
		SolveFactorized(rhs, residualTemp);
		stateDerivative2 -= residualTemp;
	}
	for (Index i = 0; i < data.nODE2; i++)
	{
		state.ODE2Coords_t[i] = stateDerivative[i];
		state.ODE2Coords_tt[i] = stateDerivative2[i];
	}

	//multipliers: one Newton correction with the velocities and the inertia loads M qDDot, from the converged state;
	//the increments of the coordinates are discarded (zero for degree of freedom 0)
	ComputeNewtonResidual(computationalSystem, simulationSettings); //with the velocities
	rhs.CopyFrom(data.systemResidual);
	STARTTIMER(timer.massMatrix);
	data.systemMassMatrix->SetNumberOfRowsAndColumns(data.nODE2, data.nODE2);
	data.systemMassMatrix->SetAllZero();
	computationalSystem.ComputeMassMatrix(data.tempCompDataArray, *(data.systemMassMatrix));
	LinkedDataVector accelerations(stateDerivative2, 0, data.nODE2);
	data.tempODE2.SetNumberOfItems(data.nODE2);
	data.systemMassMatrix->MultMatrixVector(accelerations, data.tempODE2);
	STOPTIMER(timer.massMatrix);
	for (Index i = 0; i < data.nODE2; i++) { rhs[i] += data.tempODE2[i]; }
	for (Index i = data.nODE2; i < nSys; i++) { rhs[i] = 0.; }
	SolveFactorized(rhs, residualTemp);
	for (Index i = 0; i < data.nAE; i++)
	{
		if (isMultiplier[i]) { state.AECoords[i] -= residualTemp[data.startAE + i]; }
	}
}
