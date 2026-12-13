/** ***********************************************************************************************
* @class		CSolverKinematic
* @brief		The kinematic solver: the motion prescribed by the constraints with time functions
* @details		Details:
				- docs/dev/design/kinematicsInverseDynamics.md, section 9.2
				- per time point: the positions by the Newton of the static solver, at rest; the velocities, the
				  accelerations and the Lagrange multipliers with the inertia loads by back-substitutions with the
				  Jacobian of the static residual, factorized at the converged state
				- the settings are simulationSettings.kinematicSolver; the solver passes a copy of the simulation
				  settings to the static solver, whose staticSolver is set from them (one load step per time point,
				  no load factor, no step reduction)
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
#ifndef CSOLVERKINEMATIC__H
#define CSOLVERKINEMATIC__H

#include "Solver/CSolverStatic.h"

class CSolverKinematic : public CSolverStatic
{
protected:
	SimulationSettings settings;			//!< the simulation settings of the run, staticSolver set from kinematicSolver
	std::vector<bool> isMultiplier;			//!< the AE coordinates that are Lagrange multipliers (not the curve coordinate of JointCurve)
	Vector residual0;						//!< the residual at the converged state
	Vector residualTemp;					//!< a residual at a shifted state
	Vector rhs;								//!< right-hand side of the back-substitutions
	Vector stateDerivative;					//!< the derivative of [q, y, lambda] along the path
	Vector stateDerivative2;				//!< its second derivative
	Vector stateStart;						//!< [q, y, lambda] at the converged state

public:
	virtual const STDstring GetSolverName() const override { return "kinematic solver"; }

	//! the solution file and the sensors get velocities and accelerations
	virtual bool StoresStateDerivatives() const override { return true; }

	virtual Real GetSimulationEndTime(const SimulationSettings& simulationSettings) const override
	{
		return simulationSettings.kinematicSolver.endTime;
	}

	//! the entry points: they set the copy of the simulation settings, and pass it on
	virtual bool SolveSystem(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;
	virtual bool InitializeSolver(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;
	virtual bool SolveSteps(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;
	virtual void FinalizeSolver(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//! the velocities and accelerations in the state, and the multipliers
	virtual void InitializeSolverInitialConditions(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//! the positions predicted from the velocities and accelerations of the previous time point; the Newton then runs at rest
	virtual void InitializeStep(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//! the positions at the start time (first call), then the velocities, accelerations and multipliers, before the outputs
	virtual void FinishStep(CSystem& computationalSystem, const SimulationSettings& simulationSettings, bool writeSolution = true) override;

protected:
	//! the simulation settings of the run from those of the user; the copy itself is not copied again
	const SimulationSettings& SetSettings(const SimulationSettings& simulationSettings);

	//! velocities, accelerations and multipliers at the converged state of the current time point
	void ComputeKinematics(CSystem& computationalSystem, const SimulationSettings& simulationSettings);

	//! the derivative of the given order (1 or 2) by s of R(x + s xDot + s^2/2 xDDot, t + s) at s = 0, x = stateStart, by
	//! central differences of fourth order with the step differenceTimeStep, relative to residual0
	void PathDerivative(CSystem& computationalSystem, const SimulationSettings& simulationSettings,
		Index order, const Vector& xDot, const Vector& xDDot, Vector& derivative);

	//! solve J x = rhs with the factorized Jacobian of the static residual and its scaling of the algebraic equations
	void SolveFactorized(Vector& rhsVector, Vector& solution);

	//! the state [q, y, lambda] of the current state into a vector, and back
	void GetSystemCoordinates(const CSystem& computationalSystem, Vector& x) const;
	void SetSystemCoordinates(CSystem& computationalSystem, const Vector& x);
};

#endif
