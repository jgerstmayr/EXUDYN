/** ***********************************************************************************************
* @class		CSolverExplicitTimeInt
* @brief		This is the new implicit second order solver (incl. generalized alpha)
* @details		Details:
* 				- solves a dynamic system with constraints
*               - either use Newmark-based formulas with index-2 reduction, or use generalized-alpha with index 3 constraints
*				- step is solved by nonlinear iteration and Newton's method for accelerations
*				- step reduction is not implemented yet, as well as the initial accelerations are not computed accordingly
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2021-01-21 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
************************************************************************************************ */
#ifndef CSOLVEREXPLICITTIMEINT__H
#define CSOLVEREXPLICITTIMEINT__H

#include "Solver/CSolverBase.h" 
#include "Linalg/ResizableVectorParallel.h"	 
#include "Solver/StepSizeController.h"

static constexpr Index cSolverExplicitTimeIntMaxStages = 7; //for RK67

//! simple container for all data related to RK45 integration
class RKdata
{
public:

	//stage temporary data, Ki=f(t,gi)
	ResizableVectorParallel stageDerivODE2[cSolverExplicitTimeIntMaxStages]; //!< temporary k-vector for RK stages
	//ResizableVectorParallel stageDerivLieODE2[cSolverExplicitTimeIntMaxStages]; //!< temporary K-vector for Lie groups for RK stages
	ResizableVectorParallel stageDerivODE2_t[cSolverExplicitTimeIntMaxStages]; //!< temporary k-vector for RK stages
	ResizableVectorParallel stageDerivODE1[cSolverExplicitTimeIntMaxStages]; //!< temporary k-vector for RK stages
	ResizableVectorParallel solutionSecondApproxODE2; //second approximation for error estimator
	ResizableVectorParallel solutionSecondApproxODE2_t; //second approximation for error estimator
	ResizableVectorParallel solutionSecondApproxODE1; //second approximation for error estimator
	ResizableVectorParallel startOfStepODE2;   //temporary vector for stage computation and final evaluation
	ResizableVectorParallel startOfStepODE2_t; //temporary vector for stage computation and final evaluation
	ResizableVectorParallel startOfStepODE1;   //temporary vector for stage computation and final evaluation

	Matrix A;		//RK tableau, A in Butcher tableau
	Vector time;	//RK relative stage times, c in Butcher tableau
	Vector weight;	//rk tableau stage weights, b in Butcher tableau, for evaluation step
	Vector weightEE;	//rk tableau stage weights, b' in Butcher tableau, for error estimation
	Index orderMethod; //order of the method; for embedded methods with orders p and p+1, this variable holds p+1, the higher value of the order, e.g., 5 in DOPRI5
	bool hasStepSizeControl;
};

//! this is the new general implicit second order time integration solver
//! includes trapezoidal rule, Newmark and generalized alpha
class CSolverExplicitTimeInt: public CSolverBase
{
public: //made public for access via pybind
	static constexpr Index maxStages = cSolverExplicitTimeIntMaxStages;
	//copy of parameters from integration scheme (cannot be changed during integration!)
	DynamicSolverType dynamicSolverType; //must be explicit
	bool eliminateConstraints;
	bool interpolateWithEndAccelerations = false; //!< the accelerations at the end of the step are computed, for the output within the step (#3379)
	//! a coordinate eliminated by a CoordinateConstraint to the ground, fixed to the value of its equation
	//! factor1 value1 - value0 - offset = 0 (#3240)
	class EliminatedCoordinate
	{
	public:
		Index coordinate;	//!< the global ODE2 coordinate
		Index object;		//!< the CoordinateConstraint
		bool atMarker1;		//!< the node is at marker 1, the ground at marker 0
		Real groundValue;	//!< the value of the marker of the ground
		Real reference;		//!< the reference value in the value of the marker of the node
	};
	ResizableArray<EliminatedCoordinate> eliminatedCoordinates;
	//! an entry M_jk of the row of an eliminated coordinate j, kept when the row is taken out of the mass matrix: with a
	//! free k for the inertia of the prescribed motion in the free equations (#3645), with any k for the reaction force
	//! of the constraint (#3644)
	class EliminatedRowEntry
	{
	public:
		Index eliminated;		//!< the index in eliminatedCoordinates
		Index column;			//!< the coordinate k
		Real value;				//!< M_jk
		bool columnEliminated;	//!< k is an eliminated coordinate
	};
	ResizableArray<EliminatedRowEntry> eliminatedRowEntries;
	Vector eliminatedRhs;			//!< the right-hand side f_j of the eliminated coordinates in the last evaluation of the accelerations
	Vector eliminatedAcceleration;	//!< the accelerations of the eliminated coordinates in the last evaluation of the accelerations

	//! a node with Euler parameters and their constraint (#3507): the constraint on the acceleration level as the term
	//! s theta theta^T in the mass matrix and -s theta (theta_t^T theta_t) in the right-hand side, the parameters
	//! projected after each step
	class EulerParameterNode
	{
	public:
		Index coordinate;	//!< the global ODE2 coordinate of the first Euler parameter
		Real reference[4];	//!< the reference values of the Euler parameters
		Real factor;		//!< s, of the size of the rotational entries of the mass matrix
	};
	ResizableArray<EulerParameterNode> eulerParameterNodes;
	Matrix eulerParameterTerm;			//!< the 4 x 4 term of a node in the mass matrix, sized once: no allocation per evaluation (#3890)
	ArrayIndex eulerParameterLTG;		//!< the global coordinates of that term

	bool hasConstantMassMatrix; //!< avoid recomputation of mass matrix
	bool computeMassMatrixInversePerBody;
	void CheckBodiesShareNoCoordinates(CSystem& computationalSystem); //!< refuse computeMassMatrixInversePerBody for bodies sharing an ODE2 coordinate

	StepSizeController controller; //!< the PI controller of the automatic step size, shared with the implicit Runge-Kutta solvers (#3245)
	Real nextStepSize; //!< step size the error control proposes for the NEXT step, applied when it starts; -1: none (#2109)

	virtual Real GetNextStepSize() const override { return nextStepSize; }
	virtual void SetNextStepSize(Real stepSize) override { nextStepSize = stepSize; }

	Index nStages;	//!< number of active stages in explicit integrator

	RKdata rk;		//data for RungeKutta scheme / Butcher tableau

	//++++++++++++++++++++++++++++++
	//Lie groups:
	bool useLieGroupIntegration;
	ResizableArray<Index> lieGroupNodes; //filled with lie group node indices during initialization; ONLY if useLieGroupIntegration=true
	ResizableArray<Index> nonLieODE2Coordinates; //filled with ODE2 coordinates, for which no Lie group integration is used; ONLY if useLieGroupIntegration=true

public:

	//! return true, if static solver; needs to be overwritten in derived class
	//! DOPRI5: its dense output; RK67: the quintic Hermite polynomial (#3379)
	virtual void InterpolateWithinStep(const CSystemState& s0, const CSystemState& s1, const ArrayIndex& isLinearODE2, Real x, Real h, CSystemState& s) const override;

	virtual bool IsStaticSolver() const override { return false; }

	//! with eliminateConstraints the coordinates of the constraints at position and at velocity level, else none (#3861)
	virtual ConstraintLevels::Type EvaluatedConstraintLevels(const SimulationSettings& simulationSettings) const override
	{
		return eliminateConstraints ? ConstraintLevels::positionAndVelocity : ConstraintLevels::none;
	}

	//! get solver name - needed for output file header and visualization window
	virtual const STDstring GetSolverName() const override 
	{ 
		return "explicit time integration (" + EXUstd::ToString(dynamicSolverType) + ")";

		//switch (dynamicSolverType)
		//{
		//case DynamicSolverType::ExplicitEuler: return "explicit Euler time integration"; break;
		//case DynamicSolverType::RK45: return "explicit RK45 time integration"; break;
		//default: return "ERROR: undefined explicit solver type";
		//}
	}

	//! pre-initialize for solver specific tasks; called at beginning of InitializeSolver, right after Solver data reset
	virtual void PreInitializeSolverSpecific(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	////! set/compute initial conditions (solver-specific!); called from InitializeSolver()
	//virtual void InitializeSolverInitialConditions(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//! post-initialize for solver specific tasks; called at the end of InitializeSolver
	virtual void PostInitializeSolverSpecific(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//! initialize all data,it,conv; called from InitializeSolver()
	virtual void InitializeSolverData(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//! reduce step size (0 .. with given step size, 1..normal, 2..severe problems); return true, if reduction was successful
	virtual bool ReduceStepSize(CSystem& computationalSystem, const SimulationSettings& simulationSettings,
		Index severity, Real suggestedStepSize = -1.) override;

	//! increase step size if convergence is good; if suggestedStepSize == -1, a solver-specific factor will be used
	virtual void IncreaseStepSize(CSystem& computationalSystem, const SimulationSettings& simulationSettings,
		Real suggestedStepSize = -1.) override;

	//! return true, if solver supports automatic stepsize control
	virtual bool HasAutomaticStepSizeControl() const override;

	//! update currentTime (and load factor); MUST be overwritten in special solver class
	virtual void UpdateCurrentTime(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//! replace Newton of solver by explicit integration scheme!
	virtual bool Newton(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//NOT NEEDED, because no Newton performed:
	////! compute residual for Newton method (e.g. static or time step); store result vector in systemResidual and return scalar residual
	//virtual Real ComputeNewtonResidual(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	////! compute update for currentState from newtonSolution (decrement from residual and jacobian)
	//virtual void ComputeNewtonUpdate(CSystem& computationalSystem, const SimulationSettings& simulationSettings, bool initial = true) override;

	////! compute jacobian for newton method of given solver method; store result in systemJacobian
	//virtual void ComputeNewtonJacobian(CSystem& computationalSystem, const SimulationSettings& simulationSettings) override;

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//++++++++              HELPER FUNCTIONS FOR EXPLICIT INTEGRATOR                 +++++++++++++++++++++++
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//! helper function that computes q_tt = M^-1*ODE2RHS for given q_t and q; return true, if successful
	bool ComputeODE2Acceleration(CSystem& computationalSystem, const SimulationSettings& simulationSettings, Vector& ode2Rhs,
		Vector& ode2Acceleration, GeneralMatrix* massMatrix);

	//! helper function to compute Butcher tableau in rkData for given integrator and return number of stages; 
	//! set hasStepSizeControl=true in rkData, if integrator supports automaticStepSize control
	Index ComputeButcherTableau(DynamicSolverType dynamicSolverType, RKdata& rkData);

	//++++++++++++++++++++++++++++++
	//! precompute list of coordinates (constraints) that are eliminated
	void PrecomputeConstraintElimination(CSystem& computationalSystem, const SimulationSettings& simulationSettings);

	//! the eliminated coordinates at time t (#3240): in q the value of their constraint equation, in q_t its time
	//! derivative (by offsetUserFunction_t, else 0), in q_tt its second derivative (EliminatedAcceleration); nullptr
	//! leaves a vector unchanged
	void FixEliminatedCoordinates(CSystem& computationalSystem, Real t, Vector* q, Vector* q_t, Vector* q_tt);

	//! the acceleration of an eliminated coordinate at time t, by a central difference of offsetUserFunction_t; 0
	//! without it or for an inactive constraint (#3645)
	Real EliminatedAcceleration(CSystem& computationalSystem, const EliminatedCoordinate& eliminated, Real t) const;

	//! the rows and columns of the eliminated coordinates in the mass matrix replaced by those of the unit matrix, before
	//! its factorization, so that the accelerations of the free coordinates follow from their own mass matrix (#3639);
	//! the entries of the rows with the free coordinates go into eliminatedRowEntries
	void EliminateCoordinatesInMassMatrix(CSystem& computationalSystem, GeneralMatrix& massMatrix);

	//! the Lagrange multipliers of the eliminated constraints from the rows of their coordinates,
	//! lambda = (f_j - sum_k M_jk a_k) / (dg/dq_j), with the accelerations a of the free coordinates (#3644)
	void ComputeEliminatedReactionForces(CSystem& computationalSystem, const Vector& ode2Acceleration);

	//! the nodes with Euler parameters and their constraint, and the factor s of each (#3507)
	void PrecomputeEulerParameterNodes(CSystem& computationalSystem);

	//! the Euler parameters onto the unit norm and their velocities onto its tangent, theta^T theta_t = 0 (#3507)
	void ProjectEulerParameters(Vector& q, Vector& q_t) const;

	//++++++++++++++++++++++++++++++
	//! precompute non-Lie group coordinates and Lie-group node indices
	void PrecomputeLieGroupStructures(CSystem& computationalSystem, const SimulationSettings& simulationSettings);

	//! update stage coordinates for regular ODE2 coordinates and Lie group nodes
	void UpdateODE2StageCoordinatesLieGroup(CSystem& computationalSystem, ResizableVectorParallel& solutionODE2,
		Real stepSize, Index i);

	//! compute displacement stage increment for standard coordinates (stageDerivODE2) and for Lie group nodes (stageDerivLieODE2)
	void LieGroupComputeKstage(CSystem& computationalSystem, const ResizableVectorParallel& solutionODE2_t,
		ResizableVectorParallel& stageDerivODE2, ResizableVectorParallel& stageDerivLieODE2, Real stepSize, Index i);

	//! compute final integration formula for Runge-Kutta method, including Lie group nodes; 
	//! also applicable to compute secondApproximation with different weights
	void LieGroupODE2StepEvaluation(CSystem& computationalSystem, ResizableVectorParallel& solutionODE2, Real stepSize, const Vector& weights);

};


#endif
