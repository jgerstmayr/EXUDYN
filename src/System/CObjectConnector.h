/** ***********************************************************************************************
* @class	    CObjectConnector
* @brief		Base class for connectors, which can add equations based on two objects/nodes
* @details		Details:
* 				- base class for connectors, which can add equations based on two objects/nodes;
*				- the interface to objects/nodes are marker; 
*				- specifically, connectors can be spring/dampers (penalty constraint), or real constraints 
*				- for constraints, use the derived CObjectConstraint class
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2018-05-17 (generated)
* @pre			...
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
* *** Example code ***
*
************************************************************************************************ */
#ifndef COBJECTCONNECTOR__H
#define COBJECTCONNECTOR__H


#include "Main/MarkerData.h" 

namespace PostNewtonFlags {
	enum Type {
		_None = 0,
		UpdateLTGLists = 1 << 0,	//!< signals the solver that a change was such that the localToGlobal index list must be updated for the object
		UpdateJacobian = 1 << 1,	//!< signals the solver that jacobian shall be updated
	};
}

//! the levels at which a solver evaluates the algebraic equations of the constraints (#3861): position level (index 3),
//! velocity level (index 2), both (the implicit Runge-Kutta methods), or none (an explicit solver ignoring them)
namespace ConstraintLevels {
	enum Type {
		none = 0,
		position = 1 << 0,
		velocity = 1 << 1,
		positionAndVelocity = position + velocity,
	};
}

class CMarker;
class CSystemData;
class TemporaryComputationData;

class CObjectConnector : public CObject
{
protected:
    //marker numbers available in spezialized object! ResizableArray<CMarker*> markers;

private:
	//the following functions are not available for connectors, because they need the markerData structure
	//they could be called via the base class, therefore exceptions are thrown!
	using CObject::ComputeODE2LHS; //avoid warnings in gcc
	using CObject::ComputeODE1RHS; //avoid warnings in gcc
	using CObject::ComputeJacobianODE2_ODE2;
	using CObject::ComputeJacobianAE;
	using CObject::GetOutputVariable;
	virtual void ComputeODE2LHS(Vector& ode2Lhs) const final { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeODE2LHS"); }//!< this is the non-connector function, which is not available for connectors!
	virtual void ComputeODE1RHS(Vector& ode1Rhs) const final { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeODE1LHS"); }//!< this is the non-connector function, which is not available for connectors!
	virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const final { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeJacobianODE2_ODE2"); }//!< this is the non-connector function, which is not available for connectors!
	virtual void ComputeJacobianAE(ResizableMatrix& jacobian_ODE2, ResizableMatrix& jacobian_ODE2_t, ResizableMatrix& jacobian_ODE1, ResizableMatrix& jacobian_AE) const final { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeJacobianAE"); }//!< this is the non-connector function, which is not available for connectors!
	virtual void GetOutputVariable(OutputVariableType variableType, Vector& value, ConfigurationType configuration) const final { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::GetOutputVariable"); } //!< this is the non-connector function, which is not available for connectors!

public:
    //! get an exact clone of *this, must be implemented in all derived classes! Necessary for better handling in ObjectContainer
    virtual CObjectConnector* GetClone() const override { return new CObjectConnector(*this); }

	//! the connector interface (#2745): a connector on it computes its right-hand side here, by the L2 chain of its kind of
	//! markers (ConnectorODE2LHSPositionMarkers, ...), into localODE2Lhs [marker 0, marker 1]; false: the system takes the
	//! path of the marker data (ComputeMarkerDataStructure, ComputeODE2LHS), which is the default
	virtual bool ComputeODE2LHSConnector(const CSystemData& systemData, TemporaryComputationData& temp, Vector& localODE2Lhs) const { return false; }

	//! the Jacobian of the connector interface into temp.jacobianODE2Container (#2745); false: the system takes the Jacobian
	//! of the path of the marker data (ComputeJacobianODE2_ODE2), which is the default
	virtual bool ComputeJacobianODE2Connector(const CSystemData& systemData, TemporaryComputationData& temp, Real factorODE2,
		Real factorODE2_t, bool jacobianDerivativeNonZero) const { return false; }

	//! true: the Jacobian on the connector interface needs dv/dq and domega/dq of every marker, which a connector whose
	//! force depends strongly on the velocities requests - friction, rolling (#3201); a marker without them
	//! (CMarker::GetVelocity_q) leaves the connector to the numerical differentiation of the system. The chains of rigid
	//! and position markers contain them also without the request, for the markers that provide them (#4319)
	virtual bool RequestsVelocityDerivative() const { return false; }

	//! the connector's own Jacobian of its ODE1 right-hand side (#3214), called if the flag ODE1_ODE1_function is set: by
	//! its ODE1 coordinates and by the ODE2 coordinates and velocities of its markers, in the columns of the marker
	//! Jacobians, as CObject::ComputeJacobianODE1RHS; false: CSystem differentiates the rows numerically
	virtual bool ComputeJacobianODE1RHSConnector(const CSystemData& systemData, TemporaryComputationData& temp,
		ResizableMatrix& jacobianODE1, ResizableMatrix& jacobianODE2, ResizableMatrix& jacobianODE2_t) const { return false; }

	//! the connector's local Jacobian (#3201): on the connector interface (ComputeJacobianODE2Connector), else by the
	//! marker data and their Jacobian derivatives; false if a marker has no Jacobian derivative, or no dv/dq that the
	//! connector requests
	virtual bool ComputeLocalJacobianODE2(const CSystemData& systemData, TemporaryComputationData& temp,
		const NumericalDifferentiationSettings& numDiff, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2) const override;


	//! L1 of a connector on position markers (#2745): its force on marker 1 from the kinematics of its two markers,
	//! global; marker 0 gets the reaction; no system access and no Jacobians
	virtual void ComputeConnectorForcePosition(FlatArray<const MarkerPosition<Real>> markers, Real t, Vector3D& force) const
	{
		CHECKandTHROWstring("CObjectConnector::ComputeConnectorForcePosition: not implemented for this connector");
	}

	//! the same force with automatic differentiation, for the connector's Jacobian (#2745); a connector whose
	//! GetAvailableJacobians() names the ODE2 Jacobian functions must implement it
	virtual void ComputeConnectorForcePositionDiff(FlatArray<const MarkerPosition<DRealPositionMarkers>> markers, Real t,
		SlimVectorBase<DRealPositionMarkers, 3>& force) const
	{
		CHECKandTHROWstring("CObjectConnector::ComputeConnectorForcePositionDiff: not implemented for this connector");
	}

	//! L1 of a connector on rigid markers (#2745): the force and the torque on each marker, global, from the kinematics of
	//! the two markers; not necessarily action and reaction (a torque from the offset of the force, for instance)
	virtual void ComputeConnectorForceRigid(FlatArray<const MarkerRigid<Real>> markers, Real t, FlatArray<Vector3D> forces, FlatArray<Vector3D> torques) const
	{
		CHECKandTHROWstring("CObjectConnector::ComputeConnectorForceRigid: not implemented for this connector");
	}

	//! the same forces and torques with automatic differentiation, for the connector's Jacobian (#2745); a connector on rigid
	//! markers whose GetAvailableJacobians() names the ODE2 Jacobian functions must implement it
	virtual void ComputeConnectorForceRigidDiff(FlatArray<const MarkerRigid<DRealRigidMarkers>> markers, Real t,
		FlatArray<SlimVectorBase<DRealRigidMarkers, 3>> forces, FlatArray<SlimVectorBase<DRealRigidMarkers, 3>> torques) const
	{
		CHECKandTHROWstring("CObjectConnector::ComputeConnectorForceRigidDiff: not implemented for this connector");
	}

	//! L1 of a connector on coordinate markers (#2745): its generalized force on the coordinate of marker 1 from the
	//! values of its two markers; marker 0 gets the reaction
	virtual void ComputeConnectorForceCoordinate(FlatArray<const MarkerCoordinate<Real>> markers, Real t, Real& force) const
	{
		CHECKandTHROWstring("CObjectConnector::ComputeConnectorForceCoordinate: not implemented for this connector");
	}

	//! the generalized forces on the coordinates of the two markers (#2745); by default the force of
	//! ComputeConnectorForceCoordinate on marker 1 and its reaction on marker 0; a connector with factors overrides it
	virtual void ComputeConnectorForcesCoordinate(FlatArray<const MarkerCoordinate<Real>> markers, Real t, FlatArray<Real> forces) const
	{
		Real force;
		ComputeConnectorForceCoordinate(markers, t, force);
		forces[0] = -force;
		forces[1] = force;
	}

	//! the same force with automatic differentiation, for the connector's Jacobian (#2745)
	virtual void ComputeConnectorForceCoordinateDiff(FlatArray<const MarkerCoordinate<DRealCoordinateMarkers>> markers, Real t,
		DRealCoordinateMarkers& force) const
	{
		CHECKandTHROWstring("CObjectConnector::ComputeConnectorForceCoordinateDiff: not implemented for this connector");
	}

    virtual const char* GetName() const { return "CObjectConnector"; }

    virtual void Print(std::ostream& os) const override {
        os << "CObjectConnector:";
        CObject::Print(os);
    }

	//! marker numbers for connectors (read); this function must be overwritten in derived class
	virtual const ArrayIndex& GetMarkerNumbers() const { CHECKandTHROWstring("ERROR: illegal call to const CObjectConnector::GetMarkerNumbers"); ArrayIndex* v = new ArrayIndex(0); return *v; }
	//! marker numbers for connectors (write); this function must be overwritten in derived class
	virtual ArrayIndex& GetMarkerNumbers() { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::GetMarkerNumbers"); ArrayIndex* v = new ArrayIndex(0); return *v; }

	//! connector may have nodes (data coordinates)
	virtual Index GetNumberOfNodes() const override { return 0; }

	//! requested marker types (or Marker::_None if mixed)
	virtual Marker::Type GetRequestedMarkerType() const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::RequestedMarkerType"); return Marker::_None; }

	//! requested number of markers for PreAssemble checks; default = 2
	virtual Index RequestedNumberOfMarkers() const { return 2; }

    virtual CObjectType GetCObjectType() const { return CObjectType::Connector; }

	//! Return true, if connector does not use algebraic equations ==> springs, damper, etc.
	virtual bool IsPenaltyConnector() const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::IsPenaltyConnector"); return false; }

	//! Return true, if connector is time dependent (default is false); used for userFunctions in constraints, e.g., to drive offsets, etc.
	virtual bool IsTimeDependent() const { return false; }

	//! the algebraic equations that form a vector in the global frame, the rows firstRow, ..., firstRow+numberOfRows-1 (2 or 3),
	//! for the modified Newton in the local frame; false: none, as for scalar equations or equations in a frame of a marker
	virtual bool GetLocalNewtonFrameEquations(Index& firstRow, Index& numberOfRows) const { return false; }

	//! a frame of the connector's own for the equations of GetLocalNewtonFrameEquations, in the current configuration: the
	//! solver gives it to the point node of marker 0 if that node has no frame (a mass point) and then takes it for the
	//! equations, in place of the rotation of the markers; false: none
	virtual bool GetLocalNewtonFrameRotation(Matrix3D& rotation) const { return false; }

	//! true, if the law of the connector is fixed in a frame that does not turn with the nodes of its markers (rolling on a
	//! plane, a journal in its bearing): the Jacobian of a node spinning against that frame would not stay constant in the
	//! node's frame, so the nodes of its markers get no local frame of the modified Newton
	virtual bool NodesWithoutLocalNewtonFrame() const { return false; }

	//! true, if the output variables are computed from the marker data structure alone - the markers, the time, the
	//! Lagrange multipliers and the data coordinates in its configuration -, so also in the visualization configuration (#4120)
	virtual bool OutputVariablesInVisualization() const { return false; }

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//specific Connector/Marker functions!
	//! compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs' for CONNECTORS; provides objectNumber for user functions
	virtual void ComputeODE2LHS(Vector& ode2Lhs, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeODE2LHS"); }

	//! compute right-hand-side (RHS) of first order ordinary differential equations (ODE) to 'ode1Rhs' for CONNECTORS, which has dimension GetODE1Size()
	virtual void ComputeODE1RHS(Vector& ode1Rhs, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeODE1LHS"); }

	//! compute algebraic equations to 'algebraicEquations', which has dimension GetAlgebraicEquationsSize(); q are the system coordinates
	virtual void ComputeAlgebraicEquations(Vector& algebraicEquations, const MarkerDataStructure& markerData, Real t, bool useIndex2 = false) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeAlgebraicEquations"); }

	//! compute derivative of right-hand-side (LHS) w.r.t q of second order ordinary differential equations (ODE) [optional w.r.t. ODE2_t variables as well, if flag ODE2_ODE2_t_function set in GetAvailableJacobians()]; jacobian [and jacobianODE2_t] has dimension GetODE2Size() x GetODE2Size(); this is the local tangent stiffness matrix;
	//OLD: virtual void ComputeJacobianODE2_ODE2(ResizableMatrix& jacobian, ResizableMatrix& jacobian_ODE2_t, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeODE2LHSJacobian"); }
	virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeJacobianODE2_ODE2"); }

	//! compute 'force' which is used for computation of derivative of jacobian; for position connectors this is a force, 
	//! while for position+rotation connectors, this is a generalized 6D force; used only in combination with ComputeJacobianODE2_ODE2
	virtual void ComputeJacobianForce6D(const MarkerDataStructure& markerData, Vector6D& force6D) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeJacobianForce6D");
	}

	//! function to compute jacobian for connectors having a simple structure with a local jacobian 
	//! using K=d(F)/(dq), D=d(F)/(dq_t) ==> localJac = factorODE2*K + factorODE_t*D
	//! localJac is modified inside this function!
	//! jacobianODE2 is computed using the marker jacobians and the jacobianDerivative stored in markerData
	//! dense mode is used here; if activeConnector=false, jacobian becomes a zeros matrix
	//! works for coordinate connectors (isCoordinateConnector=true) or position/orientation markers (pure position if hasRotationJacobian=false)
	virtual void ComputeJacobianODE2_ODE2generic(ResizableMatrix& localJac, EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp,
		Real factorODE2, Real factorODE2_t, const MarkerDataStructure& markerData, bool activeConnector, 
		bool isCoordinateConnector, bool hasRotationJacobian) const;

	//! compute derivative of algebraic equations w.r.t. ODE2 in jacobian [and w.r.t. ODE2_t coordinates in jacobian_t if flag ODE2_t_AE_function is set] [and w.r.t. AE coordinates if flag AE_AE_function is set in GetAvailableJacobians()]; jacobian[_t] has dimension GetAlgebraicEquationsSize() x (GetODE2Size() + GetODE1Size() [+GetAlgebraicEquationsSize()]); q are the system coordinates; markerData provides according marker information to compute jacobians
	virtual void ComputeJacobianAE(ResizableMatrix& jacobian_ODE2, ResizableMatrix& jacobian_ODE2_t, ResizableMatrix& jacobian_ODE1, ResizableMatrix& jacobian_AE, const MarkerDataStructure& markerData, Real t) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeJacobianAE"); }

	//! get output variable 'variableType' in (vector) value; for connectors, marker information must be provided as in ComputeODE2LHS (e.g. to compute distance)
	virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::GetOutputVariableConnector(...)"); }

	////! compute derivative of right-hand-side (LHS) w.r.t q of second order ordinary differential equations (ODE) to 'ode2Lhs', which has dimension GetODE2Size() x GetODE2Size(); this is the tangent stiffness matrix; q are the system coordinates
	//virtual void ComputeODE2LHSJacobian(Matrix& jac, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeODE2LHSJacobian"); }

	////! compute derivative of right-hand-side (LHS) w.r.t qt (velocities) of second order ordinary differential equations (ODE) to 'ode2Lhs', which has dimension GetODE2Size() x GetODE2Size(); this is the damping / gyroscopic matrix; q are the system coordinates
	//virtual void ComputeODE2LHSVelocitiesJacobian(Matrix& jac, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeODE2LHSVelocitiesJacobian"); }

	////! compute derivative of algebraic equations w.r.t. all ODE1+ODE2 coordinates and if GetAvailableJacobians&JacobianType::AE_AE_compute also w.r.t. AE coordinates; dimension of jacobian is therefore GetAlgebraicEquationsSize() x (marker0+marker1)(GetODE1Size()+GetODE2Size() [+GetAlgbraicEquationsSize()]); q are the marker0/1 coordinates ==> stored in ltgODE2 of connector
	//virtual void ComputeJacobianAE(ResizableMatrix& jacobian, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeJacobianAE"); }

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//discontinuous iteration (contact, friction, plasticity, ...) ==> put into SpecialObjectFunctionsContainer?
	//! flag to be set for connectors, which use DiscontinuousIteration
	virtual bool HasDiscontinuousIteration() const { return false; }

	//! function to initialize discontinuous iterations prior to simulation (e.g. reset contact conditions, etc.)
	//virtual void InitializeDiscontinuousIteration() {  } ==> use initial conditions of data coordinates?

	//! function called after Newton method; returns a residual error (force); input: marker data for current configuration to achieve the correct behavior; flags are modified, e.g. to recompute jacobian; recommendedStepSize = [< 0 for no recommendation, 0 for min step size, > 0 for reduction of step size to given value]
	virtual Real PostNewtonStep(const MarkerDataStructure& markerDataCurrent, PostNewtonFlags::Type& flags, Real& recommendedStepSize) { return 0; };
	//virtual Real PostNewtonStep(const MarkerDataStructure& markerDataStartOfStep, const MarkerDataStructure& markerDataCurrent) { return 0; };

	//! the segment of the curve marker localMarker that the connector uses, which selects its coordinates; invalid: all
	virtual Index GetCurveSegment(Index localMarker) const { return EXUstd::InvalidIndex; }

	//! the patch of the surface marker localMarker that the connector uses, if the coordinates of the marker depend on
	//! the patch, which then selects its coordinates; invalid: all
	virtual Index GetSurfacePatch(Index localMarker) const { return EXUstd::InvalidIndex; }

	//! appends the ODE2 coordinates of the marker localMarker that the connector chooses itself - the patches of a
	//! surface that several contact points use - and returns true; false: those of GetCurveSegment, GetSurfacePatch or
	//! all of the marker
	virtual bool GetMarkerODE2Coordinates(Index localMarker, ArrayIndex& ltgListODE2) const { return false; }

};




//! constraints have algebraic variables, directly obtained from system; they do not need nodes
//!  most functions are duplicates from CObjectConnector
class CObjectConstraint : public CObjectConnector
{
protected:
	Index globalAECoordinateIndex;                //!< refers to the place in the global AE coordinate vector; Lagrange multipliers are not obtained via nodes

public:
	//! get an exact clone of *this, must be implemented in all derived classes! Necessary for better handling in ObjectContainer
	virtual CObjectConnector* GetClone() const override { return new CObjectConnector(*this); }
	virtual const char* GetName() const override { return "CObjectConnector"; }

	virtual void Print(std::ostream& os) const override {
		os << "CObjectConstraint:";
		CObject::Print(os);
	}

	virtual CObjectType GetCObjectType() const override { return (CObjectType)((Index)CObjectType::Connector + (Index)CObjectType::Constraint); }
	
	//! Return true, if connector does not use algebraic equations ==> springs, damper, etc.
	virtual bool IsPenaltyConnector() const override { return false; }

	//NOT USED ANY MORE ==> UsesVelocityLevel//! Return true, if constraint implements velocity level equations (e.g. for Index reduction)
	//virtual bool HasVelocityEquations() const { return false; }

	//! Return true, if constraint currently is formulated at velocity level (e.g. coordinate constraint ==> this information is needed for correct jacobian computation)
	virtual bool UsesVelocityLevel() const { return false; }

	//! empty if the constraint, with its current parameters and user functions, is evaluated completely by a solver that
	//! takes the constraints at levels; else what the solver leaves out and what to do, and errorType if it is not
	//! PyErrorType::modelError; the solvers check it at their initialization (#3861)
	virtual STDstring ConstraintLevelError(ConstraintLevels::Type levels, PyErrorType& errorType) const { return STDstring(); }

	//! false for an algebraic equation that is no constraint but the equation of a coordinate of the joint (the sliding
	//! coordinate), which holds the multipliers: it is not checked against the initial conditions and the drift
	virtual bool IsConstraintEquation(Index localIndex) const { return true; }

	//! true if a constraint that implements the connector interface computes on it now: active and at position level;
	//! otherwise it takes the path of the marker data (#2745)
	bool OnConnectorInterface() const { return IsActive() && !UsesVelocityLevel(); }

	//! OutputVariableType::ConstraintEquation of every constraint: its algebraic equations at position level, as the
	//! solver evaluates them - the drift of a position-level constraint, the velocity equations of a velocity-level one,
	//! the Lagrange multipliers of an inactive one (#565)
	void GetOutputVariableConstraintEquation(const MarkerDataStructure& markerData, Vector& value) const;

	//! the connector interface of a constraint (#2745): its algebraic equations into localAE, by the chain of its kind of
	//! markers (ConstraintEquationsPositionMarkers, ...); false: the path of the marker data (ComputeAlgebraicEquations), the default
	virtual bool ComputeAlgebraicEquationsConnector(const CSystemData& systemData, TemporaryComputationData& temp,
		bool velocityLevel, Vector& localAE) const { return false; }

	//! C_q by automatic differentiation of the equations on the connector interface (#2745); false: ComputeJacobianAE
	virtual bool ComputeJacobianAEConnector(const CSystemData& systemData, TemporaryComputationData& temp,
		ResizableMatrix& jacobianAE_ODE2) const { return false; }

	//! the constraint's local Jacobian (#3201): on the connector interface, else by the marker data and ComputeJacobianAE
	virtual void ComputeLocalJacobianAE(const CSystemData& systemData, TemporaryComputationData& temp, bool& usesVelocityLevel,
		JacobianType::Type& filledJacobians) const override;

	//! C_q^T lambda on the connector interface, without forming C_q (#2745); false: the path of the marker data
	virtual bool ComputeReactionForcesConnector(const CSystemData& systemData, TemporaryComputationData& temp,
		const Vector& reactionForces, Vector& localODE2) const { return false; }

	//! L1 of a constraint on position markers (#2745): its algebraic equations from the kinematics of its two markers -
	//! the positions, or at velocityLevel the velocities - and its Lagrange multipliers (lambda_i = 0 for a free axis);
	//! the system forms C_q from the same equations by automatic differentiation (ComputeConstraintEquationsPositionDiff)
	virtual void ComputeConstraintEquationsPosition(FlatArray<const MarkerPosition<Real>> markers, const LinkedDataVector& lambda, Real t, bool velocityLevel, ConstSizeVector<maxConstraintEquations>& equations) const
	{
		CHECKandTHROWstring("CObjectConstraint::ComputeConstraintEquationsPosition: not implemented for this constraint");
	}

	//! the same equations at position level with automatic differentiation by the marker positions (#2745)
	virtual void ComputeConstraintEquationsPositionDiff(FlatArray<const MarkerPosition<DRealPositionMarkers>> markers, const LinkedDataVector& lambda,
		Real t, ConstSizeVectorBase<DRealPositionMarkers, maxConstraintEquations>& equations) const
	{
		CHECKandTHROWstring("CObjectConstraint::ComputeConstraintEquationsPositionDiff: not implemented for this constraint");
	}

	//! L1 of a constraint on coordinate markers (#2745): its algebraic equations from the values of its two markers (or their
	//! time derivatives at velocityLevel); t and itemIndex for offsets given by user functions
	virtual void ComputeConstraintEquationsCoordinate(FlatArray<const MarkerCoordinate<Real>> markers, const LinkedDataVector& lambda, Real t, bool velocityLevel, ConstSizeVector<maxConstraintEquations>& equations) const
	{
		CHECKandTHROWstring("CObjectConstraint::ComputeConstraintEquationsCoordinate: not implemented for this constraint");
	}

	//! the same equations at position level with automatic differentiation by the marker values (#2745)
	virtual void ComputeConstraintEquationsCoordinateDiff(FlatArray<const MarkerCoordinate<DRealCoordinateMarkers>> markers, const LinkedDataVector& lambda,
		Real t, ConstSizeVectorBase<DRealCoordinateMarkers, maxConstraintEquations>& equations) const
	{
		CHECKandTHROWstring("CObjectConstraint::ComputeConstraintEquationsCoordinateDiff: not implemented for this constraint");
	}

	//! L1 of a constraint on rigid markers (#2745): its algebraic equations from the frames (and at velocityLevel the
	//! velocities) of its two markers and its Lagrange multipliers
	virtual void ComputeConstraintEquationsRigid(FlatArray<const MarkerRigid<Real>> markers, const LinkedDataVector& lambda, Real t, bool velocityLevel, ConstSizeVector<maxConstraintEquations>& equations) const
	{
		CHECKandTHROWstring("CObjectConstraint::ComputeConstraintEquationsRigid: not implemented for this constraint");
	}

	//! the same equations at position level with automatic differentiation by the translations and rotations of the markers
	//! (#2745)
	virtual void ComputeConstraintEquationsRigidDiff(FlatArray<const MarkerRigid<DRealRigidMarkers>> markers, const LinkedDataVector& lambda,
		Real t, ConstSizeVectorBase<DRealRigidMarkers, maxConstraintEquations>& equations) const
	{
		CHECKandTHROWstring("CObjectConstraint::ComputeConstraintEquationsRigidDiff: not implemented for this constraint");
	}

	//! the equations at position level with their analytic derivatives by the variations of the frames of the markers, a
	//! row per equation (#2884); false: the derivatives come from ComputeConstraintEquationsRigidDiff
	virtual bool ComputeConstraintEquationsRigidDerivatives(FlatArray<const MarkerRigid<Real>> markers, const LinkedDataVector& lambda,
		Real t, ConstSizeVector<maxConstraintEquations>& equations, RigidMarkersDerivatives& derivatives) const
	{
		return false;
	}

	//! the derivative of the equations by the Lagrange multipliers, if GetAvailableJacobians() names AE_AE (#2745)
	virtual void ComputeJacobianAE_AE(ResizableMatrix& jacobian_AE) const
	{
		CHECKandTHROWstring("CObjectConstraint::ComputeJacobianAE_AE: not implemented for this constraint");
	}

	//! get global starting index (index of first algebraic variable) at global algebraic coordinates vector in CData
	virtual Index GetGlobalAECoordinateIndex() const { return globalAECoordinateIndex; }
	//! set global starting index (index of first algebraic variable) at global algebraic coordinates vector in CData
	virtual void SetGlobalAECoordinateIndex(Index globalIndex) { globalAECoordinateIndex = globalIndex; }

	//! get current algebraic coordinate with local index
	//  implementation in CObjectBody.cpp
	virtual Real GetCurrentAEcoordinate(Index localIndex) const;

	////! Compute time derivative of algebraic equations to vector 'algebraicEquations', which has dimension GetAlgebraicEquationsSize()
	//virtual void ComputeAlgebraicEquations_t(Vector& algebraicEquations, const MarkerDataStructure& markerData) const { CHECKandTHROWstring("ERROR: illegal call to CObjectConnector::ComputeAlgebraicEquations_t"); }


};


//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the L2 chains of the connector interface (#2745), in CObjectConnector.cpp: the kinematics of the markers (L0), the force or
//the equations of the connector (L1), and their projection by the markers; a connector on the interface calls the chain of
//its kind of markers from the functions above
void ConnectorODE2LHSPositionMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Vector& localODE2Lhs);
void ConnectorJacobianODE2PositionMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero);
void ConstraintEquationsPositionMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, bool velocityLevel, Vector& localAE);
void ConstraintJacobianPositionMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, ResizableMatrix& jacobian);
void ConstraintReactionForcesPositionMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, const Vector& reactionForces, Vector& localODE2);
void ConnectorODE2LHSRigidMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Vector& localODE2Lhs);
void ConnectorJacobianODE2RigidMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero);
void ConnectorJacobianODE2RigidMarkersNumerical(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero);
void ConstraintEquationsRigidMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, bool velocityLevel, Vector& localAE);
void ConstraintJacobianRigidMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, ResizableMatrix& jacobian);
void ConstraintReactionForcesRigidMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, const Vector& reactionForces, Vector& localODE2);
void ConnectorODE2LHSCoordinateMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Vector& localODE2Lhs);
void ConnectorJacobianODE2CoordinateMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero);
void ConnectorJacobianODE2CoordinateMarkersNumerical(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConnector& connector,
	Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero);
void ConstraintEquationsCoordinateMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, bool velocityLevel, Vector& localAE);
void ConstraintJacobianCoordinateMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, ResizableMatrix& jacobian);
void ConstraintReactionForcesCoordinateMarkers(const CSystemData& cSystemData, TemporaryComputationData& temp, const CObjectConstraint& constraint, const Vector& reactionForces, Vector& localODE2);

//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the frame outputs of joints and connectors on rigid markers (#2870)

//! the frame (A, p) as output variable: 16 values, the 4x4 matrix [A p; 0 1] row by row, as HomogeneousTransformation
inline void ConnectorOutputVariableFrame(const Matrix3D& A, const Vector3D& p, Vector& value)
{
	value.SetNumberOfItems(16);
	for (Index i = 0; i < 3; i++)
	{
		for (Index j = 0; j < 3; j++) { value[4 * i + j] = A(i, j); }
		value[4 * i + 3] = p[i];
	}
	value[12] = 0.; value[13] = 0.; value[14] = 0.; value[15] = 1.;
}

//! HomogeneousTransformationLocal: the frame J1 (A1, p1) relative to the frame J0 (A0, p0), [A0^T A1, A0^T (p1-p0); 0 1]
inline void ConnectorOutputVariableFrameLocal(const Matrix3D& A0, const Vector3D& p0, const Matrix3D& A1, const Vector3D& p1, Vector& value)
{
	Matrix3D A0T = A0.GetTransposed();
	ConnectorOutputVariableFrame(A0T * A1, A0T * (p1 - p0), value);
}

//! an output variable of a connector, as Python and the sensors ask for it: HomogeneousTransformation is composed of Position
//! and RotationMatrix if the connector has these (#2780), else the connector gives it as the frame J0 (#2870)
inline void GetConnectorOutputVariable(const CObjectConnector& connector, OutputVariableType variableType,
	const MarkerDataStructure& markerData, Vector& value)
{
	if (variableType == OutputVariableType::ConstraintEquation && ((Index)connector.GetType() & (Index)CObjectType::Constraint))
	{
		((const CObjectConstraint&)connector).GetOutputVariableConstraintEquation(markerData, value); //(#565)
	}
	else if (variableType == OutputVariableType::HomogeneousTransformation &&
		((Index64)connector.GetOutputVariableTypes() & (Index64)OutputVariableType::RotationMatrix))
	{
		OutputVariableHomogeneousTransformation([&connector, &markerData](OutputVariableType type, Vector& v)
			{ connector.GetOutputVariableConnector(type, markerData, v); }, value);
	}
	else { connector.GetOutputVariableConnector(variableType, markerData, value); }
}

#endif
