/** ***********************************************************************************************
* @class	    CObject
* @brief		Computational objects; objects obtain their coordinates from nodes or they are linked to objects via markers
* @details		Details:
 				- ...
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
#ifndef COBJECT__H
#define COBJECT__H

#include "Utilities/ReleaseAssert.h"
#include <initializer_list>
#include "Utilities/BasicDefinitions.h" //defines Real

#include "Utilities/ResizableArray.h"	//includes SlimArray.h and BasicFunctions.h
#include "Linalg/Matrix.h" 
#include "Linalg/LinkedDataVector.h"	//includes SlimVector.h and Vector.h
//#include "Utilities/ObjectContainer.h"	
#include "Main/OutputVariable.h" 

#include "System/CNode.h" 

class CSystemData;
class TemporaryComputationData;
class NumericalDifferentiationSettings;


//! Connectors link two bodies (e.g. by means of spring), constraints are Lagrange-multiplier based, FiniteElement additionally has shape functions, etc.
//! Body: contains its own node(s); finiteElement: connects several nodes; connectors: based on markers
enum class CObjectType {
	_None = 0, //marks that no type is used
	Ground = 1 << 1,		//!< Ground (is also a Body) can connect to other bodies, but has not DOF
	Constraint = 1 << 2,	//!< Lagrange-multiplier based, leads to algebraic equations
	Connector = 1 << 3,		//!< Connects two objects (usually bodies); can be a spring-damper, but also a constraint
	Body = 1 << 4,			//!< has mass; measure position and velocity; forces can be applied
	SingleNoded = 1 << 5,	//!< does not connect nodes ==> limited nodal connectivity
	MultiNoded = 1 << 6,	//!< connects nodes (e.g. spring-damper or finite element)
	FiniteElement = 1 << 7, //!< object is flexible, nodal interpolation
	SuperElement = 1 << 8,  //!< object contains larger set of nodes and more complicated access functions, e.g., FFRF element, etc.
	KinematicTree = 1 << 9,  //!< object contains local links, derived from SuperElement
	EndOfEnumList = 1 << 10  //!< KEEP THIS AS THE (2^i) MAXIMUM OF THE ENUM LIST!!!
//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
//keep these lists synchronized with PybindModule.cpp lists
};

//! temporary structure for computation of jacobian (e.g. temporary matrices or vectors)
class JacobianTemp {
public:
	ResizableMatrix localJacobian;
	ResizableMatrix matrix0;
	ResizableMatrix matrix1;
};

class CObject;
class CSystemData;
class UserFunctionBase;

//! this is a class belonging to CObject, which can be used to derive object-specific special functions, to be called under certain events (e.g. start of time step)
class SpecialObjectFunctionsContainer
{
private:

public:
    //==>special functionality added via a pointer to object
    virtual void StartTimeStep(CObject*) {}; //function is called when computation of time step is started
    virtual void EndTimeStep(CObject*) {}; //function is called when computation of time step is finished
    virtual void SimulationFinished(CObject*) {}; //function is called after computation has finished (e.g. in order to free memory, write results, close connections, etc.)
    virtual void SimulationStarted(CObject*) {}; //function is called before computation has been started (e.g. in order to allocate memory, open connections, etc.)
    //virtual Real PostNewtonStep(CObject*) { return 0; }; //moved to object ...
    //virtual void PostprocessingStep(CObject*) {};
};

class CObject
{
private:
	Index objectNumber = -1;  //!< the number in the system; set and changed by CSystemData only (#3012)
	friend class CSystemData;
	void SetObjectNumber(Index number) { objectNumber = number; }

protected:
    SpecialObjectFunctionsContainer* SpecialObjectFunctions() { return nullptr; }

    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // LOCAL VARIABLES
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//remove this in future: CObject functions should get nodal coordinates (pos+vel+acc) per node
	CSystemData* cSystemData; //needs to be initialized during Object Factory

public:
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // CONSTRUCTOR, DESTRUCTOR, INITIALIZATION
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    CObject() {DefaultInitialization();}
	virtual ~CObject() {/* delete SpecialObjectFunctions */} //added for correct deletion of derived classes

    //! sets object back to default state
    virtual void DefaultInitialization() {cSystemData = 0;};

    //! get an exact clone of *this, must be implemented in all derived classes! Necessary for better handling in ObjectContainer
    virtual CObject* GetClone() const {return new CObject(*this);}

    virtual void Print(std::ostream& os) const {
        os << "CObject(";
        os << ")";
    }

	//! access to CSystemData; only const functions shall be called
	//  - used to provide computational data and nodeNumbers to CNode* information
	//  - use this access rarely, as it introduces deeper coupling of objects into system!
	CSystemData* GetCSystemData() const { return cSystemData; }
	void SetCSystemData(CSystemData* cSystemDataInit) { cSystemData = cSystemDataInit; }

	//! the number of this object in the system, from the moment it is added; DeleteObject renumbers the objects after it,
	//! and nothing else moves an object in CSystemData (#2995, #3012)
	Index GetObjectNumber() const { return objectNumber; }

	//! function which is called, if parameters have changed; this should e.g. tell if precomputed values need to be re-computed; is called in MainObject::SetWithDictionary(...)
	virtual void ParametersHaveChanged() {} //default: do nothing

	//! an object that keeps a state shared by its markers, e.g. the frames of ObjectKinematicTree, which CSystem::PreComputeItems
	//! validates serially before the parallel loops (#3229)
	virtual bool HasPreCompute() const { return false; }
	//! validate that state for the current configuration
	virtual void PreCompute() const {}

	//! function to be overwritten, if object has user function
	virtual bool HasUserFunction() const { return false; }
	//! a body with data coordinates that a post-Newton step updates, as ObjectGenericDAE (#3195); the connectors have
	//! their PostNewtonStep of their markers
	virtual bool HasPostNewtonStepBody() const { return false; }
	//! the post-Newton step of such a body: updates its data coordinates, returns the discontinuous error and a
	//! recommended step size (< 0: none)
	virtual Real PostNewtonStepBody(Real& recommendedStepSize) { recommendedStepSize = -1.; return 0.; }
	//! the user functions of the item, for the lists of the parallel loops (#2978); the generated items with user functions list them
	virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const {}

	//! false where the object cannot compute its PotentialEnergy with its current parameters, e.g. with a user function
	//! defining its force (#2202); mbs.Inspect then does not list it (#2203)
	virtual bool PotentialEnergyAvailable() const { return true; }

	//! the frames that the object gives to its nodes for the modified Newton in the local frame
	//! (newton.modifiedNewtonInLocalFrame), taken by the nodes without a frame of their own: the rotation of the body and,
	//! if nodeRotations is not empty, one rotation per node; returns n, the local nodes 0, ..., n-1 take them; 0: none
	virtual Index GetLocalNewtonFrameNodes(ConfigurationType configuration, Matrix3D& bodyRotation, std::vector<Matrix3D>& nodeRotations) const { return 0; }

    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // SYSTEM FUNCTIONS
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	
	//! distinguish between different body types for management in CSystem
	virtual CObjectType GetType() const { CHECKandTHROWstring("ERROR: illegal call to CObject::GetType"); return CObjectType::_None; }

	//! Return true, if object will be computed (used to deactivate objects/contacts without computational overhead)
	virtual bool IsActive() const { return true; }

	//! get number of computational coordinates (without data variables)
    virtual Index GetNumberOfCoordinates() const { return 2*GetODE2Size()+ GetODE1Size() + GetAlgebraicEquationsSize(); } //completely depends on nodes
    virtual Index GetODE1Size() const { return 0; } //completely depends on nodes
    virtual Index GetODE2Size() const { return 0; } //completely depends on nodes
    virtual Index GetAlgebraicEquationsSize() const { return 0; } //depends on constaint type; may depend on node (e.g. Euler parameter constraint)
    virtual Index GetDataVariablesSize() const { return 0; } //usually depends on object (e.g. finite element / plasticity)

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	// nodes access; provided in final class!
	// for connectors: only used for data coordinates!!

	//! local to global node number transformation
	//! true if the access functions (position, rotation, ...) evaluate user functions, as ObjectUserBody does: the
	//! object and what depends on it are drawn in the main thread (#3003)
	virtual bool AccessFunctionsCallUserFunctions() const { return false; }

	virtual Index GetNodeNumber(Index localIndex) const
	{
		CHECKandTHROWstring("ERROR: illegal call to CObject::GetNodeNumber");
		return EXUstd::InvalidIndex;
	}
	//! local to global node number transformation
	virtual void SetNodeNumber(Index localIndex, Index nodeNumber)
	{
		CHECKandTHROWstring("ERROR: illegal call to CObject::SetNodeNumber");
	}
	//! number of nodes
	virtual Index GetNumberOfNodes() const { return 0; }
	//before: {	CHECKandTHROWstring("ERROR: illegal call to CObject::GetNumberOfNodes"); return EXUstd::InvalidIndex;	}

	//access to CNode
	virtual CNode*& GetCNode(Index localIndex);

	virtual const CNode* GetCNode(Index localIndex) const;

	// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // Computation FUNCTIONS
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

    //! compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'; time t not provided, as nodes can obtain time from CData
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeODE2LHS"); }

    //! compute right-hand-side (RHS) of first order ordinary differential equations (ODE) to 'ode1Rhs', which has dimension GetODE1Size()
    virtual void ComputeODE1RHS(Vector& ode1Rhs) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeODE1LHS"); }
    //??compute derivative of left-hand-side (LHS) w.r.t q of second order ordinary differential equations (ODE) to 'ode2Lhs', which has dimension GetODE1Size() x GetODE1Size(); this is the tangent (stiffness) matrix; q are the system coordinates
    //??virtual void ComputeODE1LHS_q(Matrix& ode2Lhs, const Vector& q) {}

    //! ONLY for BODIES with AE: compute algebraic equations to 'algebraicEquations', which has dimension GetAlgebraicEquationsSize(); q are the system coordinates
    virtual void ComputeAlgebraicEquations(Vector& algebraicEquations, bool useIndex2 = false) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeAlgebraicEquations"); }

	//! return the available jacobian types (can be combined with 2^i enum flags); default: no jacobians ==> computed numerically
	virtual JacobianType::Type GetAvailableJacobians() const { return JacobianType::_None; }

    // compute derivative of left-hand-side (LHS) w.r.t q of second order ordinary differential equations (ODE) [optional w.r.t. ODE2_t variables as well, if flag ODE2_ODE2_t_function set in GetAvailableJacobians()]; jacobian [and jacobianODE2_t] has dimension GetODE2Size() x GetODE2Size(); this is the local tangent stiffness matrix;
    //OLD: virtual void ComputeJacobianODE2_ODE2(ResizableMatrix& jacobian, ResizableMatrix& jacobian_ODE2_t) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeODE2LHSJacobian"); }

	//! compute derivative of left-hand-side (LHS) w.r.t q of second order ordinary differential equations (ODE) 
	//! combined computation w.r.t. ODE2 and ODE2\_t variables jacobian has dimension GetODE2Size() x GetODE2Size(); 
	//! in sparse mode, the jacobianODE2 MUST include the ltg transformation for (row/column) indices!
	//! this is the local tangent stiffness matrix;
	virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const {CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeJacobianODE2_ODE2");}

	//! the object's own local Jacobian of its ODE2 rows, factorODE2 d(LHS)/dq + factorODE2_t d(LHS)/dq_t, into
	//! temp.jacobianODE2Container (#3201); called if GetAvailableJacobians() names the ODE2 Jacobian functions; false:
	//! none for these settings, and the system differentiates the object numerically. Default: ComputeJacobianODE2_ODE2;
	//! a connector computes it on the connector interface or by its marker data
	virtual bool ComputeLocalJacobianODE2(const CSystemData& systemData, TemporaryComputationData& temp,
		const NumericalDifferentiationSettings& numDiff, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2) const;

	//! the number of tasks the object gives the parallel loops of the system - the residual, the ODE2 Jacobian and the
	//! mass matrix (#3530); default 1: the object is one task, computed by ComputeODE2LHS, ComputeLocalJacobianODE2 and
	//! ComputeMassMatrix. An object with more, e.g. a mesh by blocks of elements, computes each task by the *Task
	//! functions, which the system calls only in its parallel loops; serially it calls the functions of the whole object
	virtual Index NumberOfTasks() const { return 1; }

	//! task 'task' of the ODE2 left-hand side, ADDED to sparseVector in the global indices of ltgODE2; plus M q_tt of
	//! the task if systemAccelerations != nullptr (#3500, #3530)
	virtual void ComputeODE2LHSTask(Index task, const ArrayIndex& ltgODE2, const Vector* systemAccelerations,
		EXUmath::SparseVector& sparseVector) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeODE2LHSTask"); }

	//! task 'task' of the ODE2 Jacobian, factorODE2 d(LHS)/dq + factorODE2_t d(LHS)/dq_t, APPENDED to triplets in the
	//! global indices of ltgODE2 (#3530); the object has its own analytic ODE2 Jacobian, by ODE1 coordinates only by AppendJacobianODE2_ODE1
	virtual void ComputeJacobianODE2Task(Index task, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2,
		SparseTripletVector& triplets) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeJacobianODE2Task"); }

	//! the object's own local Jacobian of its algebraic equations (#3201): the blocks by the ODE2 coordinates and
	//! velocities, the ODE1 and the AE coordinates into temp.localJacobianAE_ODE2, ..._ODE2_t, ..._ODE1, ..._AE, the
	//! blocks filled in filledJacobians; usesVelocityLevel: the equations are at velocity level, so that the reaction
	//! forces are dC/dq_t^T lambda. Default: ComputeJacobianAE of a body with algebraic equations; a constraint computes
	//! it on the connector interface or by its marker data
	virtual void ComputeLocalJacobianAE(const CSystemData& systemData, TemporaryComputationData& temp, bool& usesVelocityLevel,
		JacobianType::Type& filledJacobians) const;

	//! the analytic Jacobian of the ODE1 right-hand side by the local ODE1 coordinates (GetODE1Size() x GetODE1Size()), called if
	//! the flag ODE1_ODE1_function is set; by the local ODE2 coordinates and velocities (GetODE1Size() x GetODE2Size()) if
	//! ODE1_ODE2_function and ODE1_ODE2_t_function are set, else these two are not touched (#3143)
	virtual void ComputeJacobianODE1RHS(ResizableMatrix& jacobianODE1, ResizableMatrix& jacobianODE2, ResizableMatrix& jacobianODE2_t) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeJacobianODE1RHS"); }

	//! the analytic Jacobian of the ODE2 left-hand side by the local ODE1 coordinates (local ODE2 size x GetODE1Size()), called if
	//! the flag ODE2_ODE1_function is set (#3143), right after the object's ODE2 Jacobian, whose marker Jacobians a
	//! connector finds in temp.markerTemp (#3201)
	virtual void ComputeJacobianODE2_ODE1(const CSystemData& systemData, TemporaryComputationData& temp, ResizableMatrix& jacobian) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeJacobianODE2_ODE1"); }

	//! the sparse form of ComputeJacobianODE2_ODE1, for an object whose block is sparse, as a mesh with the temperatures
	//! as ODE1 coordinates (#3916): factorODE1 d(LHS)/dy of the task 'task' (-1: the whole object) APPENDED to triplets,
	//! in the indices of the system Jacobian - the ODE2 rows, the ODE1 columns after the ODE2 ones; false: not
	//! available, then the system calls ComputeJacobianODE2_ODE1
	virtual bool AppendJacobianODE2_ODE1(Index task, Real factorODE1, SparseTripletVector& triplets) const { return false; }

	//! the sparse form of ComputeJacobianODE1RHS (#3916): factorODE1 dF/dy + factorODE2 dF/dq + factorODE2_t dF/dq_t of
	//! the ODE1 right-hand side F, APPENDED to triplets in the indices of the system Jacobian - the ODE1 rows and columns
	//! after the ODE2 ones; false: not available, then the system calls ComputeJacobianODE1RHS or differentiates
	//! numerically
	virtual bool AppendJacobianODE1RHS(Real factorODE2, Real factorODE2_t, Real factorODE1, SparseTripletVector& triplets) const { return false; }

    //! compute derivative of algebraic equations w.r.t. ODE2 in jacobian_ODE2 [and w.r.t. ODE2_t coordinates in jacobian_ODE2_t if flag ODE2_t_AE_function is set] [and w.r.t. ODE1 coordinates in jacobian_ODE1 if flag ODE1_AE_function is set] [and w.r.t. AE coordinates if flag AE_AE_function is set in GetAvailableJacobians()]; jacobian[_t] has dimension GetAlgebraicEquationsSize() x GetODE2Size(); q are the system coordinates
    virtual void ComputeJacobianAE(ResizableMatrix& jacobian_ODE2, ResizableMatrix& jacobian_ODE2_t, ResizableMatrix& jacobian_ODE1, ResizableMatrix& jacobian_AE) const { CHECKandTHROWstring("ERROR: illegal call to CObject::ComputeJacobianAE"); }

    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // ACCESS FUNCTIONS
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//! get available access function types for forces and constraints (action of lagrange multipliers)
    virtual AccessFunctionType GetAccessFunctionTypes() const { CHECKandTHROWstring("ERROR: illegal call to CObject::GetAccessFunctionTypes"); return AccessFunctionType::_None; }
	//! get available output variable types for constraints and for sensors
	virtual OutputVariableType GetOutputVariableTypes() const { CHECKandTHROWstring("ERROR: illegal call to CObject::GetOutputVariableTypes"); return OutputVariableType::_None; }
	//! the names of the components of an output variable, e.g. of Info: the default names of the sensor values for the
	//! legends; empty, where the item gives none (#4115)
	virtual StringList GetOutputVariableComponentNames(OutputVariableType variableType) const { return StringList(); }

	//! get access function 'accessType' in (matrix) value
	virtual void GetAccessFunction(AccessFunctionType accessType, Matrix& value) const { CHECKandTHROWstring("ERROR: illegal call to CObject::GetAccessFunction"); }
	//! get output variable 'variableType' in (vector) value
	virtual void GetOutputVariable(OutputVariableType variableType, Vector& value, ConfigurationType configuration) const { CHECKandTHROWstring("ERROR: illegal call to CObject::GetOutputVariable"); } //configuration not needed in general objects!

    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // OTHER FUNCTIONS
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//! do initialization before object-node-list is created
    virtual void PreAssemble() { } 
	//! do initialization after global assembly has been finished and object-node-list is created
    virtual void PostAssemble() { }


};

//! the ostream operator<< is only defined in base class and calls the Print(...) method of the derived class; this calls the correct method also in the ResizableArray<CObject*>
inline std::ostream& operator<<(std::ostream& os, const CObject& object) {
    object.Print(os);
    return os;
}


#endif
