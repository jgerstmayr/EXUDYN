/** ***********************************************************************************************
* @class        CObjectJointCurveParameters
* @brief        Parameter class for CObjectJointCurve
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-21  09:02:25 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTJOINTCURVEPARAMETERS__H
#define COBJECTJOINTCURVEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code

//! AUTO: Parameters for class CObjectJointCurveParameters
class CObjectJointCurveParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: marker m0: position or rigid marker of the guided point; marker m1: the curve marker
    Index nodeNumber;                             //!< AUTO: a NodeGenericData with 2 data coordinates: the active segment of the curve (initially -1 for the segment that contains \f$s\f$) and the curve parameter \f$s\f$, given initially and stored after each step
    ArrayIndex constrainRotations;                //!< AUTO: flags for the locked rotations of marker m0 about the tangent, the normal and the binormal of the curve: flag=1 locks the rotation; a lock needs a rigid marker m0
    Real axialForce;                              //!< AUTO: a force on marker m0 along the tangent of the curve, which drives it along the curve; the curve gets the negative; not used with curveCoordinateUserFunction
    Real twist;                                   //!< AUTO: the rotation of the locked axes about the tangent per unit of \f$s\f$, in rad: the axes of the curve frame are turned about the tangent by the angle \f$\tau s\f$ before they are locked, a screw along the curve; 0 for none
    PythonUserFunctionBase< std::function<Real(const MainSystem&,Real,Index)> > curveCoordinateUserFunction;//!< AUTO: a Python function, which prescribes the curve parameter \f$s\f$ as a function of time; 0 for a free \f$s\f$
    Real segmentHysteresis;                       //!< AUTO: must be >= 0; the distance in \f$s\f$ beyond the end of the active segment, from which on the segment is switched after a step
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    //! AUTO: default constructor with parameter initialization
    CObjectJointCurveParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        constrainRotations = ArrayIndex({0,0,0});
        axialForce = 0;
        twist = 0;
        curveCoordinateUserFunction = 0;
        segmentHysteresis = 0;
        activeConnector = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectJointCurve
* @brief        A joint that keeps the point of a position or rigid marker m0 on the curve of a curve marker m1 (MarkerRigidCurve, MarkerBeamCurve, MarkerSuperElementCurve), at the curve parameter \f$s\f$, a coordinate of the joint; the rotations of marker m0 about the tangent, the normal and the binormal of the curve can be locked. The data node holds the active segment of the curve and \f$s\f$ at the start of the step.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

//! AUTO: CObjectJointCurve
class CObjectJointCurve: public CObjectConstraint // AUTO:
{
protected: // AUTO:
    CObjectJointCurveParameters parameters; //! AUTO: contains all parameters for CObjectJointCurve
    mutable Index activeSegment;                  //!< AUTO: the segment of the curve in the equations and the coordinates of the joint, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    mutable Real initialCurveCoordinate;          //!< AUTO: the initial curve parameter, from the data node at Assemble, for an initial segment -1

public: // AUTO:
    static constexpr Index curveCoordinateIndex = 0; //!< index of the algebraic coordinate of the change of s in the step
    static constexpr Index forcesStartIndex = 1; //!< first algebraic coordinate of the forces
    static constexpr Index torquesStartIndex = 4; //!< first algebraic coordinate of the torques (with rotation constraints)
    //! AUTO: default constructor with parameter initialization
    CObjectJointCurve()
    {
        activeSegment = EXUstd::InvalidIndex;
        initialCurveCoordinate = 0.;
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectJointCurveParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectJointCurveParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.curveCoordinateUserFunction);
    }

    //! AUTO:  default (read) function to return Marker numbers
    virtual const ArrayIndex& GetMarkerNumbers() const override
    {
        return parameters.markerNumbers;
    }

    //! AUTO:  default (write) function to return Marker numbers
    virtual ArrayIndex& GetMarkerNumbers() override
    {
        return parameters.markerNumbers;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        CHECKandTHROW(localIndex == 0, __EXUDYN_invalid_local_node);
        return parameters.nodeNumber;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        parameters.nodeNumber=nodeNumber;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return 1;
    }

    //! AUTO:  data variables: [0] the active segment of the curve, [1] the curve parameter at the start of the step
    virtual Index GetDataVariablesSize() const override
    {
        return 2;
    }

    //! AUTO:  the position equations, global
    virtual bool GetLocalNewtonFrameEquations(Index& firstRow, Index& numberOfRows) const override
    {
        firstRow = forcesStartIndex; numberOfRows = 3; return true;
    }

    //! AUTO:  the frame of the curve at s
    virtual bool GetLocalNewtonFrameRotation(Matrix3D& rotation) const override;

    //! AUTO:  true if the connector uses a penalty formulation; false if the constraint uses Lagrange multipliers
    virtual bool IsPenaltyConnector() const override
    {
        return false;
    }

    //! AUTO:  Computational function: compute algebraic equations and write residual into 'algebraicEquations'; velocityLevel: equation provided at velocity level
    virtual void ComputeAlgebraicEquations(Vector& algebraicEquations, const MarkerDataStructure& markerData, Real t, bool velocityLevel = false) const override;

    //! AUTO:  compute derivative of algebraic equations w.r.t. ABRV:ODE2, ABRV:ODE2 time derivatives, ABRV:ODE1 and ABRV:AE coordinates in jacobian [flags ODE2_t_AE_function, AE_AE_function, etc. need to be set in GetAvailableJacobians()]; jacobianODE2[_t] has dimension GetAlgebraicEquationsSize() x GetODE2Size() ; q are the system coordinates; markerData provides according marker information to compute jacobians
    virtual void ComputeJacobianAE(ResizableMatrix& jacobian_ODE2, ResizableMatrix& jacobian_ODE2_t, ResizableMatrix& jacobian_ODE1, ResizableMatrix& jacobian_AE, const MarkerDataStructure& markerData, Real t) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::AE_ODE2 + JacobianType::AE_ODE2_function + JacobianType::AE_AE + JacobianType::AE_AE_function);
    }

    //! AUTO:  the reaction forces of the constraints g and h, without the equation of s
    virtual bool ComputeReactionForcesConnector(const CSystemData& systemData, TemporaryComputationData& temp, const Vector& reactionForces, Vector& localODE2) const override;

    //! AUTO:  Write (Reference) access to:the segment of the curve in the equations and the coordinates of the joint, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    void SetActiveSegment(const Index& value) { activeSegment = value; }
    //! AUTO:  Read (Reference) access to:the segment of the curve in the equations and the coordinates of the joint, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    const Index& GetActiveSegment() const { return activeSegment; }
    //! AUTO:  Read (Reference) access to:the segment of the curve in the equations and the coordinates of the joint, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    Index& GetActiveSegment() { return activeSegment; }

    //! AUTO:  Write (Reference) access to:the initial curve parameter, from the data node at Assemble, for an initial segment -1
    void SetInitialCurveCoordinate(const Real& value) { initialCurveCoordinate = value; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter, from the data node at Assemble, for an initial segment -1
    const Real& GetInitialCurveCoordinate() const { return initialCurveCoordinate; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter, from the data node at Assemble, for an initial segment -1
    Real& GetInitialCurveCoordinate() { return initialCurveCoordinate; }

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionCurveCoordinate(Real& curveCoordinate, const MainSystemBase& mainSystem, Real t) const;

    //! AUTO:  the segment of the curve marker m1, which selects its coordinates
    virtual Index GetCurveSegment(Index localMarker) const override
    {
        return (localMarker == 1) ? ActiveSegment() : EXUstd::InvalidIndex;
    }

    //! AUTO:  flag to be set for connectors, which use DiscontinuousIteration
    virtual bool HasDiscontinuousIteration() const override
    {
        return true;
    }

    //! AUTO:  function called after Newton method; returns a residual error (force)
    virtual Real PostNewtonStep(const MarkerDataStructure& markerDataCurrent, PostNewtonFlags::Type& flags, Real& recommendedStepSize) override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

    //! AUTO:  empty if the constraint, with its current parameters and user functions, is evaluated completely by a solver that takes the constraints at levels; else what the solver leaves out and what to do, and errorType if it is not PyErrorType::modelError
    virtual STDstring ConstraintLevelError(ConstraintLevels::Type levels, PyErrorType& errorType) const override;

    //! AUTO:  the equation of s is no constraint, unless s is prescribed
    virtual bool IsConstraintEquation(Index localIndex) const override
    {
        return localIndex != curveCoordinateIndex || parameters.curveCoordinateUserFunction;
    }

    //! AUTO:  provide requested markerType for connector; for different markerTypes in marker0/1 => set to ::_None
    virtual Marker::Type GetRequestedMarkerType() const override
    {
        return Marker::_None;
    }

    //! AUTO:  return object type (for node treatment in computation)
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Connector + (Index)CObjectType::Constraint);
    }

    //! AUTO:  the change of the curve parameter, 3 positions, optionally 3 rotations
    virtual Index GetAlgebraicEquationsSize() const override
    {
        return 4 + 3*HasRotationConstraints();
    }

    //! AUTO:  return if connector is active-->speeds up computation
    virtual bool IsActive() const override
    {
        return parameters.activeConnector;
    }

    //! AUTO:  add 3 rotation constraints if any is non-zero
    bool HasRotationConstraints() const
    {
        return !(parameters.constrainRotations==0);
    }

    //! AUTO:  the curve parameter s: the start-of-step value of the data node plus the change in the step; the stored value for the visualization
    Real CurveCoordinate(ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  the active segment of the curve, from the data node
    Index ActiveSegment(ConfigurationType configuration = ConfigurationType::Current) const;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::SlidingCoordinate +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::Torque +
            (Index64)OutputVariableType::ConstraintEquation );
    }

};


//! AUTO: the member functions that the declarations of CObjectJointCurve require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectJointCurve::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectJointCurve declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
