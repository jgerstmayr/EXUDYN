/** ***********************************************************************************************
* @class        CObjectJointSlidingParameters
* @brief        Parameter class for CObjectJointSliding
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-24  07:49:40 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTJOINTSLIDINGPARAMETERS__H
#define COBJECTJOINTSLIDINGPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CObjectJointSlidingParameters
class CObjectJointSlidingParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: marker m0: position or rigid body marker of mass point or rigid body; marker m1: updated marker to Cable2D element, where the sliding joint currently is attached to; must be initialized with an appropriate (global) marker number according to the starting position of the sliding object; this marker changes with time (PostNewtonStep)
    ArrayIndex slidingMarkerNumbers;              //!< AUTO: these markers are used to update marker m1, if the sliding position exceeds the current cable's range; the markers must be sorted such that marker \f$m_{si}\f$ at x=cable(i).length is equal to marker(i+1) at x=0 of cable(i+1)
    Vector slidingMarkerOffsets;                  //!< AUTO: this list contains the offsets of every sliding object (given by slidingMarkerNumbers) w.r.t. to the initial position (0): marker m0: offset=0, marker m1: offset=Length(cable0), marker m2: offset=Length(cable0)+Length(cable1), ...
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData for 1 dataCoordinate showing the according marker number which is currently active and the start-of-step (global) sliding position
    ArrayIndex constrainRotations;                //!< AUTO: flags for locked rotations of marker m0 about its local x-, y- and z-axis: flag=1 locks the rotation, flag=0 lets the sliding body rotate freely about this axis; locking y and z keeps the local x-axis of marker m0 along the slope of the beam and needs a rigid body marker m0; the rotation about x (torsion) can be locked on the ANCF beam, not on the ANCF cable (#2315, #2317)
    ArrayIndex constrainTranslations;             //!< AUTO: flags for constrained translation in x, y and z-direction: if flag=1, add constraint on translation of marker m0 relative to respective axis; flag=0: sliding body can translate freely about this axis; along x-axis this should be usually 0, except for driven motion
    Real axialForce;                              //!< AUTO: ONLY APPLIES if useClassicalFormulation==True; axialForce represents an additional sliding force acting between beam and marker m0 body in axial (beam) direction; this force can be used to drive a body on a beam, but can only be changed with user functions.
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    //! AUTO: default constructor with parameter initialization
    CObjectJointSlidingParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        slidingMarkerNumbers = ArrayIndex();
        slidingMarkerOffsets = Vector();
        nodeNumber = EXUstd::InvalidIndex;
        constrainRotations = ArrayIndex({1,1,1});
        constrainTranslations = ArrayIndex({1,1,1});
        axialForce = 0;
        activeConnector = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectJointSliding
* @brief        DEPRECATED since 1.13.870: removed in 1.15; use ObjectJointCurve on a MarkerBeamCurve over the chain of beam elements. A specialized 3D sliding joint between a list of beam elements - ANCF cable or ANCF beam - (updated marker1) and a position-based or rigid body marker (marker0), which may lock the rotations of marker0 relative to the beam; the data coordinate x[0] provides the current index in slidingMarkerNumbers, and x[1] the local position in the beam element at the beginning of the timestep.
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

//! AUTO: CObjectJointSliding
class CObjectJointSliding: public CObjectConstraint // AUTO:
{
protected: // AUTO:
    static constexpr Index slidingCoordinateIndex = 0; //!< index of alqebraic coordinate
    static constexpr Index forcesStartIndex = 1; //!< starting index of alqebraic coordinates for forces
    static constexpr Index torquesStartIndex = 4; //!< starting index of alqebraic coordinates for torques (if existing)
    CObjectJointSlidingParameters parameters; //! AUTO: contains all parameters for CObjectJointSliding

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectJointSlidingParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectJointSlidingParameters& GetParameters() const { return parameters; }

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

    //! AUTO:  data variables: [0] showing the current (local) index in slidingMarkerNumber list --> providing the cable element active in sliding; coordinate [1] stores the previous sliding coordinate
    virtual Index GetDataVariablesSize() const override
    {
        return 2;
    }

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

    //! AUTO:  flag to be set for connectors, which use DiscontinuousIteration
    virtual bool HasDiscontinuousIteration() const override
    {
        return true;
    }

    //! AUTO:  function called after Newton method; returns a residual error (force)
    virtual Real PostNewtonStep(const MarkerDataStructure& markerDataCurrent, PostNewtonFlags::Type& flags, Real& recommendedStepSize) override;

    //! AUTO:  function called after discontinuous iterations have been completed for one step (e.g. to finalize history variables and set initial values for next step)
    virtual void PostDiscontinuousIterationStep() override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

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

    //! AUTO:  one sliding coordinate, 3 translation, optional: 3 rotation constraints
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

    //! AUTO:  compute the (local) sliding coordinate within the current cable element
    Real ComputeLocalSlidingCoordinate() const;

    //! AUTO:  the sliding coordinate along the chain: the start-of-step value of the data node plus the change in the step
    Real GlobalSlidingCoordinate() const;

    //! AUTO:  the sliding equation is no constraint
    virtual bool IsConstraintEquation(Index localIndex) const override
    {
        return localIndex != slidingCoordinateIndex;
    }

    //! AUTO:  the reaction forces of the position and rotation constraints, without the sliding equation
    virtual bool ComputeReactionForcesConnector(const CSystemData& systemData, TemporaryComputationData& temp, const Vector& reactionForces, Vector& localODE2) const override;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::SlidingCoordinate +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::ConstraintEquation );
    }

};


//! AUTO: the member functions that the declarations of CObjectJointSliding require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectJointSliding::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectJointSliding declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
