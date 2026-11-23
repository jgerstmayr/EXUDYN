/** ***********************************************************************************************
* @class        CObjectContactCurveCurveParameters
* @brief        Parameter class for CObjectContactCurveCurve
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-23  19:03:08 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONTACTCURVECURVEPARAMETERS__H
#define COBJECTCONTACTCURVECURVEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
#include "ImplObjects/CurveContact.h"

//! AUTO: Parameters for class CObjectContactCurveCurveParameters
class CObjectContactCurveCurveParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: the two curve markers, the axes of the tubes; the line contact integrates along curve 0
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with numberOfDataCoordinates = 5: data[0] the active segment of curve 0 (-1: the segment that contains data[1]), data[1] the curve parameter of the closest point on curve 0, data[2] and data[3] the same for curve 1, initially near the closest points, data[4] the gap
    Real curveRadius0;                            //!< AUTO: must be >= 0; radius of the tube about curve 0 [SI:m]
    Real curveRadius1;                            //!< AUTO: must be >= 0; radius of the tube about curve 1 [SI:m]
    Real contactStiffness;                        //!< AUTO: must be >= 0; stiffness of the point contact [SI:N/m]
    Real contactDamping;                          //!< AUTO: must be >= 0; damping of the point contact [SI:N/(m/s)]
    Real lineContactStiffness;                    //!< AUTO: must be >= 0; stiffness of the line contact per unit length of curve 0 [SI:N/m^2]
    Real lineContactDamping;                      //!< AUTO: must be >= 0; damping of the line contact per unit length of curve 0 [SI:N/(m^2/s)]
    Real lineContactLength;                       //!< AUTO: must be >= 0; the length of the window along curve 0, about its closest point, over which the line contact is integrated [SI:m]; 0: point contact only
    Index numberOfIntegrationPoints;              //!< AUTO: must be > 0; the number of points of the line contact, the midpoints of equal parts of the window, at most 32
    Real lineContactAngle;                        //!< AUTO: must be >= 0; the crossing angle below which the contact is a line contact only [SI:rad]
    Real pointContactAngle;                       //!< AUTO: must be >= 0; the crossing angle above which the contact is a point contact only [SI:rad]; between the two the forces are blended linearly
    Real segmentHysteresis;                       //!< AUTO: must be >= 0; the distance in a curve parameter beyond the end of its active segment, from which on the segment is switched after a step
    Real dynamicFriction;                         //!< AUTO: must be >= 0; dynamic friction coefficient of the regularized dry friction, of the point and the line contact
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit velocity [m/s] up to which the friction is proportional to the tangential velocity (regularization), see StribeckFunction in exudyn.physics (named regVel there!), [](#sec-module-physics)
    Real contactStiffnessExponent;                //!< AUTO: must be > 0; exponent of the penetration in the normal contact law, of the point and the line contact [SI:1]
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1] of the impact models (impactModel); must be > 0
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; lower bound of the impact velocity in the impact models [SI:m/s]
    ContactImpactModel impactModel;               //!< AUTO: the impact model, see ContactImpactModel: Linear (only the linear damping), HuntCrossley or GonthierCarvalhoMartins; the integers 0, 1, 2 are accepted as well; the linear damping is added in all models
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    PythonUserFunctionBase< std::function<StdVector3D(const MainSystem&,Real,Index,Real,Real,StdVector3D,StdVector3D,Real)> > contactForceUserFunction;//!< AUTO: A Python function which replaces the contact law and returns the contact force on curve 0 at a contact point, per unit length at the points of the line contact; the contact parameters of the item are then not used; see description below
    //! AUTO: default constructor with parameter initialization
    CObjectContactCurveCurveParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        curveRadius0 = 0.;
        curveRadius1 = 0.;
        contactStiffness = 0.;
        contactDamping = 0.;
        lineContactStiffness = 0.;
        lineContactDamping = 0.;
        lineContactLength = 0.;
        numberOfIntegrationPoints = 8;
        lineContactAngle = 0.1;
        pointContactAngle = 0.2;
        segmentHysteresis = 0;
        dynamicFriction = 0.;
        frictionProportionalZone = 0.001;
        contactStiffnessExponent = 1.;
        restitutionCoefficient = 1.;
        minimumImpactVelocity = 0.;
        impactModel = ContactImpactModel::Linear;
        activeConnector = true;
        contactForceUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CObjectContactCurveCurve
* @brief        A penalty contact between two tubes, two curve markers with a radius each: point contact at the closest points of the two curves where they cross at a large angle, line contact along a part of curve 0 where they are nearly parallel, blended in between; the closest points found by a local Newton iteration in both curve parameters; rigid and deformable curves. Contact law, impact models and friction as for ObjectContactSphereCurve, or a contact force user function.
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

//! AUTO: CObjectContactCurveCurve
class CObjectContactCurveCurve: public CObjectConnector // AUTO:
{
protected: // AUTO:
    static constexpr Index nDataVariables = 7; //!< the data variables of the node
    static constexpr Index dataIndexSegment0 = 0; //!< the active segment of curve 0
    static constexpr Index dataIndexCurveParameter0 = 1; //!< the curve parameter of the closest point on curve 0
    static constexpr Index dataIndexSegment1 = 2; //!< the active segment of curve 1
    static constexpr Index dataIndexCurveParameter1 = 3; //!< the curve parameter of the closest point on curve 1
    static constexpr Index dataIndexGap = 4; //!< the gap at the closest points
    static constexpr Index dataIndexVtangent = 5; //!< the norm of the tangential velocity at the closest points
    static constexpr Index dataIndexImpactVel = 6; //!< the impact velocity of the last impact
    static constexpr Index maxIntegrationPoints = 16; //!< the largest number of integration points of the line contact
    CObjectContactCurveCurveParameters parameters; //! AUTO: contains all parameters for CObjectContactCurveCurve
    mutable Index activeSegment0;                 //!< AUTO: the segment of curve 0 in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    mutable Index activeSegment1;                 //!< AUTO: the segment of curve 1, as activeSegment0
    mutable Real initialCurveCoordinate0;         //!< AUTO: the initial curve parameter on curve 0, from the data node at Assemble, for an initial segment -1
    mutable Real initialCurveCoordinate1;         //!< AUTO: the initial curve parameter on curve 1, as initialCurveCoordinate0

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CObjectContactCurveCurve()
    {
        activeSegment0 = EXUstd::InvalidIndex;
        activeSegment1 = EXUstd::InvalidIndex;
        initialCurveCoordinate0 = 0.;
        initialCurveCoordinate1 = 0.;
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactCurveCurveParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactCurveCurveParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.contactForceUserFunction);
    }

    //! AUTO:  return true, if object has a computation user function
    virtual bool HasUserFunction() const override
    {
        return (parameters.contactForceUserFunction!=0);
    }

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionForce(Vector3D& force, const MainSystemBase& mainSystem, Real t, Real gap, Real gap_t, const Vector3D& normal, const Vector3D& tangentialVelocity, Real impactVelocity) const;

    //! AUTO:  Write (Reference) access to:the segment of curve 0 in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    void SetActiveSegment0(const Index& value) { activeSegment0 = value; }
    //! AUTO:  Read (Reference) access to:the segment of curve 0 in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    const Index& GetActiveSegment0() const { return activeSegment0; }
    //! AUTO:  Read (Reference) access to:the segment of curve 0 in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    Index& GetActiveSegment0() { return activeSegment0; }

    //! AUTO:  Write (Reference) access to:the segment of curve 1, as activeSegment0
    void SetActiveSegment1(const Index& value) { activeSegment1 = value; }
    //! AUTO:  Read (Reference) access to:the segment of curve 1, as activeSegment0
    const Index& GetActiveSegment1() const { return activeSegment1; }
    //! AUTO:  Read (Reference) access to:the segment of curve 1, as activeSegment0
    Index& GetActiveSegment1() { return activeSegment1; }

    //! AUTO:  Write (Reference) access to:the initial curve parameter on curve 0, from the data node at Assemble, for an initial segment -1
    void SetInitialCurveCoordinate0(const Real& value) { initialCurveCoordinate0 = value; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter on curve 0, from the data node at Assemble, for an initial segment -1
    const Real& GetInitialCurveCoordinate0() const { return initialCurveCoordinate0; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter on curve 0, from the data node at Assemble, for an initial segment -1
    Real& GetInitialCurveCoordinate0() { return initialCurveCoordinate0; }

    //! AUTO:  Write (Reference) access to:the initial curve parameter on curve 1, as initialCurveCoordinate0
    void SetInitialCurveCoordinate1(const Real& value) { initialCurveCoordinate1 = value; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter on curve 1, as initialCurveCoordinate0
    const Real& GetInitialCurveCoordinate1() const { return initialCurveCoordinate1; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter on curve 1, as initialCurveCoordinate0
    Real& GetInitialCurveCoordinate1() { return initialCurveCoordinate1; }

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

    //! AUTO:  data (history) variable simplifies contact switching for implicit time integration and Newton method
    virtual Index GetDataVariablesSize() const override
    {
        return nDataVariables;
    }

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs, const MarkerDataStructure& markerData) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t);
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

    //! AUTO:  true if the connector uses a penalty formulation; false if the constraint uses Lagrange multipliers
    virtual bool IsPenaltyConnector() const override
    {
        return true;
    }

    //! AUTO:  the segment of the curve marker localMarker, which selects its coordinates
    virtual Index GetCurveSegment(Index localMarker) const override
    {
        return ActiveSegment(localMarker);
    }

    //! AUTO:  the active segment of curve localMarker: the member for the current configuration, else from the data node
    Index ActiveSegment(Index localMarker, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  the closest points, the gap, the normal, the crossing angle, and the forces of the point and the line contact with the curve data at their points; with contactFromData the contact and the friction regime of the point contact from the data node
    void ComputeContact(const LinkedDataVector& data, bool computeJacobian, ConfigurationType configuration, CurveContactPair& contact, Real t, bool contactFromData) const;

    //! AUTO:  the force on curve 0 of a contact point in contact, by the contact law or the user function
    void ContactPointForce(Real gap, const Vector3D& normal, const Vector3D& deltaV, Real stiffness, Real damping, bool frictionFromData, bool frictionRegularizedRegion, Real impactVelocity, Real t, ConfigurationType configuration, Vector3D& fVec) const;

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
        return (CObjectType)((Index)CObjectType::Connector);
    }

    //! AUTO:  return if connector is active-->speeds up computation
    virtual bool IsActive() const override
    {
        return parameters.activeConnector;
    }

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Distance +
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Coordinates +
            (Index64)OutputVariableType::Rotation +
            (Index64)OutputVariableType::Director1 +
            (Index64)OutputVariableType::Force );
    }

};


//! AUTO: the member functions that the declarations of CObjectContactCurveCurve require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactCurveCurve::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactCurveCurve declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
