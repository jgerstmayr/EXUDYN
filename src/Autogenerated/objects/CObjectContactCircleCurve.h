/** ***********************************************************************************************
* @class        CObjectContactCircleCurveParameters
* @brief        Parameter class for CObjectContactCircleCurve
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-16  19:42:51 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONTACTCIRCLECURVEPARAMETERS__H
#define COBJECTCONTACTCIRCLECURVEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code

//! AUTO: Parameters for class CObjectContactCircleCurveParameters
class CObjectContactCircleCurveParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers: a rigid marker (marker 0), the center and frame of the circle, and a curve marker (marker 1), the axis of the tube
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with numberOfDataCoordinates = 5: data[0] the active segment of the curve (-1: the segment that contains data[1]), data[1] the curve parameter of the closest point, initially near the circle, data[2] the gap, data[3] the norm of the tangential velocity, data[4] the impact velocity of the last post Newton step
    Real circleRadius;                            //!< AUTO: must be > 0; radius of the circle [SI:m]
    Vector3D circleAxis;                          //!< AUTO: the axis of the circle in the frame of marker 0, normalized [SI:1]
    Real rimRadius;                               //!< AUTO: must be >= 0; radius of the round rim about the circle, the tube radius of a torus [SI:m]; 0: a sharp rim
    Real curveRadius;                             //!< AUTO: must be >= 0; radius of the tube about the curve [SI:m]; 0: the curve itself, a wire
    Real segmentHysteresis;                       //!< AUTO: must be >= 0; the distance in \f$s\f$ beyond the end of the active segment, from which on the segment is switched after a step
    Real dynamicFriction;                         //!< AUTO: must be >= 0; dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, [](#sec-module-physics)
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), [](#sec-module-physics)
    Real contactStiffness;                        //!< AUTO: must be >= 0; normal contact stiffness [SI:N/m] (units in case that \f$n_\mathrm{exp}=1\f$)
    Real contactDamping;                          //!< AUTO: must be >= 0; linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see [](#sec-contact-damping) for the negative contact force it gives at the end of a contact
    Real contactStiffnessExponent;                //!< AUTO: must be > 0; exponent in normal contact model [SI:1]
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems)
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact)
    ContactImpactModel impactModel;               //!< AUTO: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    PythonUserFunctionBase< std::function<StdVector3D(const MainSystem&,Real,Index,Real,Real,StdVector3D,StdVector3D,Real)> > contactForceUserFunction;//!< AUTO: A Python function which replaces the contact law and returns the contact force on marker 0, the circle, while the item computes the geometry and the contact state; the contact parameters of the item are then not used; as the user function of ObjectContactSphereTriangle
    //! AUTO: default constructor with parameter initialization
    CObjectContactCircleCurveParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        circleRadius = 0.;
        circleAxis = Vector3D({0.,0.,1.});
        rimRadius = 0.;
        curveRadius = 0.;
        segmentHysteresis = 0;
        dynamicFriction = 0.;
        frictionProportionalZone = 0.001;
        contactStiffness = 0.;
        contactDamping = 0.;
        contactStiffnessExponent = 1.;
        restitutionCoefficient = 1.;
        minimumImpactVelocity = 0.;
        impactModel = ContactImpactModel::Linear;
        activeConnector = true;
        contactForceUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CObjectContactCircleCurve
* @brief        A penalty contact between a circle of a rigid marker (marker 0) - a wheel, a roller, a pulley, with a sharp or a round rim - and a tube, a curve marker (marker 1) with a radius: the point of the curve closest to the circle, found by a local Newton iteration, and the point of the circle closest to it; rigid and deformable curves. Contact law, friction and user function as for ObjectContactSphereCurve. With both markers on planar bodies (ObjectRigidBody2D, MarkerBeamCurve on ObjectANCFCable2D or ObjectBeamGeometricallyExact2D) the circle lies in their plane, circleAxis along z; a disc with a sharp rim on a curve in the plane is ObjectContactSphereCurve, as the distance from the rim is unsigned.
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

//! AUTO: CObjectContactCircleCurve
class CObjectContactCircleCurve: public CObjectConnector // AUTO:
{
protected: // AUTO:
    static constexpr Index nDataVariables = 5; //!< the data variables of the node
    static constexpr Index dataIndexSegment = 0; //!< the active segment of the curve
    static constexpr Index dataIndexCurveParameter = 1; //!< the curve parameter of the closest point, the start value of its iteration
    static constexpr Index dataIndexGap = 2; //!< the gap
    static constexpr Index dataIndexVtangent = 3; //!< the norm of the tangential velocity
    static constexpr Index dataIndexImpactVel = 4; //!< the impact velocity of the last impact
    CObjectContactCircleCurveParameters parameters; //! AUTO: contains all parameters for CObjectContactCircleCurve
    mutable Index activeSegment;                  //!< AUTO: the segment of the curve in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    mutable Real initialCurveCoordinate;          //!< AUTO: the initial curve parameter, from the data node at Assemble, for an initial segment -1

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CObjectContactCircleCurve()
    {
        activeSegment = EXUstd::InvalidIndex;
        initialCurveCoordinate = 0.;
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactCircleCurveParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactCircleCurveParameters& GetParameters() const { return parameters; }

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

    //! AUTO:  Write (Reference) access to:the segment of the curve in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    void SetActiveSegment(const Index& value) { activeSegment = value; }
    //! AUTO:  Read (Reference) access to:the segment of the curve in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    const Index& GetActiveSegment() const { return activeSegment; }
    //! AUTO:  Read (Reference) access to:the segment of the curve in the forces and the coordinates of the item, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep
    Index& GetActiveSegment() { return activeSegment; }

    //! AUTO:  Write (Reference) access to:the initial curve parameter, from the data node at Assemble, for an initial segment -1
    void SetInitialCurveCoordinate(const Real& value) { initialCurveCoordinate = value; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter, from the data node at Assemble, for an initial segment -1
    const Real& GetInitialCurveCoordinate() const { return initialCurveCoordinate; }
    //! AUTO:  Read (Reference) access to:the initial curve parameter, from the data node at Assemble, for an initial segment -1
    Real& GetInitialCurveCoordinate() { return initialCurveCoordinate; }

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
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

    //! AUTO:  the analytic Jacobian of the contact; false with a contactForceUserFunction or a circle marker without the derivative of its Jacobian, which the system differentiates numerically
    virtual bool ComputeLocalJacobianODE2(const CSystemData& systemData, TemporaryComputationData& temp, const NumericalDifferentiationSettings& numDiff, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2) const override;

    //! AUTO:  flag to be set for connectors, which use DiscontinuousIteration
    virtual bool HasDiscontinuousIteration() const override
    {
        return true;
    }

    //! AUTO:  function called after Newton method; returns a residual error (force)
    virtual Real PostNewtonStep(const MarkerDataStructure& markerDataCurrent, PostNewtonFlags::Type& flags, Real& recommendedStepSize) override;

    //! AUTO:  true if the connector uses a penalty formulation; false if the constraint uses Lagrange multipliers
    virtual bool IsPenaltyConnector() const override
    {
        return true;
    }

    //! AUTO:  the segment of the curve marker m1, which selects its coordinates
    virtual Index GetCurveSegment(Index localMarker) const override
    {
        return (localMarker == 1) ? ActiveSegment() : EXUstd::InvalidIndex;
    }

    //! AUTO:  the active segment of the curve: the member for the current configuration, else from the data node
    Index ActiveSegment(ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  the closest point and the curve there, the gap, the normal, the contact point, the relative velocity and the force on marker 0
    void ComputeContact(const MarkerDataStructure& markerData, const LinkedDataVector& data, bool computeJacobian, ConfigurationType configuration, CurveMarkerData& curve, Real& s, Real& gap, Vector3D& normal, Vector3D& contactPoint, Vector3D& deltaV, Vector3D& fVec, bool contactFromData) const;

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
            (Index64)OutputVariableType::SlidingCoordinate +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Director1 +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::Torque );
    }

};


//! AUTO: the member functions that the declarations of CObjectContactCircleCurve require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactCircleCurve::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactCircleCurve declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
