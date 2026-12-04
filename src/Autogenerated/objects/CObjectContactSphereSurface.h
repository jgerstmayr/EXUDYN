/** ***********************************************************************************************
* @class        CObjectContactSphereSurfaceParameters
* @brief        Parameter class for CObjectContactSphereSurface
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-04  01:08:46 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONTACTSPHERESURFACEPARAMETERS__H
#define COBJECTCONTACTSPHERESURFACEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
#include <unordered_map>
#include <vector>

//! AUTO: Parameters for class CObjectContactSphereSurfaceParameters
class CObjectContactSphereSurfaceParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers: the center of the sphere (marker 0), a rigid marker if dynamicFriction > 0, and a surface marker (marker 1)
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with numberOfDataCoordinates = 6: data[0] the active patch of the surface (-1: the patch of the closest point over all patches), data[1], data[2] the parameters (u, v) of the closest point, initially near the sphere, data[3] the gap, data[4] the norm of the tangential velocity, data[5] the impact velocity of the last post Newton step
    Real sphereRadius;                            //!< AUTO: must be > 0; radius of the sphere [SI:m]
    Real dynamicFriction;                         //!< AUTO: must be >= 0; dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, [](#sec-module-physics)
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), [](#sec-module-physics)
    Real contactStiffness;                        //!< AUTO: must be >= 0; normal contact stiffness [SI:N/m] (units in case that \f$n_\mathrm{exp}=1\f$)
    Real contactDamping;                          //!< AUTO: must be >= 0; linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see [](#sec-contact-damping) for the negative contact force it gives at the end of a contact
    Real contactStiffnessExponent;                //!< AUTO: must be > 0; exponent in normal contact model [SI:1]
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems)
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact)
    ContactImpactModel impactModel;               //!< AUTO: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    PythonUserFunctionBase< std::function<StdVector3D(const MainSystem&,Real,Index,Real,Real,StdVector3D,StdVector3D,Real)> > contactForceUserFunction;//!< AUTO: A Python function which replaces the contact law and returns the contact force on marker 0, the sphere, while the item computes the geometry and the contact state; the contact parameters of the item are then not used, except dynamicFriction > 0 for the rotation of marker 0; as the user function of ObjectContactSphereTriangle
    //! AUTO: default constructor with parameter initialization
    CObjectContactSphereSurfaceParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        sphereRadius = 0.;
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
* @class        CObjectContactSphereSurface
* @brief        A penalty contact between a sphere (marker 0) and a surface marker (marker 1): the sphere touches the surface at the point closest to its center, found by a Newton iteration on the active patch and continued across its edges onto the neighbouring patches; on the side of the normal of the surface, or of a two-sided surface on the side of the sphere. Contact law, friction and user function as for ObjectContactSphereCurve.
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

//! AUTO: CObjectContactSphereSurface
class CObjectContactSphereSurface: public CObjectConnector // AUTO:
{
protected: // AUTO:
    static constexpr Index nDataVariables = 6; //!< the data variables of the node
    static constexpr Index dataIndexPatch = 0; //!< the active patch of the surface
    static constexpr Index dataIndexU = 1; //!< the parameter u of the closest point, the start value of its iteration
    static constexpr Index dataIndexV = 2; //!< the parameter v of the closest point
    static constexpr Index dataIndexGap = 3; //!< the gap
    static constexpr Index dataIndexVtangent = 4; //!< the norm of the tangential velocity
    static constexpr Index dataIndexImpactVel = 5; //!< the impact velocity of the last impact
    mutable ArrayIndex surfaceCoordinates; //!< the global ODE2 coordinates of the active patch and of its neighbours, the columns of marker m1 after those of the sphere
    mutable std::unordered_map<Index, std::vector<Index>> patchColumns; //!< per patch of surfaceCoordinates the columns of its coordinates among them
    CObjectContactSphereSurfaceParameters parameters; //! AUTO: contains all parameters for CObjectContactSphereSurface
    mutable Index activePatch;                    //!< AUTO: the patch of the surface from which the closest point starts, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep; -1 until it is found over all patches

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CObjectContactSphereSurface()
    {
        activePatch = EXUstd::InvalidIndex;
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactSphereSurfaceParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactSphereSurfaceParameters& GetParameters() const { return parameters; }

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

    //! AUTO:  Write (Reference) access to:the patch of the surface from which the closest point starts, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep; -1 until it is found over all patches
    void SetActivePatch(const Index& value) { activePatch = value; }
    //! AUTO:  Read (Reference) access to:the patch of the surface from which the closest point starts, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep; -1 until it is found over all patches
    const Index& GetActivePatch() const { return activePatch; }
    //! AUTO:  Read (Reference) access to:the patch of the surface from which the closest point starts, from the data node at Assemble (CheckPreAssembleConsistency), switched in PostNewtonStep; -1 until it is found over all patches
    Index& GetActivePatch() { return activePatch; }

    //! AUTO:  the coordinates of the surface marker m1: those of the active patch and of its neighbours; an active patch -1 is found over all patches with the reference positions, on a surface whose coordinates depend on the patch
    virtual bool GetMarkerODE2Coordinates(Index localMarker, ArrayIndex& ltgListODE2) const override;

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

    //! AUTO:  the Jacobian of the contact force by the coordinates and the velocities of the sphere and the surface, by the derivatives of the force by the center of the sphere and its velocity; numerical with contactForceUserFunction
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

    //! AUTO:  the closest point and the surface there, the gap, the normal, the contact point, the relative velocity and the force on marker 0; the closest point from the active patch and the (u, v) of the data node, or with fromPoint from patch, u, v
    void ComputeContact(const MarkerDataStructure& markerData, const LinkedDataVector& data, bool computeJacobian, ConfigurationType configuration, SurfaceMarkerData& surface, Index& patch, Real& u, Real& v, Real& gap, Vector3D& normal, Vector3D& contactPoint, Vector3D& deltaV, Vector3D& fVec, bool contactFromData, bool fromPoint=false) const;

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
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Director1 +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::Torque );
    }

};


//! AUTO: the member functions that the declarations of CObjectContactSphereSurface require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactSphereSurface::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactSphereSurface declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
