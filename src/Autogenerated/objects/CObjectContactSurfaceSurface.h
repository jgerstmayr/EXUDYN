/** ***********************************************************************************************
* @class        CObjectContactSurfaceSurfaceParameters
* @brief        Parameter class for CObjectContactSurfaceSurface
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-02  10:30:06 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONTACTSURFACESURFACEPARAMETERS__H
#define COBJECTCONTACTSURFACESURFACEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <unordered_map>

//! AUTO: Parameters for class CObjectContactSurfaceSurfaceParameters
class CObjectContactSurfaceSurfaceParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers: two surface markers, surface 0 (marker 0) carries the contact points, surface 1 (marker 1) the closest points
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with 6 data coordinates per point, pointsPerPatch\f$^2\f$ points per patch of surface 0 that carries points: the active patch of surface 1 (-1: the patch of the closest point over all patches, found at Assemble), the parameters (u, v) of the closest point, initially 0.5, the gap, initially positive, the norm of the tangential velocity and the impact velocity of each point
    ArrayIndex patches0;                          //!< AUTO: the patches of surface 0 that carry points, those that can touch surface 1; empty: all patches
    Index pointsPerPatch;                         //!< AUTO: must be > 0; the number of Gauss points of a patch of surface 0 along u and along v, 1 to 5; \f$n_p^2\f$ points per patch
    Real dynamicFriction;                         //!< AUTO: must be >= 0; dynamic friction coefficient, see StribeckFunction in exudyn.physics, [](#sec-module-physics)
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), [](#sec-module-physics)
    Real contactStiffness;                        //!< AUTO: must be >= 0; normal contact stiffness per area of surface 0 [SI:N/m^3] (units in case that \f$n_\mathrm{exp}=1\f$)
    Real contactDamping;                          //!< AUTO: must be >= 0; linear normal contact damping per area of surface 0 [SI:N/(m^3 s)]; see [](#sec-contact-damping) for the negative contact force it gives at the end of a contact
    Real contactStiffnessExponent;                //!< AUTO: must be > 0; exponent in normal contact model [SI:1]
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1] of the impact models of impactModel; the coefficient must be > 0
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; minimal impact velocity for coefficient of restitution [SI:1]; a lower bound of the impact velocity of the viscous impact force
    ContactImpactModel impactModel;               //!< AUTO: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, per point with its impact velocity; the integers 0, 1, 2 are accepted as well
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    //! AUTO: default constructor with parameter initialization
    CObjectContactSurfaceSurfaceParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        patches0 = ArrayIndex();
        pointsPerPatch = 3;
        dynamicFriction = 0.;
        frictionProportionalZone = 0.001;
        contactStiffness = 0.;
        contactDamping = 0.;
        contactStiffnessExponent = 1.;
        restitutionCoefficient = 1.;
        minimumImpactVelocity = 0.;
        impactModel = ContactImpactModel::Linear;
        activeConnector = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectContactSurfaceSurface
* @brief        A penalty contact between two surface markers: the Gauss points of the patches of surface 0 (marker 0; all patches or a list) each against the closest point of surface 1 (marker 1), with its own active patch, node to surface in one direction; the contact pressure integrated over surface 0. A body resting, rolling or sliding on a surface; a symmetric contact is a second item with the markers swapped. Contact law and friction per point as for ObjectContactSphereSurface.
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

//! AUTO: CObjectContactSurfaceSurface
class CObjectContactSurfaceSurface: public CObjectConnector // AUTO:
{
protected: // AUTO:
    static constexpr Index nDataPerPoint = 6; //!< the data variables of a point
    static constexpr Index dataIndexPatch = 0; //!< the active patch of surface 1
    static constexpr Index dataIndexU = 1; //!< the parameter u of the closest point, the start value of its iteration
    static constexpr Index dataIndexV = 2; //!< the parameter v of the closest point
    static constexpr Index dataIndexGap = 3; //!< the gap
    static constexpr Index dataIndexVtangent = 4; //!< the norm of the tangential velocity
    static constexpr Index dataIndexImpactVel = 5; //!< the impact velocity of the last impact
    mutable std::vector<Index> pointPatches0; //!< the patches of surface 0 that carry points: patches0, or all
    mutable ArrayIndex coordinates0; //!< the global ODE2 coordinates of the patches of surface 0 with points, the first columns of the item
    mutable std::unordered_map<Index, std::vector<Index>> patchColumns0; //!< per patch of surface 0 the columns of its coordinates in coordinates0
    mutable ArrayIndex coordinates1; //!< the global ODE2 coordinates of the active patches of surface 1 and of their neighbours, the columns after coordinates0
    mutable std::unordered_map<Index, std::vector<Index>> patchColumns1; //!< per patch of coordinates1 the columns of its coordinates among them
    mutable std::vector<Index> activePatches; //!< per point the patch of surface 1 of the forces: from the data node at CheckPreAssembleConsistency, -1 found at Assemble, switched in PostNewtonStep
    CObjectContactSurfaceSurfaceParameters parameters; //! AUTO: contains all parameters for CObjectContactSurfaceSurface

public: // AUTO:
    //! the patches of surface 0 that carry points: patches0, or all patches if it is empty
    const std::vector<Index>& PointPatches0() const;
    //! the number of Gauss points of a patch of surface 0
    Index PointsPerPatch() const { return parameters.pointsPerPatch * parameters.pointsPerPatch; }
    //! the number of contact points
    Index NumberOfPoints() const { return PointsPerPatch() * (Index)PointPatches0().size(); }
    //! the active patches of the points from the initial values of the data node, before Assemble
    void SetInitialPatches(const Vector& initialData) const;
    //! the patch of surface 0 of point i, its surface data there (with the Jacobians if computeJacobian) and its area weight
    Index SurfacePoint0(Index i, bool computeJacobian, ConfigurationType configuration, SurfaceMarkerData& surface0, Real& weight) const;
    //! the contact of point i of surface 0 (surface0 from SurfacePoint0) against surface 1: the closest point on patch
    //! from (uPatch, vPatch) (over all patches if patch < 0), the surface 1 there (with the Jacobians if computeJacobian),
    //! the gap, the normal from surface 0 to surface 1, the contact point, the relative velocity and the force per area
    //! on surface 0; contactFromData: the contact and the friction regime from the data node; returns false if the
    //! point does not face surface 1 (the normals in the same direction), then without force
    bool PointContact(const SurfaceMarkerData& surface0, Index i, const LinkedDataVector& data, bool contactFromData, bool computeJacobian,
        ConfigurationType configuration, Index& patch, Real& uPatch, Real& vPatch, SurfaceMarkerData& surface1, Real& gap,
        Vector3D& normal, Vector3D& contactPoint, Vector3D& deltaV, Vector3D& fVec) const;

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactSurfaceSurfaceParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactSurfaceSurfaceParameters& GetParameters() const { return parameters; }

    //! AUTO:  the coordinates of surface 0, those of its patches with points, and of surface 1, those of the active patches of all points and of their neighbours; it finds the active patches -1 at Assemble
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
        return nDataPerPoint * NumberOfPoints();
    }

    //! AUTO:  Assemble takes the patches of surface 0 again
    virtual void PreAssemble() override
    {
        pointPatches0.clear();
    }

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs, const MarkerDataStructure& markerData) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

    //! AUTO:  the Jacobian of the forces of the points in contact by the coordinates and the velocities of both surfaces, by the derivatives of each force by the position and the velocity of its point
    virtual bool ComputeLocalJacobianODE2(const CSystemData& systemData, TemporaryComputationData& temp, const NumericalDifferentiationSettings& numDiff, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2) const override;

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
            (Index64)OutputVariableType::Force );
    }

};


//! AUTO: the member functions that the declarations of CObjectContactSurfaceSurface require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactSurfaceSurface::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactSurfaceSurface declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
