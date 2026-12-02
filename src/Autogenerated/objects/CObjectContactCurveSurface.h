/** ***********************************************************************************************
* @class        CObjectContactCurveSurfaceParameters
* @brief        Parameter class for CObjectContactCurveSurface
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

#ifndef COBJECTCONTACTCURVESURFACEPARAMETERS__H
#define COBJECTCONTACTCURVESURFACEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <unordered_map>

//! AUTO: Parameters for class CObjectContactCurveSurfaceParameters
class CObjectContactCurveSurfaceParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers: a curve marker (marker 0), the axis of the tube, and a surface marker (marker 1)
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with 6 data coordinates per Gauss point, 24 per segment of the curve (a MarkerBeamCurve has a segment between two neighbouring nodes of its open chain): the active patch (-1: the patch of the closest point over all patches, found at Assemble), the parameters (u, v) of the closest point, initially 0.5, the gap, initially positive, the norm of the tangential velocity and the impact velocity of each point
    Real curveRadius;                             //!< AUTO: must be >= 0; radius of the tube about the curve [SI:m]
    Real dynamicFriction;                         //!< AUTO: must be >= 0; dynamic friction coefficient, see StribeckFunction in exudyn.physics, [](#sec-module-physics)
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), [](#sec-module-physics)
    Real contactStiffness;                        //!< AUTO: must be >= 0; normal contact stiffness per length of the curve [SI:N/m^2] (units in case that \f$n_\mathrm{exp}=1\f$)
    Real contactDamping;                          //!< AUTO: must be >= 0; linear normal contact damping per length of the curve [SI:N/(m^2 s)]; see [](#sec-contact-damping) for the negative contact force it gives at the end of a contact
    Real contactStiffnessExponent;                //!< AUTO: must be > 0; exponent in normal contact model [SI:1]
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1] of the impact models of impactModel; the coefficient must be > 0
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; minimal impact velocity for coefficient of restitution [SI:1]; a lower bound of the impact velocity of the viscous impact force
    ContactImpactModel impactModel;               //!< AUTO: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, per Gauss point with its impact velocity; the integers 0, 1, 2 are accepted as well
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    //! AUTO: default constructor with parameter initialization
    CObjectContactCurveSurfaceParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        curveRadius = 0.;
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
* @class        CObjectContactCurveSurface
* @brief        A penalty contact between a tube, a curve marker (marker 0) with a radius, and a surface marker (marker 1): a rope over a sheave, a cable on a drum, a shaft in a bore. The tube touches the surface along its length, so the contact is a line load, integrated by 4 Gauss points per segment of the curve, each against the closest point of the surface with its own active patch; contact law and friction per point as for ObjectContactCurveTriangle.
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

//! AUTO: CObjectContactCurveSurface
class CObjectContactCurveSurface: public CObjectConnector // AUTO:
{
protected: // AUTO:
    static constexpr Index gaussPointsPerSegment = 4; //!< the Gauss points of a segment of the curve
    static constexpr Index nDataPerPoint = 6; //!< the data variables of a point
    static constexpr Index dataIndexPatch = 0; //!< the active patch of the surface
    static constexpr Index dataIndexU = 1; //!< the parameter u of the closest point, the start value of its iteration
    static constexpr Index dataIndexV = 2; //!< the parameter v of the closest point
    static constexpr Index dataIndexGap = 3; //!< the gap
    static constexpr Index dataIndexVtangent = 4; //!< the norm of the tangential velocity
    static constexpr Index dataIndexImpactVel = 5; //!< the impact velocity of the last impact
    mutable ArrayIndex curveCoordinates; //!< the global ODE2 coordinates of the curve, the columns of marker m0; built at the first evaluation after Assemble
    mutable std::vector<std::vector<Index>> segmentColumns; //!< per segment the columns of its coordinates in curveCoordinates
    mutable ArrayIndex surfaceCoordinates; //!< the global ODE2 coordinates of the active patches of the surface and of their neighbours, the columns of marker m1 after those of the curve
    mutable std::unordered_map<Index, std::vector<Index>> patchColumns; //!< per patch of surfaceCoordinates the columns of its coordinates among them
    mutable std::vector<Index> activePatches; //!< per point the patch of the forces: from the data node at CheckPreAssembleConsistency, -1 found at Assemble, switched in PostNewtonStep
    CObjectContactCurveSurfaceParameters parameters; //! AUTO: contains all parameters for CObjectContactCurveSurface

public: // AUTO:
    //! the global ODE2 coordinates of the curve and, per segment, the columns of its coordinates among them, built once
    //! after Assemble
    void CurveColumns() const;
    //! the number of segments of the curve marker m0
    Index NumberOfCurveSegments() const;
    //! the number of contact points, the Gauss points of all segments
    Index NumberOfPoints() const { return gaussPointsPerSegment * NumberOfCurveSegments(); }
    //! the active patches of the points from the initial values of the data node, before Assemble
    void SetInitialPatches(const Vector& initialData) const;
    //! the curve data at point i (with the Jacobians if computeJacobian) and its length weight
    void CurvePoint(Index i, bool computeJacobian, ConfigurationType configuration, CurveMarkerData& curve, Real& weight) const;
    //! the contact of the point r of the axis, moving with the velocity v and the angular velocity omega of the frame of
    //! the curve, against the surface: the closest point on patch from (uPatch, vPatch) (over all patches if patch < 0),
    //! the surface there (with the Jacobians if computeJacobian), the gap, the normal from the axis to the surface, the
    //! contact point, the relative velocity and the force per length on marker 0; data index of the point i;
    //! contactFromData: the contact and the friction regime from the data node; false if the closest point did not converge
    bool PointContact(const Vector3D& r, const Vector3D& v, const Vector3D& omega, Index i, const LinkedDataVector& data,
        bool contactFromData, bool computeJacobian, ConfigurationType configuration, Index& patch, Real& uPatch, Real& vPatch,
        SurfaceMarkerData& surface, Real& gap, Vector3D& normal, Vector3D& contactPoint, Vector3D& deltaV, Vector3D& fVec) const;

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactCurveSurfaceParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactCurveSurfaceParameters& GetParameters() const { return parameters; }

    //! AUTO:  the coordinates of the surface marker m1: those of the active patches of all points and of their neighbours; it finds the active patches -1 at Assemble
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

    //! AUTO:  Assemble builds the columns of the curve coordinates again
    virtual void PreAssemble() override
    {
        curveCoordinates.SetNumberOfItems(0); segmentColumns.clear();
    }

    //! AUTO:  the columns of the curve coordinates are built by PreCompute, before the parallel loops
    virtual bool HasPreCompute() const override
    {
        return true;
    }

    //! AUTO:  builds the columns of the curve coordinates once after Assemble; inside a parallel loop they are only read
    virtual void PreCompute() const override
    {
        CurveColumns();
    }

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs, const MarkerDataStructure& markerData) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

    //! AUTO:  the Jacobian of the forces of the points in contact by the coordinates and the velocities of the curve and the surface, by the derivatives of each force by its curve point and its velocity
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


//! AUTO: the member functions that the declarations of CObjectContactCurveSurface require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactCurveSurface::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactCurveSurface declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
