/** ***********************************************************************************************
* @class        CObjectContactCurveTriangleParameters
* @brief        Parameter class for CObjectContactCurveTriangle
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-24  13:49:50 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONTACTCURVETRIANGLEPARAMETERS__H
#define COBJECTCONTACTCURVETRIANGLEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CObjectContactCurveTriangleParameters
class CObjectContactCurveTriangleParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers: a curve marker (marker 0), the axis of the tube, and the rigid marker of the face (marker 1)
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with 3 data coordinates per Gauss point, 12 per segment of the curve (a MarkerBeamCurve has a segment between two neighbouring nodes of its open chain): the gap, the norm of the tangential velocity and the impact velocity of each point; initialize the gaps with a positive value, no contact
    Real curveRadius;                             //!< AUTO: must be >= 0; radius of the tube about the curve [SI:m]
    Vector3DList trianglePoints;                  //!< AUTO:  the 3 points of the triangle or the 4 points of a planar quad, in marker 1 local coordinates; their order gives the normal of the face, the side the tube touches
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
    CObjectContactCurveTriangleParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        curveRadius = 0.;
        trianglePoints = Vector3DList();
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
* @class        CObjectContactCurveTriangle
* @brief        A penalty contact between a tube, a curve marker (marker 0) with a radius, and a triangle or a planar quad in the frame of a rigid marker (marker 1): a floor on which flexible beams come to rest. The tube touches the face along its length, so the contact is a line load, integrated by 4 Gauss points per segment of the curve; contact law and friction per point as for ObjectContactSphereTriangle.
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

//! AUTO: CObjectContactCurveTriangle
class CObjectContactCurveTriangle: public CObjectConnector // AUTO:
{
protected: // AUTO:
    static constexpr Index gaussPointsPerSegment = 4; //!< the Gauss points of a segment of the curve
    static constexpr Index nDataPerPoint = 3; //!< the data variables of a point: the gap, the norm of the tangential velocity, the impact velocity
    static constexpr Index dataIndexGap = 0;
    static constexpr Index dataIndexVtangent = 1;
    static constexpr Index dataIndexImpactVel = 2;
    mutable ArrayIndex curveCoordinates; //!< the global ODE2 coordinates of the curve, the columns of marker m0; built at the first evaluation after Assemble
    mutable std::vector<std::vector<Index>> segmentColumns; //!< per segment the columns of its coordinates in curveCoordinates
    CObjectContactCurveTriangleParameters parameters; //! AUTO: contains all parameters for CObjectContactCurveTriangle

public: // AUTO:
    //! the global ODE2 coordinates of the curve and, per segment, the columns of its coordinates among them, built once
    //! after Assemble
    void CurveColumns() const;
    //! the number of segments of the curve marker m0
    Index NumberOfCurveSegments() const;
    //! the points of the face in global coordinates (3 or 4) and its unit normal, of the rigid marker m1 in markerData
    Index FacePoints(const MarkerData& faceMarker, Vector3D* points, Vector3D& normal) const;
    //! the contact of the Gauss point g of segment of the curve: the curve data there (with the Jacobians if
    //! computeJacobian), the gap, the contact point, the relative velocity, the force per length on marker 0 and its
    //! length weight; false if the point is not over the face; contactFromData: the contact and the friction regime
    //! from the data node
    bool ComputePointContact(const MarkerData& faceMarker, const Vector3D* facePoints, Index numberOfFacePoints, const Vector3D& normal,
        Index segment, Index g, const LinkedDataVector& data, bool computeJacobian, ConfigurationType configuration, CurveMarkerData& curve,
        Real& gap, Vector3D& contactPoint, Vector3D& deltaV, Vector3D& fVec, Real& weight, bool contactFromData, Real time) const;
    //! the contact of the curve point r, which moves with the velocity v and the angular velocity omega of the frame of
    //! the curve, against the face of the normal and the point p0: the gap, the contact point, the relative velocity and
    //! the force per length on marker 0; data index i of the point; hasContact: the point is over the face
    void PointForce(const MarkerData& faceMarker, const Vector3D& normal, const Vector3D& p0, const Vector3D& r, const Vector3D& v,
        const Vector3D& omega, Index i, const LinkedDataVector& data, bool hasContactGeometry, bool contactFromData,
        Real& gap, Vector3D& contactPoint, Vector3D& deltaV, Vector3D& fVec) const;

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactCurveTriangleParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactCurveTriangleParameters& GetParameters() const { return parameters; }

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
        return nDataPerPoint * gaussPointsPerSegment * NumberOfCurveSegments();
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

    //! AUTO:  the Jacobian of the forces of the points in contact by the coordinates and the velocities of the curve, by the derivatives of each force by its curve point and its velocity; false if the face marker has coordinates, which the system then differentiates numerically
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
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::Torque );
    }

};


//! AUTO: the member functions that the declarations of CObjectContactCurveTriangle require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactCurveTriangle::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactCurveTriangle declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
