/** ***********************************************************************************************
* @class        CObjectContactSphereTorusParameters
* @brief        Parameter class for CObjectContactSphereTorus
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-18  18:16:56 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONTACTSPHERETORUSPARAMETERS__H
#define COBJECTCONTACTSPHERETORUSPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CObjectContactSphereTorusParameters
class CObjectContactSphereTorusParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers representing centers of sphere (marker 0) and center of torus (marker 1)
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with numberOfDataCoordinates = 4, or 8 with frictionStiffness (the bristle), needed for discontinuous iteration (friction and contact); data variables contain values from last PostNewton iteration: data[0] is the  gap, data[1] is the norm of the tangential velocity (and thus contains information if it is stick or slip); data[2] is the impact velocity; data[3] is unused; data[4..7] the bristle and its slip flag, see the table of the data coordinates.
    Real sphereRadius;                            //!< AUTO: must be > 0;  radius of sphere [SI:m]
    Real torusMajorRadius;                        //!< AUTO: must be > 0;  major radius of torus [SI:m], representing center of rotated circle
    Real torusMinorRadius;                        //!< AUTO: must be > 0;  minor radius of torus [SI:m], representing radius of circle of ring
    Vector3D torusAxis;                           //!< AUTO: Vector containing rotation axis of torus; must be a unit vector.
    Real dynamicFriction;                         //!< AUTO: must be >= 0; dynamic friction coefficient for friction model, see StribeckFunction in exudyn.physics, [](#sec-module-physics)
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit velocity [m/s] up to which the friction is proportional to velocity (for regularization / avoid numerical oscillations), see StribeckFunction in exudyn.physics (named regVel there!), [](#sec-module-physics)
    Real rollingFriction;                         //!< AUTO: must be >= 0; dry rolling resistance coefficient [SI:1]; the lever arm of the rolling resistance is \f$\mu_\rho r_S\f$ (#3547)
    Real rollingViscousFriction;                  //!< AUTO: must be >= 0; viscous rolling resistance [SI:s/m], the torque \f$\mu_{\rho v} r_S^2 f_n \tomega_\rho\f$
    Real drillingFriction;                        //!< AUTO: must be >= 0; dry drilling resistance coefficient [SI:1], the torque \f$\mu_{dr} a f_n\f$ about the normal; needs drillingRadius
    Real drillingRadius;                          //!< AUTO: must be >= 0; the effective radius of the contact patch for the drilling torque [SI:m]; for a Hertzian contact about \f$\sqrt{r_S \delta}\f$ with the penetration \f$\delta\f$
    Real drillingViscousFriction;                 //!< AUTO: must be >= 0; viscous drilling resistance [SI:s/m], the torque \f$\mu_{dv} a^2 f_n \omega_d\f$; needs drillingRadius
    Real frictionStiffness;                       //!< AUTO: must be >= 0; the bristle stiffness of the sliding friction [SI:N/m]: stick on an elastic bristle up to the Coulomb limit instead of the regularized friction; needs dynamicFriction and 4 more data coordinates (#3547)
    Real frictionDamping;                         //!< AUTO: must be >= 0; the damping of the bristle in stick [SI:N s/m]
    Real contactStiffness;                        //!< AUTO: must be >= 0; normal contact stiffness [SI:N/m] (units in case that \f$n_\mathrm{exp}=1\f$)
    Real contactDamping;                          //!< AUTO: must be >= 0; linear normal contact damping [SI:N/(m s)]; this damping should be used (!=0) if the restitution coefficient is < 1, as it changes its behavior; see [](#sec-contact-damping) for the negative contact force it gives at the end of a contact
    Real contactStiffnessExponent;                //!< AUTO: must be > 0; exponent in normal contact model [SI:1]
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1]; used in particular for impact mechanics; different models available within parameter impactModel; the coefficient must be > 0, but can become arbitrarily small to emulate plastic impact (however very small values may lead to numerical problems)
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; minimal impact velocity for coefficient of restitution [SI:1]; this value adds a lower bound for impact velocities for calculation of viscous impact force; it can be used to apply a larger damping behavior for low impact velocities (or permanent contact)
    ContactImpactModel impactModel;               //!< AUTO: the impact model, see ContactImpactModel: Linear (only the linear contactDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; in all models, the linear contactDamping is added, if not set to zero (#3327)
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    //! AUTO: default constructor with parameter initialization
    CObjectContactSphereTorusParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        sphereRadius = 0.;
        torusMajorRadius = 0.;
        torusMinorRadius = 0.;
        torusAxis = Vector3D({0,0,0});
        dynamicFriction = 0.;
        frictionProportionalZone = 0.001;
        rollingFriction = 0.;
        rollingViscousFriction = 0.;
        drillingFriction = 0.;
        drillingRadius = 0.;
        drillingViscousFriction = 0.;
        frictionStiffness = 0.;
        frictionDamping = 0.;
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
* @class        CObjectContactSphereTorus
* @brief        A simple contact connector between a sphere (marker0) and a torus (marker1). The sphere is assumed to be placed inside of the torus (outer contact of sphere with torus currently not implemented!).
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

//! AUTO: CObjectContactSphereTorus
class CObjectContactSphereTorus: public CObjectConnector // AUTO:
{
protected: // AUTO:
    static constexpr Index nDataVariables = 4; //number of data variables for tangential and normal contact
    static constexpr Index dataIndexGap = 0; //!< index in data node representing gap
    static constexpr Index dataIndexVtangent = 1; //!< index in data node representing tangent velocity
    static constexpr Index dataIndexImpactVel = 2; //!< index in data node representing last impact velocity
    static constexpr Index dataIndexDeltaPlastic = 3; //!< index in data node representing plastic deformation, according to elasto-plastic adhesion model
    CObjectContactSphereTorusParameters parameters; //! AUTO: contains all parameters for CObjectContactSphereTorus

public: // AUTO:
    //! rolling or drilling resistance is used (#3547)
    bool HasRollingOrDrilling() const { return parameters.rollingFriction != 0. || parameters.rollingViscousFriction != 0. ||
        parameters.drillingFriction != 0. || parameters.drillingViscousFriction != 0.; }
    //! the sphere needs the orientation of marker 0: friction, rolling or drilling
    bool UsesSphereOrientation() const { return parameters.dynamicFriction != 0. || HasRollingOrDrilling(); }
    //! the first data coordinate of the bristle: its displacement (3, global) and the slip flag (#3547)
    Index DataIndexBristle() const { return nDataVariables; }

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactSphereTorusParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactSphereTorusParameters& GetParameters() const { return parameters; }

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
        return nDataVariables + (parameters.frictionStiffness != 0. ? 4 : 0);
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

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

    //! AUTO:  the right-hand side on the connector interface of rigid markers (#2745)
    virtual bool ComputeODE2LHSConnector(const CSystemData& systemData, TemporaryComputationData& temp, Vector& localODE2Lhs) const override
    {
        ConnectorODE2LHSRigidMarkers(systemData, temp, *this, localODE2Lhs); return true;
    }

    //! AUTO:  the Jacobian by local numerical differentiation of the force by the marker kinematics (#3201)
    virtual bool ComputeJacobianODE2Connector(const CSystemData& systemData, TemporaryComputationData& temp, Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero) const override
    {
        ConnectorJacobianODE2RigidMarkersNumerical(systemData, temp, *this, factorODE2, factorODE2_t, jacobianDerivativeNonZero); return true;
    }

    //! AUTO:  its Jacobian contains dv/dq and domega/dq of the markers (#3201)
    virtual bool RequestsVelocityDerivative() const override
    {
        return true;
    }

    //! AUTO:  the force and torque on each marker from the kinematics of the two markers (#2745)
    virtual void ComputeConnectorForceRigid(FlatArray<const MarkerRigid<Real>> markers, Real t, FlatArray<Vector3D> forces, FlatArray<Vector3D> torques) const override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

    //! AUTO:  unique function to compute contact forces
    template<typename TReal> TReal ComputeContactForces(TReal gap, const SlimVectorBase<TReal, 3>& n0, TReal deltaVnormal, const SlimVectorBase<TReal, 3>& deltaVji, TReal dryFriction, bool frictionRegularizedRegion, SlimVectorBase<TReal, 3>& fVec, SlimVectorBase<TReal, 3>& fFriction, bool forceFrictionMode = true) const;

    //! AUTO:  main function to compute contact kinematics and forces
    void ComputeConnectorProperties(const MarkerDataStructure& markerData, const LinkedDataVector& data, Real& frictionCoeff, Real& gap, Vector3D& deltaP, Vector3D& deltaV, Vector3D& pCircle1, Vector3D& contactPoint, Vector3D& fVec, Vector3D& fFriction, Vector3D& n0, bool contactFromData = true, Vector3D* torque = nullptr) const;

    //! AUTO:  provide requested markerType for connector
    virtual Marker::Type GetRequestedMarkerType() const override
    {
        return (Marker::Type)((Index)Marker::Position + (Index)Marker::Orientation);
    }

    //! AUTO:  return object type (for node treatment in computation)
    virtual CObjectType GetType() const override
    {
        return CObjectType::Connector;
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
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::DisplacementLocal +
            (Index64)OutputVariableType::Director1 +
            (Index64)OutputVariableType::Director2 +
            (Index64)OutputVariableType::Director3 +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::Torque );
    }

};


//! AUTO: the member functions that the declarations of CObjectContactSphereTorus require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactSphereTorus::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactSphereTorus declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
