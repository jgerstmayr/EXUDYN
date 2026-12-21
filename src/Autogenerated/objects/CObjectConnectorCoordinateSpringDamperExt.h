/** ***********************************************************************************************
* @class        CObjectConnectorCoordinateSpringDamperExtParameters
* @brief        Parameter class for CObjectConnectorCoordinateSpringDamperExt
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-21  09:15:59 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONNECTORCOORDINATESPRINGDAMPEREXTPARAMETERS__H
#define COBJECTCONNECTORCOORDINATESPRINGDAMPEREXTPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h

//! AUTO: Parameters for class CObjectConnectorCoordinateSpringDamperExtParameters
class CObjectConnectorCoordinateSpringDamperExtParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers used in connector
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData for 3 data coordinates (friction mode, last sticking position, limit stop state), 4 with backlash (and the flank state), 6 with an impactModel of the limit stops or the backlash (and the two impact velocities), see description for details; must exist in case of bristle friction model, limit stops, backlash or postNewtonStepUserFunction
    Real stiffness;                               //!< AUTO: stiffness [SI:N/m] of spring; acts against relative value of coordinates
    Real damping;                                 //!< AUTO: damping [SI:N/(m s)] of damper; acts against relative velocity of coordinates
    Real offset;                                  //!< AUTO: offset between two coordinates (reference length of springs), see equation; it can be used to represent the pre-scribed drive coordinate
    Real velocityOffset;                          //!< AUTO: velocity offset of the damper force, see equation; also passed to springForceUserFunction
    Real factor0;                                 //!< AUTO: marker 0 coordinate is multiplied with factor0
    Real factor1;                                 //!< AUTO: marker 1 coordinate is multiplied with factor1
    Real dynamicFrictionForce;                    //!< AUTO: must be >= 0; dynamic (dry, Coulomb) friction force [SI:N] against relative velocity when sliding; assuming a normal force \f$f_N\f$, the friction force can be interpreted as \f$f_\mu = \mu f_N\f$
    Real staticFrictionOffsetForce;               //!< AUTO: must be >= 0; static (dry) friction offset force [SI:N]; assuming a normal force \f$f_N\f$, the friction force is limited by \f$f_\mu \le (\mu_{so} + \mu_d) f_N = f_{\mu_d} + f_{\mu_{so}}\f$
    Real stickingStiffness;                       //!< AUTO: must be >= 0; stiffness of bristles in sticking case  [SI:N/m]
    Real stickingDamping;                         //!< AUTO: must be >= 0; damping of bristles in sticking case  [SI:N/(m/s)]
    Real exponentialDecayStatic;                  //!< AUTO: must be > 0; relative velocity for exponential decay of static friction offset force [SI:m/s] against relative velocity; at \f$\Delta v = v_\mathrm{exp}\f$, the static friction offset force is reduced to 36.8\%
    Real viscousFrictionFactor;                   //!< AUTO: viscous friction factor [SI:N s/m]: the friction force part proportional to the relative velocity, acting against it in the sliding case; without dry friction and with frictionProportionalZone = 0, a damping on the relative velocity
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; if non-zero, a regularized Stribeck model is used, regularizing friction force around zero velocity - leading to zero friction force in case of zero velocity; this does not require a data node at all; if zero, the bristle model is used, which requires a data node which contains previous friction state and last sticking position
    Real limitStopsUpper;                         //!< AUTO: upper (maximum) value [SI:m] of coordinate before limit is activated; defined relative to the two marker coordinates
    Real limitStopsLower;                         //!< AUTO: lower (minimum) value [SI:m] of coordinate before limit is activated; defined relative to the two marker coordinates
    Real limitStopsStiffness;                     //!< AUTO: must be >= 0; stiffness [SI:N/m] of limit stop (contact stiffness), added to stiffness in contact; the contact law of impactModel, which never pulls
    Real limitStopsDamping;                       //!< AUTO: must be >= 0; damping [SI:N/(m/s)] of limit stop (contact damping), added to damping in contact; the contact law of impactModel, which never pulls
    bool useLimitStops;                           //!< AUTO: if True, limit stops are considered and parameters must be set accordingly; furthermore, the data node is needed
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    PythonUserFunctionBase< std::function<Real(const MainSystem&,Real,Index,Real,Real,Real,Real,Real,Real,Real,Real,Real,Real,Real)> > springForceUserFunction;//!< AUTO: A Python function which defines the spring force with 14 arguments, replacing the built-in law with its friction, limit stops and backlash, see equations section / see description below
    Real backlash;                                //!< AUTO: must be >= 0; width [SI:m] of the play about the offset, between the flanks at \f$x_\mathrm{off} \pm b/2\f$; 0 means no backlash; with backlash, the data node has 4 data coordinates
    Real backlashStiffness;                       //!< AUTO: must be >= 0; stiffness [SI:N/m] of the flank contact of the backlash, added to stiffness in contact (e.g. the mesh stiffness of a gear less the remaining stiffness inside the play); the contact law of impactModel, which never pulls
    Real backlashDamping;                         //!< AUTO: must be >= 0; damping [SI:N/(m/s)] of the flank contact of the backlash, added to damping in contact; it acts on the velocity relative to the flanks, \f$v - v_\mathrm{off}\f$
    ContactImpactModel impactModel;               //!< AUTO: the impact model of the limit stops and the flanks of the backlash, see ContactImpactModel: Linear (only limitStopsDamping and backlashDamping), HuntCrossley or GonthierCarvalhoMartins, the latter much more accurate regarding the coefficient of restitution in the full range (0, 1]; the integers 0, 1, 2 are accepted as well; with HuntCrossley or GonthierCarvalhoMartins, the data node has 6 data coordinates
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1] of the limit stops and the flanks, used by the impact models HuntCrossley and GonthierCarvalhoMartins; 0 < \f$e_\mathrm{res}\f$ <= 1
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; lower bound [SI:m/s] of the impact velocity in the impact models; a larger damping at low impact velocities and in permanent contact
    PythonUserFunctionBase< std::function<StdVector(const MainSystem&,Real,Index,Real,Real,Real,Real,const StdVector&,const StdVector&)> > postNewtonStepUserFunction;//!< AUTO: A Python function which updates the data coordinates after each Newton iteration and returns the error of the switch and a recommended step size, replacing the built-in switching of friction, limit stops and backlash; needs nodeNumber; see the section on the Post Newton Step
    //! AUTO: default constructor with parameter initialization
    CObjectConnectorCoordinateSpringDamperExtParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        stiffness = 0.;
        damping = 0.;
        offset = 0.;
        velocityOffset = 0.;
        factor0 = 1.;
        factor1 = 1.;
        dynamicFrictionForce = 0.;
        staticFrictionOffsetForce = 0.;
        stickingStiffness = 0.;
        stickingDamping = 0.;
        exponentialDecayStatic = 0.001;
        viscousFrictionFactor = 0.;
        frictionProportionalZone = 0.;
        limitStopsUpper = 0.;
        limitStopsLower = 0.;
        limitStopsStiffness = 0.;
        limitStopsDamping = 0.;
        useLimitStops = false;
        activeConnector = true;
        springForceUserFunction = 0;
        backlash = 0.;
        backlashStiffness = 0.;
        backlashDamping = 0.;
        impactModel = ContactImpactModel::Linear;
        restitutionCoefficient = 1.;
        minimumImpactVelocity = 0.;
        postNewtonStepUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CObjectConnectorCoordinateSpringDamperExt
* @brief        A 1D (scalar) spring-damper element acting on single ABRV:ODE2 coordinates, same as ObjectConnectorCoordinateSpringDamper but with extended features: friction, limit stops and a backlash (play), whose switching states are kept in a data node. It has different user function interface and additional data node as compared to ObjectConnectorCoordinateSpringDamper, but otherwise behaves very similar. The CoordinateSpringDamperExt is very useful for a single axis of a robot, a drive or a gear stage, also modelled with a KinematicTree, as it can add friction, limits and play based on physical properties. It is highly recommended, to use the bristle model for friction with frictionProportionalZone=0 in case of implicit integrators (GeneralizedAlpha) as it converges better.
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

//! AUTO: CObjectConnectorCoordinateSpringDamperExt
class CObjectConnectorCoordinateSpringDamperExt: public CObjectConnector // AUTO:
{
protected: // AUTO:
    CObjectConnectorCoordinateSpringDamperExtParameters parameters; //! AUTO: contains all parameters for CObjectConnectorCoordinateSpringDamperExt

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectConnectorCoordinateSpringDamperExtParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectConnectorCoordinateSpringDamperExtParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.springForceUserFunction);
        list.Append(&parameters.postNewtonStepUserFunction);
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
        return (parameters.nodeNumber==EXUstd::InvalidIndex) ? 0 : 1;
    }

    //! AUTO:  needed in order to create ltg-lists for data variable of connector
    virtual Index GetDataVariablesSize() const override
    {
        return (parameters.impactModel != ContactImpactModel::Linear && (parameters.useLimitStops || parameters.backlash != 0)) ? 6 : ((parameters.backlash != 0) ? 4 : 3);
    }

    //! AUTO:  return true, if object has a computation user function
    virtual bool HasUserFunction() const override
    {
        return (parameters.springForceUserFunction!=0) || (parameters.postNewtonStepUserFunction!=0);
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

    //! AUTO:  the right-hand side on the connector interface of coordinate markers
    virtual bool ComputeODE2LHSConnector(const CSystemData& systemData, TemporaryComputationData& temp, Vector& localODE2Lhs) const override
    {
        ConnectorODE2LHSCoordinateMarkers(systemData, temp, *this, localODE2Lhs); return true;
    }

    //! AUTO:  the Jacobian by local numerical differentiation of the force by the marker kinematics (#3201)
    virtual bool ComputeJacobianODE2Connector(const CSystemData& systemData, TemporaryComputationData& temp, Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero) const override
    {
        ConnectorJacobianODE2CoordinateMarkersNumerical(systemData, temp, *this, factorODE2, factorODE2_t, jacobianDerivativeNonZero); return true;
    }

    //! AUTO:  its Jacobian needs dv/dq and domega/dq of every marker; else CSystem differentiates it (#3201)
    virtual bool RequestsVelocityDerivative() const override
    {
        return true;
    }

    //! AUTO:  the generalized forces on the two coordinates, with factor0 and factor1 (#2745)
    virtual void ComputeConnectorForcesCoordinate(FlatArray<const MarkerCoordinate<Real>> markers, Real t, FlatArray<Real> forces) const override;

    //! AUTO:  the force of the connector from relative position and velocity (#2745)
    void ComputeSpringForceRelative(Real relPos, Real relVel, Real t, Real& force) const;

    //! AUTO:  flag to be set for connectors, which use DiscontinuousIteration
    virtual bool HasDiscontinuousIteration() const override
    {
        return (( (parameters.dynamicFrictionForce != 0 || parameters.staticFrictionOffsetForce != 0) && parameters.frictionProportionalZone == 0) || parameters.useLimitStops || parameters.backlash != 0 || parameters.postNewtonStepUserFunction != 0);
    }

    //! AUTO:  function called after Newton method; returns a residual error (force)
    virtual Real PostNewtonStep(const MarkerDataStructure& markerDataCurrent, PostNewtonFlags::Type& flags, Real& recommendedStepSize) override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

    //! AUTO:  provide requested markerType for connector
    virtual Marker::Type GetRequestedMarkerType() const override
    {
        return Marker::Coordinate;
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

    //! AUTO:  compute spring damper force helper function
    void ComputeSpringForce(const MarkerDataStructure& markerData, Real& relPos, Real& relVel, Real& force) const;

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionForce(Real& force, const MainSystemBase& mainSystem, Real t, Real relPos, Real relVel) const;

    //! AUTO:  call of postNewtonStepUserFunction; writes the new data coordinates into dataCoordinates and returns the error; implemented in evaluateUserFunctions.cpp
    Real EvaluateUserFunctionPostNewtonStep(Real t, Real relPos, Real relVel, Vector& dataCoordinates, Real& recommendedStepSize) const;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Force );
    }

};


//! AUTO: the member functions that the declarations of CObjectConnectorCoordinateSpringDamperExt require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectConnectorCoordinateSpringDamperExt::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectConnectorCoordinateSpringDamperExt declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
