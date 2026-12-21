/** ***********************************************************************************************
* @class        CObjectJournalBearingParameters
* @brief        Parameter class for CObjectJournalBearing
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-21  23:28:38 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTJOURNALBEARINGPARAMETERS__H
#define COBJECTJOURNALBEARINGPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
#include "Utilities/JournalBearingFilm.h" //ExuJournalBearing::Motion

//! AUTO: Parameters for class CObjectJournalBearingParameters
class CObjectJournalBearingParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers: the center of the journal (marker 0) and the center of the bearing (marker 1), whose local z axis is the axis of the bearing
    Real journalRadius;                           //!< AUTO: must be > 0; radius of the journal [SI:m]
    Real bearingRadius;                           //!< AUTO: must be > 0; radius of the bearing, larger than journalRadius; the clearance is \f$c = R_B - R_J\f$ [SI:m]
    Real bearingLength;                           //!< AUTO: must be > 0; length of the bearing along its axis [SI:m]
    Real viscosity;                               //!< AUTO: must be >= 0; dynamic viscosity of the lubricant, used if the first value of viscosityTemperature is 0 [SI:Pa s]
    Vector3D viscosityTemperature;                //!< AUTO: the viscosity of a temperature, \f$\mu(T) = A \exp(B/(T - C))\f$ of Vogel, with \f$A\f$ in Pa s and \f$B\f$, \f$C\f$ in K; `exudyn.machines.VogelParameters` gives them from the kinematic viscosities at 40 °C and 100 °C; \f$A = 0\f$: the constant viscosity
    Real temperature;                             //!< AUTO: the temperature of the film [SI:K], for viscosityTemperature, without a temperatureNode
    JournalBearingModel bearingModel;             //!< AUTO: the model of the film, see JournalBearingModel: Short (Ocvirk) or Long (Sommerfeld); the integers 0, 1 are accepted as well
    JournalBearingFilm filmBoundary;              //!< AUTO: the region of the film over which the pressure is integrated, see JournalBearingFilm: ZeroPressure, the positive pressure between the two angles where it vanishes, or FixedPiFilm, the half of the circumference from the largest gap; the integers 0, 1 are accepted as well
    Real cavitatedShear;                          //!< AUTO: must be >= 0; the share of the Couette shear in the cavitated region of the film in the friction torque, between 0 and 1: 1 the full shear of the circumference (Petroff), 0 the shear of the region of positive pressure only [SI:1]
    Real maximumEccentricityRatio;                //!< AUTO: must be > 0; the largest eccentricity ratio \f$e/c\f$ the film force is evaluated at, below 1, where it is singular [SI:1]
    Real contactStiffness;                        //!< AUTO: must be >= 0; stiffness of the asperity contact, which acts where the smallest film thickness is below transitionGap [SI:N/m] (units in case that \f$n_\mathrm{exp}=1\f$)
    Real contactDamping;                          //!< AUTO: must be >= 0; linear damping of the asperity contact [SI:N/(m s)]
    Real contactStiffnessExponent;                //!< AUTO: must be > 0; exponent in the law of the asperity contact, as in the contact primitives [SI:1]; 1 is linear
    Real transitionGap;                           //!< AUTO: must be >= 0; the smallest film thickness below which the asperities of journal and bearing touch, about the sum of their roughness depths \f$R_{z,J} + R_{z,B}\f$ [SI:m]; 0: the contact acts where the eccentricity exceeds the clearance
    Real dynamicFriction;                         //!< AUTO: must be >= 0; the friction coefficient of the asperity contact, the regularized Coulomb friction of the contact primitives [SI:1]
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit of the sliding velocity up to which the friction of the asperity contact is proportional to it [SI:m/s], as in the contact primitives
    Index temperatureNode;                        //!< AUTO: optional: a NodeGenericODE1 of one coordinate with the reference value 0, whose coordinate is the temperature \f$T\f$ [K] of the film and the bearing, the state of the lumped thermal model (see Temperature); its initial value the initial temperature
    Real heatCapacity;                            //!< AUTO: must be >= 0; heat capacity of the bearing shell and the oil in it, for the temperatureNode, > 0 [SI:J/K]
    Real heatTransfer;                            //!< AUTO: must be >= 0; heat transfer coefficient times area from the bearing to the ambient, for the temperatureNode [SI:W/K]
    Real ambientTemperature;                      //!< AUTO: ambient temperature, for the temperatureNode [SI:K]
    Real oilInletTemperature;                     //!< AUTO: temperature of the oil supplied, which replaces the side flow, for the temperatureNode [SI:K]
    Real oilDensity;                              //!< AUTO: must be >= 0; density of the oil, for the heat carried away by the side flow [SI:kg/m^3]
    Real oilHeatCapacity;                         //!< AUTO: must be >= 0; specific heat capacity of the oil, for the heat carried away by the side flow [SI:J/(kg K)]
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    PythonUserFunctionBase< std::function<StdVector6D(const MainSystem&,Real,Index,StdVector3D,StdVector3D,StdVector3D,StdVector3D,StdVector3D,StdVector3D)> > forceUserFunction;//!< AUTO: A Python function which replaces the force of the bearing model and of the contact and returns the force and the torque of the film on marker 0, the journal; see description below
    //! AUTO: default constructor with parameter initialization
    CObjectJournalBearingParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        journalRadius = 0.;
        bearingRadius = 0.;
        bearingLength = 0.;
        viscosity = 0.;
        viscosityTemperature = Vector3D({0.,0.,0.});
        temperature = 313.15;
        bearingModel = JournalBearingModel::Short;
        filmBoundary = JournalBearingFilm::ZeroPressure;
        cavitatedShear = 1.;
        maximumEccentricityRatio = 0.99;
        contactStiffness = 0.;
        contactDamping = 0.;
        contactStiffnessExponent = 1.;
        transitionGap = 0.;
        dynamicFriction = 0.;
        frictionProportionalZone = 0.001;
        temperatureNode = EXUstd::InvalidIndex;
        heatCapacity = 0.;
        heatTransfer = 0.;
        ambientTemperature = 293.15;
        oilInletTemperature = 313.15;
        oilDensity = 0.;
        oilHeatCapacity = 0.;
        activeConnector = true;
        forceUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CObjectJournalBearing
* @brief        A lubricated journal bearing between a journal (marker 0) and a bearing (marker 1), whose axis is the local z axis of marker 1: a connector without constraints, which gives only the force normal to the axis and the torque about it - the hydrodynamic force and the friction torque of the oil film by the model of the infinitely short or the infinitely long bearing, and the contact of the asperities with friction where the film becomes thinner than the transition gap (mixed friction); the viscosity of a temperature and an optional lumped thermal model; a user function for further models, which returns a force and a torque. The axial motion and the tilting of the journal are free; other joints or connectors must supply them; a planar journal, a 2D rigid body with MarkerBodyRigid, has none. The output Info gives the eccentricity ratio, the attitude angle, the Sommerfeld number and the power loss, the output Pressure the largest pressure of the film and Flow its side flow.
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

//! AUTO: CObjectJournalBearing
class CObjectJournalBearing: public CObjectConnector // AUTO:
{
protected: // AUTO:
    CObjectJournalBearingParameters parameters; //! AUTO: contains all parameters for CObjectJournalBearing

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectJournalBearingParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectJournalBearingParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.forceUserFunction);
    }

    //! AUTO:  return true, if object has a computation user function
    virtual bool HasUserFunction() const override
    {
        return (parameters.forceUserFunction!=0);
    }

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionForce(Vector3D& force, Vector3D& torque, const MainSystemBase& mainSystem, Real t, const Vector3D& relativePosition, const Vector3D& relativeVelocity, const Vector3D& angularVelocityJournal, const Vector3D& angularVelocityBearing, const Vector3D& axisBearing, const Vector3D& axisJournal) const;

    //! AUTO:  the eccentricity, its rate, the radial direction, the force and the torque of the film and the contact on marker 0, the motion of the film and the angular velocity of the journal relative to the bearing about the axis; the results of the asperity contact, if contact is given
    void ComputeBearingForce(const MarkerDataStructure& markerData, Vector3D& eccentricity, Vector3D& eccentricity_t, Vector3D& radial, Vector3D& force, Vector3D& torque, ExuJournalBearing::Motion& motion, Real& angularVelocity, ExuJournalBearing::Contact* contact = nullptr) const;

    //! AUTO:  the geometry, the viscosity at the temperature of the configuration and the model of the film
    ExuJournalBearing::Film GetFilm(ConfigurationType configuration = ConfigurationType::Current) const
    {
        return ExuJournalBearing::Film{ parameters.journalRadius, parameters.bearingRadius - parameters.journalRadius, parameters.bearingLength, GetViscosity(configuration), parameters.bearingModel, parameters.filmBoundary };
    }

    //! AUTO:  true if the film of the built-in model acts: the connector is active and has no forceUserFunction; else there is no pressure, side flow or largest pressure
    bool HasFilmModel() const
    {
        return parameters.activeConnector && !parameters.forceUserFunction;
    }

    //! AUTO:  the temperature of the film: the coordinate of the temperatureNode in the configuration, else the parameter temperature
    Real GetTemperature(ConfigurationType configuration) const;

    //! AUTO:  the viscosity of Vogel at the temperature of the configuration, or the constant viscosity
    Real GetViscosity(ConfigurationType configuration) const;

    //! AUTO:  the power loss of the film and the asperities and the side flow of the film, for the thermal model
    void ComputePowerLossAndSideFlow(const MarkerDataStructure& markerData, Real& powerLoss, Real& sideFlow) const;

    //! AUTO:  Computational function: compute right-hand-side (RHS) of first order ordinary differential equations (ODE) to 'ode1Rhs'
    virtual void ComputeODE1RHS(Vector& ode1Rhs, const MarkerDataStructure& markerData) const override;

    //! AUTO:  number of ABRV:ODE1 coordinates; needed for object?
    virtual Index GetODE1Size() const override
    {
        return (parameters.temperatureNode == EXUstd::InvalidIndex) ? 0 : 1;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        CHECKandTHROW(localIndex == 0 && parameters.temperatureNode != EXUstd::InvalidIndex, __EXUDYN_invalid_local_node);
        return parameters.temperatureNode;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return (parameters.temperatureNode == EXUstd::InvalidIndex) ? 0 : 1;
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

    //! AUTO:  the journal turns in the frame of the bearing
    virtual bool NodesWithoutLocalNewtonFrame() const override
    {
        return true;
    }

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override;

    //! AUTO:  the right-hand side on the connector interface of rigid markers
    virtual bool ComputeODE2LHSConnector(const CSystemData& systemData, TemporaryComputationData& temp, Vector& localODE2Lhs) const override
    {
        ConnectorODE2LHSRigidMarkers(systemData, temp, *this, localODE2Lhs); return true;
    }

    //! AUTO:  the Jacobian by local numerical differentiation of the force by the marker kinematics (#3201)
    virtual bool ComputeJacobianODE2Connector(const CSystemData& systemData, TemporaryComputationData& temp, Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero) const override
    {
        ConnectorJacobianODE2RigidMarkersNumerical(systemData, temp, *this, factorODE2, factorODE2_t, jacobianDerivativeNonZero); return true;
    }

    //! AUTO:  its Jacobian needs dv/dq and domega/dq of every marker; else CSystem differentiates it (#3201)
    virtual bool RequestsVelocityDerivative() const override
    {
        return true;
    }

    //! AUTO:  the force and torque on each marker from the kinematics of the two markers (#2745)
    virtual void ComputeConnectorForceRigid(FlatArray<const MarkerRigid<Real>> markers, Real t, FlatArray<Vector3D> forces, FlatArray<Vector3D> torques) const override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

    //! AUTO:  true if the output variables are computed from the marker data structure alone, so also in the visualization configuration
    virtual bool OutputVariablesInVisualization() const override
    {
        return true;
    }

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
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Distance +
            (Index64)OutputVariableType::Director1 +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::DisplacementLocal +
            (Index64)OutputVariableType::ForceLocal +
            (Index64)OutputVariableType::Torque +
            (Index64)OutputVariableType::Info +
            (Index64)OutputVariableType::Pressure +
            (Index64)OutputVariableType::Flow +
            (Index64)OutputVariableType::Temperature );
    }

    //! AUTO:  the number of components of the output variable Info, one per name of GetOutputVariableComponentNames
    static constexpr Index numberOfComponentsInfo = 12;

    //! AUTO:  the names of the components of an output variable; empty for the others
    virtual StringList GetOutputVariableComponentNames(OutputVariableType variableType) const override
    {
        if (variableType == OutputVariableType::Info) { return StringList({ "eps", "eps_t", "omega", "omegaWedge", "beta", "So", "h0", "thetaPMax", "powerLoss", "contactForce", "contactPowerLoss", "viscosity" }); }
        return StringList();
    }

};


//! AUTO: the member functions that the declarations of CObjectJournalBearing require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectJournalBearing::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectJournalBearing declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
