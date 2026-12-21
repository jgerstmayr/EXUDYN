/** ***********************************************************************************************
* @class        CObjectConnectorHydraulicActuatorSimpleParameters
* @brief        Parameter class for CObjectConnectorHydraulicActuatorSimple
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

#ifndef COBJECTCONNECTORHYDRAULICACTUATORSIMPLEPARAMETERS__H
#define COBJECTCONNECTORHYDRAULICACTUATORSIMPLEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h

//! AUTO: Parameters for class CObjectConnectorHydraulicActuatorSimpleParameters
class CObjectConnectorHydraulicActuatorSimpleParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of markers used in connector
    ArrayIndex nodeNumbers;                       //!< AUTO: the node number of a NodeGenericODE1 for the 2 hydraulic pressures (reference values for this node must be zero), and, with end stops (\f$k_{st} > 0\f$), the node number of a NodeGenericData for the state of the stops, with 1 data coordinate, 2 with an impactModel other than Linear
    Real offsetLength;                            //!< AUTO: must be >= 0; offset length [SI:m] of cylinder, representing minimal distance between the two bushings at stroke=0
    Real strokeLength;                            //!< AUTO: must be > 0; stroke length [SI:m] of cylinder, representing maximum extension relative to \f$L_o\f$; the measured distance between the markers is \f$L_s+L_o\f$
    Real chamberCrossSection0;                    //!< AUTO: must be > 0; cross section [SI:m\f$^2\f$] of chamber (inner cylinder) at piston head (nut) side (0)
    Real chamberCrossSection1;                    //!< AUTO: must be >= 0; cross section [SI:m\f$^2\f$] of chamber at piston rod side (1); usually smaller than chamberCrossSection0; 0, the default, for a single-acting cylinder, whose rod side has no pressure force
    Real hoseVolume0;                             //!< AUTO: must be > 0; hose volume [SI:m\f$^3\f$] at piston head (nut) side (0); as the effective bulk modulus would go to infinity at stroke length zero, the hose volume must be greater than zero
    Real hoseVolume1;                             //!< AUTO: must be > 0; hose volume [SI:m\f$^3\f$] at piston rod side (1); as the effective bulk modulus would go to infinity at max. stroke length, the hose volume must be greater than zero
    Real valveOpening0;                           //!< AUTO: relative opening of valve \f$[-1 \ldots 1]\f$ [SI:1] at piston head (nut) side (0); positive value is valve opening towards system pressure, negative value is valve opening towards tank pressure; zero means closed valve
    Real valveOpening1;                           //!< AUTO: relative opening of valve \f$[-1 \ldots 1]\f$ [SI:1] at piston rod side (1); positive value is valve opening towards system pressure, negative value is valve opening towards tank pressure; zero means closed valve
    Real actuatorDamping;                         //!< AUTO: must be >= 0; damping [SI:N/(m\f$\,\f$s)] of hydraulic actuator (against actuator axial velocity)
    Real oilBulkModulus;                          //!< AUTO: must be > 0; bulk modulus of oil [SI:N/(m\f$^2\f$)]
    Real cylinderBulkModulus;                     //!< AUTO: must be >= 0; bulk modulus of cylinder [SI:N/(m\f$^2\f$)]; in fact, this is value represents the effect of the cylinder stiffness on the effective bulk modulus
    Real hoseBulkModulus;                         //!< AUTO: must be >= 0; bulk modulus of hose [SI:N/(m\f$^2\f$)]; in fact, this is value represents the effect of the hose stiffness on the effective bulk modulus
    Real nominalFlow;                             //!< AUTO: must be > 0; nominal flow of oil through valve [SI:m\f$^3\f$/s]
    Real systemPressure;                          //!< AUTO: system pressure [SI:N/(m\f$^2\f$)]
    Real tankPressure;                            //!< AUTO: tank pressure [SI:N/(m\f$^2\f$)]
    Real transitionPressureDifference;            //!< AUTO: must be >= 0; pressure difference [SI:N/(m\f$^2\f$)] over a valve below which the square root of the flow characteristic is replaced by a cubic polynomial with a finite derivative at 0; the default 1e4 (0.1 bar) changes the flow only near a chamber at the system or tank pressure
    Real limitStopsStiffness;                     //!< AUTO: must be >= 0; stiffness [SI:N/m] of the end stops at the stroke 0 and strokeLength; 0: no end stops; with end stops, nodeNumbers needs the data node
    Real limitStopsDamping;                       //!< AUTO: must be >= 0; damping [SI:N/(m/s)] of the end stops, in contact only; the stops never pull
    ContactImpactModel impactModel;               //!< AUTO: the impact model of the end stops, see ContactImpactModel: Linear (only limitStopsDamping), HuntCrossley or GonthierCarvalhoMartins; the integers 0, 1, 2 are accepted as well; with HuntCrossley or GonthierCarvalhoMartins, the data node has 2 data coordinates
    Real restitutionCoefficient;                  //!< AUTO: must be > 0; coefficient of restitution [SI:1] of the end stops, used by the impact models HuntCrossley and GonthierCarvalhoMartins; 0 < \f$e_\mathrm{res}\f$ <= 1
    Real minimumImpactVelocity;                   //!< AUTO: must be >= 0; lower bound [SI:m/s] of the impact velocity in the impact models; a larger damping at low impact velocities and in permanent contact
    bool useChamberVolumeChange;                  //!< AUTO: if True, the pressure build up equations include the change of oil stiffness due to change of chamber volume
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    //! AUTO: default constructor with parameter initialization
    CObjectConnectorHydraulicActuatorSimpleParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumbers = ArrayIndex();
        offsetLength = 0.;
        strokeLength = 0.;
        chamberCrossSection0 = 0.;
        chamberCrossSection1 = 0.;
        hoseVolume0 = 0.;
        hoseVolume1 = 0.;
        valveOpening0 = 0.;
        valveOpening1 = 0.;
        actuatorDamping = 0.;
        oilBulkModulus = 0.;
        cylinderBulkModulus = 0.;
        hoseBulkModulus = 0.;
        nominalFlow = 0.;
        systemPressure = 0.;
        tankPressure = 0.;
        transitionPressureDifference = 10000.;
        limitStopsStiffness = 0.;
        limitStopsDamping = 0.;
        impactModel = ContactImpactModel::Linear;
        restitutionCoefficient = 1.;
        minimumImpactVelocity = 0.;
        useChamberVolumeChange = false;
        activeConnector = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectConnectorHydraulicActuatorSimple
* @brief        A basic hydraulic actuator with pressure build up equations, double-acting, or single-acting with chamberCrossSection1 = 0. The actuator follows a valve input value, which results in a in- or outflow of fluid depending on the pressure difference. Valve values are set by parameters, e.g. with the `MainSystem` `PreStepUserFunction(...)`. Optional end stops at the stroke limits 0 and strokeLength, with a data node.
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

//! AUTO: CObjectConnectorHydraulicActuatorSimple
class CObjectConnectorHydraulicActuatorSimple: public CObjectConnector // AUTO:
{
protected: // AUTO:
    CObjectConnectorHydraulicActuatorSimpleParameters parameters; //! AUTO: contains all parameters for CObjectConnectorHydraulicActuatorSimple

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectConnectorHydraulicActuatorSimpleParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectConnectorHydraulicActuatorSimpleParameters& GetParameters() const { return parameters; }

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

    //! AUTO:  Computational function: compute right-hand-side (RHS) of first order ordinary differential equations (ODE) to 'ode1Rhs'
    virtual void ComputeODE1RHS(Vector& ode1Rhs, const MarkerDataStructure& markerData) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override;

    //! AUTO:  flag to be set for connectors, which use DiscontinuousIteration
    virtual bool HasDiscontinuousIteration() const override
    {
        return parameters.limitStopsStiffness != 0;
    }

    //! AUTO:  function called after Newton method; returns a residual error (force)
    virtual Real PostNewtonStep(const MarkerDataStructure& markerDataCurrent, PostNewtonFlags::Type& flags, Real& recommendedStepSize) override;

    //! AUTO:  the Jacobian of the ABRV:ODE2 ABRV:LHS by the two pressures, analytic, with the marker Jacobians of the connector interface (#3201)
    virtual void ComputeJacobianODE2_ODE1(const CSystemData& systemData, TemporaryComputationData& temp, ResizableMatrix& jacobian) const override;

    //! AUTO:  the Jacobian of the two pressure equations by the pressures and by the coordinates and velocities of the markers, analytic (#3214)
    virtual bool ComputeJacobianODE1RHSConnector(const CSystemData& systemData, TemporaryComputationData& temp, ResizableMatrix& jacobianODE1, ResizableMatrix& jacobianODE2, ResizableMatrix& jacobianODE2_t) const override;

    //! AUTO:  the bulk modulus per chamber volume of the two chambers at the stroke, for the pressure equations and their Jacobian (#3214)
    template<class TReal> void ComputeBulkModulusPerVolume(TReal stroke, TReal* modulusPerVolume) const;

    //! AUTO:  the flow into chamber i through its valve and its derivative by the pressure of the chamber (#3214)
    void ComputeValveFlow(Index i, Real pressure, Real& flow, Real& flow_p) const;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

    //! AUTO:  provide requested markerType for connector
    virtual Marker::Type GetRequestedMarkerType() const override
    {
        return Marker::Position;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        return parameters.nodeNumbers[localIndex];
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        parameters.nodeNumbers[localIndex]=nodeNumber;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  number of ABRV:ODE1 coordinates; needed for object?
    virtual Index GetODE1Size() const override;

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

    //! AUTO:  compute connector force and further properties (relative position, etc.) for unique functionality and output
    void ComputeConnectorProperties(const MarkerDataStructure& markerData, Vector3D& relPos, Vector3D& relVel, Real& linearVelocity, Real& force, Vector3D& forceDirection) const;

    //! AUTO:  the right-hand side on the connector interface of position markers
    virtual bool ComputeODE2LHSConnector(const CSystemData& systemData, TemporaryComputationData& temp, Vector& localODE2Lhs) const override
    {
        ConnectorODE2LHSPositionMarkers(systemData, temp, *this, localODE2Lhs); return true;
    }

    //! AUTO:  the Jacobian by automatic differentiation of the force (#2745)
    virtual bool ComputeJacobianODE2Connector(const CSystemData& systemData, TemporaryComputationData& temp, Real factorODE2, Real factorODE2_t, bool jacobianDerivativeNonZero) const override
    {
        ConnectorJacobianODE2PositionMarkers(systemData, temp, *this, factorODE2, factorODE2_t, jacobianDerivativeNonZero); return true;
    }

    //! AUTO:  the force on marker 1 from the kinematics of the two markers (#2745)
    virtual void ComputeConnectorForcePosition(FlatArray<const MarkerPosition<Real>> markers, Real t, Vector3D& force) const override;

    //! AUTO:  the same force with automatic differentiation, for the Jacobian (#3201)
    virtual void ComputeConnectorForcePositionDiff(FlatArray<const MarkerPosition<DRealPositionMarkers>> markers, Real t, SlimVectorBase<DRealPositionMarkers, 3>& force) const override;

    //! AUTO:  the force of the actuator from the kinematics of its markers and the pressures of its node, shared by the connector interface and the output variables (#2745)
    template<class TReal> void ComputeActuatorForce(const SlimVectorBase<TReal, 3>& position0, const SlimVectorBase<TReal, 3>& position1, const SlimVectorBase<TReal, 3>& velocity0, const SlimVectorBase<TReal, 3>& velocity1, SlimVectorBase<TReal, 3>& relPos, SlimVectorBase<TReal, 3>& relVel, TReal& linearVelocity, TReal& force, SlimVectorBase<TReal, 3>& forceDirection) const;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Distance +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::VelocityLocal +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::Pressure +
            (Index64)OutputVariableType::Flow );
    }

};


//! AUTO: the member functions that the declarations of CObjectConnectorHydraulicActuatorSimple require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectConnectorHydraulicActuatorSimple::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectConnectorHydraulicActuatorSimple declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
