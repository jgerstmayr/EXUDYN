/** ***********************************************************************************************
* @class        CObjectConnectorInterfaceSpringDamperParameters
* @brief        Parameter class for CObjectConnectorInterfaceSpringDamper
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-26  08:27:50 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONNECTORINTERFACESPRINGDAMPERPARAMETERS__H
#define COBJECTCONNECTORINTERFACESPRINGDAMPERPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CObjectConnectorInterfaceSpringDamperParameters
class CObjectConnectorInterfaceSpringDamperParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: the two markers: MarkerSuperElementInterface, or a rigid marker on one side
    Real stiffness;                               //!< AUTO: must be >= 0; the penalty stiffness of the relative displacement
    Real rotationalStiffness;                     //!< AUTO: must be >= 0; the penalty stiffness of the relative rotation
    Real fieldStiffness;                          //!< AUTO: must be >= 0; the penalty stiffness of the difference of the field amplitudes
    Real damping;                                 //!< AUTO: must be >= 0; the damping of the relative velocity
    Real rotationalDamping;                       //!< AUTO: must be >= 0; the damping of the relative angular velocity
    Real fieldDamping;                            //!< AUTO: must be >= 0; the damping of the rates of the field amplitudes
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector
    //! AUTO: default constructor with parameter initialization
    CObjectConnectorInterfaceSpringDamperParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        stiffness = 0.;
        rotationalStiffness = 0.;
        fieldStiffness = 0.;
        damping = 0.;
        rotationalDamping = 0.;
        fieldDamping = 0.;
        activeConnector = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectConnectorInterfaceSpringDamper
* @brief        A penalty spring-damper between two interfaces, for equal positions, equal rotations and equal amplitudes of the interface fields of two MarkerSuperElementInterface, so that two reduced bodies cut at an interface deform as one body; a rigid marker on one side pulls the fields of the other to zero.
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

//! AUTO: CObjectConnectorInterfaceSpringDamper
class CObjectConnectorInterfaceSpringDamper: public CObjectConnector // AUTO:
{
protected: // AUTO:
    CObjectConnectorInterfaceSpringDamperParameters parameters; //! AUTO: contains all parameters for CObjectConnectorInterfaceSpringDamper

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectConnectorInterfaceSpringDamperParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectConnectorInterfaceSpringDamperParameters& GetParameters() const { return parameters; }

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

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs, const MarkerDataStructure& markerData) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t);
    }

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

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

    //! AUTO:  the number of fields of marker 0 or 1, 0 for a marker other than MarkerSuperElementInterface
    Index NumberOfFields(Index side) const;

    //! AUTO:  the relative displacement, rotation, velocity, angular velocity in the frame of marker 0 and the differences of the field amplitudes and of their rates
    void ComputeRelativeMotion(const MarkerDataStructure& markerData, Vector3D& displacementLocal, Vector3D& rotation, Vector3D& velocityLocal, Vector3D& angularVelocityLocal, Vector& fieldDifference, Vector& fieldDifference_t) const;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::DisplacementLocal +
            (Index64)OutputVariableType::Rotation +
            (Index64)OutputVariableType::Coordinates +
            (Index64)OutputVariableType::ForceLocal +
            (Index64)OutputVariableType::TorqueLocal );
    }

};


//! AUTO: the member functions that the declarations of CObjectConnectorInterfaceSpringDamper require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectConnectorInterfaceSpringDamper::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectConnectorInterfaceSpringDamper declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
