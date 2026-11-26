/** ***********************************************************************************************
* @class        CObjectConnectorInterfaceSpringDamperParameters
* @brief        Parameter class for CObjectConnectorInterfaceSpringDamper
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-26  08:44:12 (last modified)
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

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code

//! AUTO: Parameters for class CObjectConnectorInterfaceSpringDamperParameters
class CObjectConnectorInterfaceSpringDamperParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: the two markers: MarkerSuperElementInterface, or a rigid marker on one side or on both
    Real normalStiffness;                         //!< AUTO: must be >= 0; the stiffness of the layer normal to the interface, of the whole layer for weights of the sum 1 [SI:N/m]
    Real tangentialStiffness;                     //!< AUTO: must be >= 0; the stiffness of the layer in the plane of the interface [SI:N/m]
    Real normalDamping;                           //!< AUTO: must be >= 0; the damping of the layer normal to the interface [SI:N/(m s)]
    Real tangentialDamping;                       //!< AUTO: must be >= 0; the damping of the layer in the plane of the interface [SI:N/(m s)]
    Matrix integrationPoints;                     //!< AUTO: the coordinates of the integration points, one row per point, e.g. the points of exudyn.FEM.InterfaceQuadrature; no rows: the mesh nodes of the interface marker
    Vector integrationWeights;                    //!< AUTO: the weights of the integration points; empty with no integrationPoints: the weighting factors of the interface marker
    PythonUserFunctionBase< std::function<StdVector3D(const MainSystem&,Real,Index,Index,Real,Real,StdVector3D,StdVector3D)> > tractionUserFunction;//!< AUTO: A Python function which computes the traction at an integration point instead of the linear law; see description below
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector
    //! AUTO: default constructor with parameter initialization
    CObjectConnectorInterfaceSpringDamperParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        normalStiffness = 0.;
        tangentialStiffness = 0.;
        normalDamping = 0.;
        tangentialDamping = 0.;
        integrationPoints = Matrix();
        integrationWeights = Vector();
        tractionUserFunction = 0;
        activeConnector = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectConnectorInterfaceSpringDamper
* @brief        An elastic layer between two interfaces: the relative displacement of the two interfaces at integration points over the interface - the nodes of the interface, or points given -, with a normal and a tangential stiffness and damping per point, or a traction user function for nonlinear laws, gaps and contact; on MarkerSuperElementInterface, whose fields give the deformation of the interface at the points, or on a rigid marker on one side, so that two reduced bodies cut at an interface deform as one body.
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

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.tractionUserFunction);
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

    //! AUTO:  return true, if object has a computation user function
    virtual bool HasUserFunction() const override
    {
        return (parameters.tractionUserFunction!=0);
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

    //! AUTO:  the tractions at the integration points, their generalized forces added to ode2Lhs (if not nullptr) and their resultants in the frame of marker 0
    void ComputeLayer(const MarkerDataStructure& markerData, Real t, Vector* ode2Lhs, Vector3D& forceLocal, Vector3D& torqueLocal) const;

    //! AUTO:  call of tractionUserFunction; implemented in evaluateUserFunctions.cpp
    void EvaluateUserFunctionTraction(Vector3D& traction, const MainSystemBase& mainSystem, Real t, Index pointIndex, Real u, Real v, const Vector3D& displacement, const Vector3D& velocity) const;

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
