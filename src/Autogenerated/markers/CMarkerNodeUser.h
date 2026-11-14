/** ***********************************************************************************************
* @class        CMarkerNodeUserParameters
* @brief        Parameter class for CMarkerNodeUser
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-14  01:47:45 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CMARKERNODEUSERPARAMETERS__H
#define CMARKERNODEUSERPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h

//! AUTO: Parameters for class CMarkerNodeUserParameters
class CMarkerNodeUserParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: the nodes whose coordinates the user functions get, at least one
    Vector parameters;                            //!< AUTO: the parameters of the marker, of any length, passed to the user functions; see exudyn.advancedUtilities.ParameterLayout
    PythonUserFunctionBase< std::function<Real(const MainSystem&,Real,Index,const StdVector&,const StdVector&,const StdVector&,const StdVector&)> > coordinateUserFunction;//!< AUTO: A Python user function which computes the coordinate of the marker; it must be given
    PythonUserFunctionBase< std::function<StdVector(const MainSystem&,Real,Index,const StdVector&,const StdVector&,const StdVector&,const StdVector&)> > coordinateJacobianUserFunction;//!< AUTO: A Python user function which computes the Jacobian of the coordinate; required if a connector or load is on the marker
    //! AUTO: default constructor with parameter initialization
    CMarkerNodeUserParameters()
    {
        nodeNumbers = ArrayIndex();
        parameters = Vector();
        coordinateUserFunction = 0;
        coordinateJacobianUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CMarkerNodeUser
* @brief        A coordinate marker on any number of nodes whose value is computed by a Python user function from the coordinates of these nodes, e.g. the distance of two points, the sum of two coordinates or an angle; CoordinateConstraint, CoordinateSpringDamper and LoadCoordinate use it as they use MarkerNodeCoordinate.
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

//! AUTO: CMarkerNodeUser
class CMarkerNodeUser: public CMarker // AUTO:
{
protected: // AUTO:
    //! the coordinates of the nodes, node by node: reference, total and velocity coordinates of a configuration
    void GatherCoordinates(const CSystemData& cSystemData, ConfigurationType configuration, Vector& qRef, Vector& q, Vector& q_t) const;
    //! the number of the marker in the system, for the user functions
    Index GetMarkerNumber(const CSystemData& cSystemData) const;
    CMarkerNodeUserParameters parameters; //! AUTO: contains all parameters for CMarkerNodeUser

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerNodeUserParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerNodeUserParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.coordinateUserFunction);
        list.Append(&parameters.coordinateJacobianUserFunction);
    }

    //! AUTO:  access to node number; localIndex for a marker on several nodes (#3236)
    virtual Index GetNodeNumber(Index localIndex = 0) const override
    {
        return parameters.nodeNumbers[localIndex];
    }

    //! AUTO:  change the node number; localIndex for a marker on several nodes (#3236)
    virtual void SetNodeNumber(Index nodeNumber, Index localIndex = 0) override
    {
        parameters.nodeNumbers[localIndex] = nodeNumber;
    }

    //! AUTO:  the number of nodes of a node marker: 1, more for MarkerNodeUser (#3236)
    virtual Index GetNumberOfNodes() const override
    {
        return parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  a coordinate marker on nodes; without JacobianDerivativeAvailable, so that connectors on it differentiate numerically
    virtual Marker::Type GetType() const override
    {
        return (Marker::Type)((Index)Marker::Node + (Index)Marker::Coordinate);
    }

    //! AUTO:  return dimension of connector, which an attached connector would have; for coordinate markers, it gives the number of coordinates used by the marker
    virtual Index GetDimension(const CSystemData& cSystemData) const override
    {
        return 1;
    }

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  the marker and what depends on it are drawn in the main thread (#3003)
    virtual bool AccessFunctionsCallUserFunctions() const override
    {
        return true;
    }

    //! AUTO:  call of coordinateUserFunction; implemented in evaluateUserFunctions.cpp
    Real EvaluateCoordinate(const CSystemData& cSystemData, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t) const;

    //! AUTO:  call of coordinateJacobianUserFunction, which raises if it is not given; implemented in evaluateUserFunctions.cpp
    void EvaluateCoordinateJacobian(const CSystemData& cSystemData, Vector& value, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t) const;

};


//! AUTO: the member functions that the declarations of CMarkerNodeUser require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CMarkerNodeUser::ComputeMarkerData), decltype(&CMarker::ComputeMarkerData)>::value, "CMarkerNodeUser declares Coordinate and must implement ComputeMarkerData; the default of CMarker raises");

#endif //#ifdef include once...
