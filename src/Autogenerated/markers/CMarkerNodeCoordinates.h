/** ***********************************************************************************************
* @class        CMarkerNodeCoordinatesParameters
* @brief        Parameter class for CMarkerNodeCoordinates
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

#ifndef CMARKERNODECOORDINATESPARAMETERS__H
#define CMARKERNODECOORDINATESPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CMarkerNodeCoordinatesParameters
class CMarkerNodeCoordinatesParameters // AUTO:
{
public: // AUTO:
    Index nodeNumber;                             //!< AUTO: node number to which marker is attached to
    bool includeReferenceCoordinates;             //!< AUTO: if True (default), the values of the marker are the coordinates plus their reference values, e.g. the absolute position of a NodePoint; if False, the coordinates alone, as the displacement of a NodePoint, as for MarkerNodeCoordinate; the velocities and the Jacobian are the same in both cases (#990)
    //! AUTO: default constructor with parameter initialization
    CMarkerNodeCoordinatesParameters()
    {
        nodeNumber = EXUstd::InvalidIndex;
        includeReferenceCoordinates = true;
    };
};


/** ***********************************************************************************************
* @class        CMarkerNodeCoordinates
* @brief        A node-Marker attached to all ABRV:ODE2 coordinates of a node. IN CONTRAST to MarkerNodeCoordinate, the marker coordinates INCLUDE the reference values by default (`includeReferenceCoordinates`)! For ABRV:ODE1 coordinates use `MarkerNodeODE1Coordinates`.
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

//! AUTO: CMarkerNodeCoordinates
class CMarkerNodeCoordinates: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerNodeCoordinatesParameters parameters; //! AUTO: contains all parameters for CMarkerNodeCoordinates

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerNodeCoordinatesParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerNodeCoordinatesParameters& GetParameters() const { return parameters; }

    //! AUTO:  access to node number; localIndex for a marker on several nodes (#3236)
    virtual Index GetNodeNumber(Index localIndex = 0) const override
    {
        return parameters.nodeNumber;
    }

    //! AUTO:  change the node number; localIndex for a marker on several nodes (#3236)
    virtual void SetNodeNumber(Index nodeNumber, Index localIndex = 0) override
    {
        parameters.nodeNumber = nodeNumber;
    }

    //! AUTO:  return marker type (for node treatment in computation)
    virtual Marker::Type GetType() const override
    {
        return (Marker::Type)((Index)Marker::Node + (Index)Marker::Coordinates + (Index)Marker::JacobianDerivativeAvailable);
    }

    //! AUTO:  return dimension of connector, which an attached connector would have; for coordinate markers, it gives the number of coordinates used by the marker
    virtual Index GetDimension(const CSystemData& cSystemData) const override
    {
        return cSystemData.GetCNodes()[parameters.nodeNumber]->GetNumberOfODE2Coordinates();
    }

    //! AUTO:  return position of marker
    virtual void GetPosition(const CSystemData& cSystemData, Vector3D& position, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  fill in according data for derivative of jacobian times vector v6D, e.g.: d(Jpos.T @ v6D[0:3])/dq; v6D represents 3 force components and 3 torque components in global coordinates!
    virtual void ComputeMarkerDataJacobianDerivative(const CSystemData& cSystemData, const Vector6D& v6D, MarkerData& markerData) const override;

};


//! AUTO: the member functions that the declarations of CMarkerNodeCoordinates require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CMarkerNodeCoordinates::ComputeMarkerData), decltype(&CMarker::ComputeMarkerData)>::value, "CMarkerNodeCoordinates declares Coordinates and must implement ComputeMarkerData; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerNodeCoordinates::ComputeMarkerDataJacobianDerivative), decltype(&CMarker::ComputeMarkerDataJacobianDerivative)>::value, "CMarkerNodeCoordinates declares JacobianDerivativeAvailable and must implement ComputeMarkerDataJacobianDerivative; the default of CMarker raises");

#endif //#ifdef include once...
