/** ***********************************************************************************************
* @class        CMarkerNodePositionParameters
* @brief        Parameter class for CMarkerNodePosition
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

#ifndef CMARKERNODEPOSITIONPARAMETERS__H
#define CMARKERNODEPOSITIONPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CMarkerNodePositionParameters
class CMarkerNodePositionParameters // AUTO:
{
public: // AUTO:
    Index nodeNumber;                             //!< AUTO: node number to which marker is attached to
    //! AUTO: default constructor with parameter initialization
    CMarkerNodePositionParameters()
    {
        nodeNumber = EXUstd::InvalidIndex;
    };
};


/** ***********************************************************************************************
* @class        CMarkerNodePosition
* @brief        A node-Marker attached to a position-based node. It can be used for connectors, joints or loads where position is required. If connectors also require orientation information, use a MarkerNodeRigid.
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

//! AUTO: CMarkerNodePosition
class CMarkerNodePosition: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerNodePositionParameters parameters; //! AUTO: contains all parameters for CMarkerNodePosition

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerNodePositionParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerNodePositionParameters& GetParameters() const { return parameters; }

    //! AUTO:  general access to node number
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
        return (Marker::Type)((Index)Marker::Node + (Index)Marker::Position + (Index)Marker::JacobianDerivativeAvailable);
    }

    //! AUTO:  return dimension of connector, which an attached connector would have; for coordinate markers, it gives the number of coordinates used by the marker
    virtual Index GetDimension(const CSystemData& cSystemData) const override
    {
        return 3;
    }

    //! AUTO:  return position of marker
    virtual void GetPosition(const CSystemData& cSystemData, Vector3D& position, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return velocity of marker
    virtual void GetVelocity(const CSystemData& cSystemData, Vector3D& velocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  fill in according data for derivative of jacobian times vector v6D, e.g.: d(Jpos.T @ v6D[0:3])/dq; v6D represents 3 force components and 3 torque components in global coordinates!
    virtual void ComputeMarkerDataJacobianDerivative(const CSystemData& cSystemData, const Vector6D& v6D, MarkerData& markerData) const override;

    //! AUTO:  dv/dq and domega/dq of the marker at fixed velocities (#3201); false if not provided
    virtual bool GetVelocity_q(const CSystemData& cSystemData, Matrix& velocity_q, Matrix& angularVelocity_q) const override;

    //! AUTO:  number of ODE2 coordinates of the node, 0 for a ground node (#2745)
    virtual Index GetODE2Size(const CSystemData& cSystemData, MarkerTemp& temp) const override;

    //! AUTO:  add J_pos^T force of the node to ode2Lhs, without the marker data (#2745)
    virtual void AddGeneralizedForce(const CSystemData& cSystemData, const Vector3D& force, MarkerTemp& temp, LinkedDataVector& ode2Lhs) const override;

};


//! AUTO: the member functions that the declarations of CMarkerNodePosition require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CMarkerNodePosition::GetPosition), decltype(&CMarker::GetPosition)>::value, "CMarkerNodePosition declares Position and must implement GetPosition; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerNodePosition::GetVelocity), decltype(&CMarker::GetVelocity)>::value, "CMarkerNodePosition declares Position and must implement GetVelocity; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerNodePosition::ComputeMarkerData), decltype(&CMarker::ComputeMarkerData)>::value, "CMarkerNodePosition declares Position and must implement ComputeMarkerData; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerNodePosition::ComputeMarkerDataJacobianDerivative), decltype(&CMarker::ComputeMarkerDataJacobianDerivative)>::value, "CMarkerNodePosition declares JacobianDerivativeAvailable and must implement ComputeMarkerDataJacobianDerivative; the default of CMarker raises");

#endif //#ifdef include once...
