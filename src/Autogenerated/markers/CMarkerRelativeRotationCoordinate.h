/** ***********************************************************************************************
* @class        CMarkerRelativeRotationCoordinateParameters
* @brief        Parameter class for CMarkerRelativeRotationCoordinate
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-04  23:40:38 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CMARKERRELATIVEROTATIONCOORDINATEPARAMETERS__H
#define CMARKERRELATIVEROTATIONCOORDINATEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CMarkerRelativeRotationCoordinateParameters
class CMarkerRelativeRotationCoordinateParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: the two rigid markers between which the relative rotation is measured
    Index nodeNumber;                             //!< AUTO: node number of NodeGenericData with 1 coordinate which contains the previous angle for the continuation of the angle (initialize it if needed); without a node, the angle jumps outside \f$\pm \pi\f$
    Vector3D axis0;                               //!< AUTO: unit axis in frame \f$f_0\f$ (marker 0 turned by localRotation0), about which the relative rotation is measured
    Matrix3D localRotation0;                      //!< AUTO: rotation of frame \f$f_0\f$ relative to marker 0; e.g. the joint frame where the frame of the marker is another
    Matrix3D localRotation1;                      //!< AUTO: rotation of frame \f$f_1\f$ relative to marker 1
    Real offset;                                  //!< AUTO: rotation offset [SI:1] subtracted from the measured rotation; can be used to change the zero rotation
    //! AUTO: default constructor with parameter initialization
    CMarkerRelativeRotationCoordinateParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        axis0 = Vector3D({1.,0.,0.});
        localRotation0 = EXUmath::unitMatrix3D;
        localRotation1 = EXUmath::unitMatrix3D;
        offset = 0.;
    };
};


/** ***********************************************************************************************
* @class        CMarkerRelativeRotationCoordinate
* @brief        A coordinate marker of two rigid markers which gives the rotation of the frame of marker 1 relative to the frame of marker 0 about an axis, for coordinate connectors and constraints, e.g. as the joint coordinate of a revolute joint between markers of a rigid body, a node or a superelement. It assumes that the frames rotate relative to each other only about this axis, e.g. held by a revolute joint.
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

//! AUTO: CMarkerRelativeRotationCoordinate
class CMarkerRelativeRotationCoordinate: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerRelativeRotationCoordinateParameters parameters; //! AUTO: contains all parameters for CMarkerRelativeRotationCoordinate
    mutable ArrayIndex globalODE2Coordinates;     //!< AUTO: the global ODE2 coordinates of marker 0 followed by those of marker 1, computed at Assemble
    mutable Index numberOfCoordinates0;           //!< AUTO: the number of the coordinates of marker 0 in globalODE2Coordinates

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CMarkerRelativeRotationCoordinate()
    {
        globalODE2Coordinates = ArrayIndex();
        numberOfCoordinates0 = 0;
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerRelativeRotationCoordinateParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerRelativeRotationCoordinateParameters& GetParameters() const { return parameters; }

    //! AUTO:  Write (Reference) access to:the global ODE2 coordinates of marker 0 followed by those of marker 1, computed at Assemble
    void SetGlobalODE2Coordinates(const ArrayIndex& value) { globalODE2Coordinates = value; }
    //! AUTO:  Read (Reference) access to:the global ODE2 coordinates of marker 0 followed by those of marker 1, computed at Assemble
    const ArrayIndex& GetGlobalODE2Coordinates() const { return globalODE2Coordinates; }
    //! AUTO:  Read (Reference) access to:the global ODE2 coordinates of marker 0 followed by those of marker 1, computed at Assemble
    ArrayIndex& GetGlobalODE2Coordinates() { return globalODE2Coordinates; }

    //! AUTO:  Write (Reference) access to:the number of the coordinates of marker 0 in globalODE2Coordinates
    void SetNumberOfCoordinates0(const Index& value) { numberOfCoordinates0 = value; }
    //! AUTO:  Read (Reference) access to:the number of the coordinates of marker 0 in globalODE2Coordinates
    const Index& GetNumberOfCoordinates0() const { return numberOfCoordinates0; }
    //! AUTO:  Read (Reference) access to:the number of the coordinates of marker 0 in globalODE2Coordinates
    Index& GetNumberOfCoordinates0() { return numberOfCoordinates0; }

    //! AUTO:  the number of the markers this marker is made of, e.g. the two rigid markers of a relative coordinate marker; 0 for a marker on objects or nodes
    virtual Index GetNumberOfMarkers() const override
    {
        return 2;
    }

    //! AUTO:  the marker localIndex of the markers this marker is made of
    virtual Index GetMarkerNumber(Index localIndex) const override
    {
        return parameters.markerNumbers[localIndex];
    }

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

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

    //! AUTO:  the global ODE2 coordinates of a marker that depends on a part of the coordinates of its object only, or on those of the markers it is made of, in the order of the columns of its Jacobians; nullptr: all coordinates of its objects and nodes
    virtual const ArrayIndex* GetODE2CoordinateSubset() const override
    {
        return &globalODE2Coordinates;
    }

    //! AUTO:  return marker type (for body treatment in computation)
    virtual Marker::Type GetType() const override
    {
        return (Marker::Type)((Index)Marker::Node + (Index)Marker::Coordinate + (Index)Marker::HasPostNewton);
    }

    //! AUTO:  return dimension of connector, which an attached connector would have; for coordinate markers, it gives the number of coordinates used by the marker
    virtual Index GetDimension(const CSystemData& cSystemData) const override
    {
        return 1;
    }

    //! AUTO:  return position of marker
    virtual void GetPosition(const CSystemData& cSystemData, Vector3D& position, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return velocity of marker
    virtual void GetVelocity(const CSystemData& cSystemData, Vector3D& velocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the rotation matrix of frame f0
    virtual void GetRotationMatrix(const CSystemData& cSystemData, Matrix3D& rotationMatrix, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent angular velocity of node; returns always a 3D Vector
    virtual void GetAngularVelocity(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the local angular velocity of marker 0
    virtual void GetAngularVelocityLocal(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  fill in according data for derivative of jacobian times vector v6D, e.g.: d(Jpos.T @ v6D[0:3])/dq; v6D represents 3 force components and 3 torque components in global coordinates!
    virtual void ComputeMarkerDataJacobianDerivative(const CSystemData& cSystemData, const Vector6D& v6D, MarkerData& markerData) const override;

    //! AUTO:  Perform PostNewtonStep for marker (enable continuous rotation)
    virtual void PostNewtonStep(CSystemData& cSystemData, const MarkerData& markerData) override;

};


//! AUTO: the member functions that the declarations of CMarkerRelativeRotationCoordinate require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CMarkerRelativeRotationCoordinate::ComputeMarkerData), decltype(&CMarker::ComputeMarkerData)>::value, "CMarkerRelativeRotationCoordinate declares Coordinate and must implement ComputeMarkerData; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerRelativeRotationCoordinate::PostNewtonStep), decltype(&CMarker::PostNewtonStep)>::value, "CMarkerRelativeRotationCoordinate declares HasPostNewton and must implement PostNewtonStep; the default of CMarker raises");

#endif //#ifdef include once...
