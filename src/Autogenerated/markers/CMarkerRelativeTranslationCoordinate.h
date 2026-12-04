/** ***********************************************************************************************
* @class        CMarkerRelativeTranslationCoordinateParameters
* @brief        Parameter class for CMarkerRelativeTranslationCoordinate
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

#ifndef CMARKERRELATIVETRANSLATIONCOORDINATEPARAMETERS__H
#define CMARKERRELATIVETRANSLATIONCOORDINATEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CMarkerRelativeTranslationCoordinateParameters
class CMarkerRelativeTranslationCoordinateParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: the two rigid markers between which the relative translation is measured
    Vector3D axis0;                               //!< AUTO: unit axis in the frame of marker 0, along which the relative translation is measured
    Real offset;                                  //!< AUTO: translation offset [SI:m] subtracted from the translation; can be used to change the zero position
    //! AUTO: default constructor with parameter initialization
    CMarkerRelativeTranslationCoordinateParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        axis0 = Vector3D({1.,0.,0.});
        offset = 0.;
    };
};


/** ***********************************************************************************************
* @class        CMarkerRelativeTranslationCoordinate
* @brief        A coordinate marker of two rigid markers which gives the translation of marker 1 relative to marker 0 along an axis of the frame of marker 0, for coordinate connectors and constraints, e.g. as the joint coordinate of a prismatic joint between markers of a rigid body, a node or a superelement. It assumes that the markers move relative to each other only along this axis, e.g. held by a prismatic joint.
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

//! AUTO: CMarkerRelativeTranslationCoordinate
class CMarkerRelativeTranslationCoordinate: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerRelativeTranslationCoordinateParameters parameters; //! AUTO: contains all parameters for CMarkerRelativeTranslationCoordinate
    mutable ArrayIndex globalODE2Coordinates;     //!< AUTO: the global ODE2 coordinates of marker 0 followed by those of marker 1, computed at Assemble
    mutable Index numberOfCoordinates0;           //!< AUTO: the number of the coordinates of marker 0 in globalODE2Coordinates

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CMarkerRelativeTranslationCoordinate()
    {
        globalODE2Coordinates = ArrayIndex();
        numberOfCoordinates0 = 0;
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerRelativeTranslationCoordinateParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerRelativeTranslationCoordinateParameters& GetParameters() const { return parameters; }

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
        return Marker::Coordinate;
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

    //! AUTO:  the rotation matrix of marker 0
    virtual void GetRotationMatrix(const CSystemData& cSystemData, Matrix3D& rotationMatrix, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent angular velocity of node; returns always a 3D Vector
    virtual void GetAngularVelocity(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the local angular velocity of marker 0
    virtual void GetAngularVelocityLocal(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  fill in according data for derivative of jacobian times vector v6D, e.g.: d(Jpos.T @ v6D[0:3])/dq; v6D represents 3 force components and 3 torque components in global coordinates!
    virtual void ComputeMarkerDataJacobianDerivative(const CSystemData& cSystemData, const Vector6D& v6D, MarkerData& markerData) const override;

};


//! AUTO: the member functions that the declarations of CMarkerRelativeTranslationCoordinate require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CMarkerRelativeTranslationCoordinate::ComputeMarkerData), decltype(&CMarker::ComputeMarkerData)>::value, "CMarkerRelativeTranslationCoordinate declares Coordinate and must implement ComputeMarkerData; the default of CMarker raises");

#endif //#ifdef include once...
