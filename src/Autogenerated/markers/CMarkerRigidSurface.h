/** ***********************************************************************************************
* @class        CMarkerRigidSurfaceParameters
* @brief        Parameter class for CMarkerRigidSurface
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-02  18:16:21 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CMARKERRIGIDSURFACEPARAMETERS__H
#define CMARKERRIGIDSURFACEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Linalg/GeometrySurface.h" //the surface of the marker

//! AUTO: Parameters for class CMarkerRigidSurfaceParameters
class CMarkerRigidSurfaceParameters // AUTO:
{
public: // AUTO:
    Index markerNumber;                           //!< AUTO: the rigid marker (position and orientation) whose frame carries the surface
    Matrix patches;                               //!< AUTO: the patches of the surface in the frame of the marker markerNumber, one row per patch, as exudyn.cUtilities.Surface takes them and the functions of exudyn.surfaces write them
    bool twoSided;                                //!< AUTO: False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet
    Real thickness;                               //!< AUTO: must be >= 0; the thickness of the layer of a two-sided surface, whose mid-surface the patches are; must be > 0 with twoSided = True [SI:m]
    //! AUTO: default constructor with parameter initialization
    CMarkerRigidSurfaceParameters()
    {
        markerNumber = EXUstd::InvalidIndex;
        patches = Matrix();
        twoSided = false;
        thickness = 0.;
    };
};


/** ***********************************************************************************************
* @class        CMarkerRigidSurface
* @brief        A surface in 3D on a rigid marker: the surface, of patches - planes, parts of cylinders, spheres and ellipsoids, Bezier patches, the smooth triangles of a mesh - as exudyn.cUtilities.Surface and the functions of exudyn.surfaces give it, is fixed in the frame of the marker markerNumber - a rigid body, a rigid node, a link of an ObjectKinematicTree, the frame of a superelement - and moves with it. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, all from the marker underneath. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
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

//! AUTO: CMarkerRigidSurface
class CMarkerRigidSurface: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerRigidSurfaceParameters parameters; //! AUTO: contains all parameters for CMarkerRigidSurface
    mutable EGeometry::Surface surface;           //!< AUTO: the surface of the patches, built when the parameters change

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CMarkerRigidSurface()
    {
        surface = EGeometry::Surface();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerRigidSurfaceParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerRigidSurfaceParameters& GetParameters() const { return parameters; }

    //! AUTO:  Write (Reference) access to:the surface of the patches, built when the parameters change
    void SetSurface(const EGeometry::Surface& value) { surface = value; }
    //! AUTO:  Read (Reference) access to:the surface of the patches, built when the parameters change
    const EGeometry::Surface& GetSurface() const { return surface; }
    //! AUTO:  Read (Reference) access to:the surface of the patches, built when the parameters change
    EGeometry::Surface& GetSurface() { return surface; }

    //! AUTO:  a parameter of the marker was changed, so what it computed at Assemble is computed again (#3450)
    virtual void ParametersHaveChanged() override;

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

    //! AUTO:  the surface of a surface marker at patch and (u, v): position and its derivatives, normal and its derivatives, velocities, and with computeJacobian the Jacobians (current configuration only)
    virtual void ComputeSurfaceData(const CSystemData& cSystemData, Index patch, Real u, Real v, bool computeJacobian, SurfaceMarkerData& surfaceData, ConfigurationType configuration) const override;

    //! AUTO:  the closest point of a surface marker to the global point x, on patch started at (u, v), or with allPatches over the patches whose boxes are closer than searchDistance; false if the iteration did not converge
    virtual bool ClosestSurfacePoint(const CSystemData& cSystemData, const Vector3D& x, Index& patch, Real& u, Real& v, bool allPatches, Real searchDistance, ConfigurationType configuration) const override;

    //! AUTO:  the number of patches of a surface marker
    virtual Index NumberOfSurfacePatches() const override
    {
        return surface.NumberOfPatches();
    }

    //! AUTO:  the patches of a surface marker across the four edges u = 0, u = 1, v = 0, v = 1 of patch, -1 where there is none
    virtual void SurfacePatchNeighbours(Index patch, Index neighbours[4]) const override;

    //! AUTO:  the marker whose coordinates and frame this marker uses, or invalid: a curve marker on a rigid marker
    virtual Index GetCarrierMarkerNumber() const override
    {
        return parameters.markerNumber;
    }

    //! AUTO:  appends the ODE2 coordinates on which the surface of a surface marker at patch depends, in the order of the columns of its Jacobians; patch = -1: all coordinates of the surface
    virtual void GetSurfaceODE2Coordinates(const CSystemData& cSystemData, Index patch, ArrayIndex& ltgODE2) const override;

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  return marker type
    virtual Marker::Type GetType() const override
    {
        return Marker::Surface;
    }

    //! AUTO:  return dimension of connector, which an attached connector would have; for coordinate markers, it gives the number of coordinates used by the marker
    virtual Index GetDimension(const CSystemData& cSystemData) const override
    {
        return 3;
    }

};



#endif //#ifdef include once...
