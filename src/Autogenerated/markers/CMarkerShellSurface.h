/** ***********************************************************************************************
* @class        CMarkerShellSurfaceParameters
* @brief        Parameter class for CMarkerShellSurface
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-02  18:22:38 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CMARKERSHELLSURFACEPARAMETERS__H
#define CMARKERSHELLSURFACEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <vector>
#include <array>

//! AUTO: Parameters for class CMarkerShellSurfaceParameters
class CMarkerShellSurfaceParameters // AUTO:
{
public: // AUTO:
    ArrayIndex bodyNumbers;                       //!< AUTO: the elements of ObjectANCFThinPlate, one patch each, e.g. the elementNumbers of exudyn.shells.ShellMesh
    Real offset;                                  //!< AUTO: the distance of the surface from the midsurface along its normal; 0 for a two-sided surface, whose faces follow from the thickness; for a one-sided surface half the thickness for the face on the side of the normal, its negative for the other face [SI:m]
    bool twoSided;                                //!< AUTO: False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet
    Real thickness;                               //!< AUTO: must be >= 0; the thickness of the layer of the two-sided surface; 0: the thickness of the elements at the point, ObjectANCFThinPlate thickness [SI:m]
    //! AUTO: default constructor with parameter initialization
    CMarkerShellSurfaceParameters()
    {
        bodyNumbers = ArrayIndex();
        offset = 0.;
        twoSided = true;
        thickness = 0.;
    };
};


/** ***********************************************************************************************
* @class        CMarkerShellSurface
* @brief        A surface on elements of ObjectANCFThinPlate, a plate or shell: each element is a patch, its midsurface - the shape of the element, cubic and continuous with the tangent across the elements - or a surface parallel to it at a distance along the normal; two-sided by default, so that a contact acts on both faces of the plate, at half its thickness. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, which act on the coordinates of the element of the patch. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces, which take the coordinates of their patch. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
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

//! AUTO: CMarkerShellSurface
class CMarkerShellSurface: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerShellSurfaceParameters parameters; //! AUTO: contains all parameters for CMarkerShellSurface

public: // AUTO:
    mutable std::vector<std::array<Index, 4>> patchNeighbours;    //!< per element the elements across its edges u = 0 (nodes 0, 3), u = 1 (1, 2), v = 0 (0, 1), v = 1 (2, 3), -1: none; at Assemble

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerShellSurfaceParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerShellSurfaceParameters& GetParameters() const { return parameters; }

    //! AUTO:  the surface of a surface marker at patch and (u, v): position and its derivatives, normal and its derivatives, velocities, and with computeJacobian the Jacobians (current configuration only)
    virtual void ComputeSurfaceData(const CSystemData& cSystemData, Index patch, Real u, Real v, bool computeJacobian, SurfaceMarkerData& surfaceData, ConfigurationType configuration) const override;

    //! AUTO:  the closest point of a surface marker to the global point x, on patch started at (u, v), or with allPatches over the patches whose boxes are closer than searchDistance; false if the iteration did not converge
    virtual bool ClosestSurfacePoint(const CSystemData& cSystemData, const Vector3D& x, Index& patch, Real& u, Real& v, bool allPatches, Real searchDistance, ConfigurationType configuration) const override;

    //! AUTO:  the number of patches of a surface marker
    virtual Index NumberOfSurfacePatches() const override
    {
        return parameters.bodyNumbers.NumberOfItems();
    }

    //! AUTO:  appends the ODE2 coordinates on which the surface of a surface marker at patch depends, in the order of the columns of its Jacobians; patch = -1: all coordinates of the surface
    virtual void GetSurfaceODE2Coordinates(const CSystemData& cSystemData, Index patch, ArrayIndex& ltgODE2) const override;

    //! AUTO:  true if the coordinates of a surface marker depend on the patch
    virtual bool SurfaceCoordinatesDependOnPatch() const override
    {
        return parameters.bodyNumbers.NumberOfItems() > 1;
    }

    //! AUTO:  the patches of a surface marker across the four edges u = 0, u = 1, v = 0, v = 1 of patch, -1 where there is none
    virtual void SurfacePatchNeighbours(Index patch, Index neighbours[4]) const override
    {
        for (Index k = 0; k < 4; k++) { neighbours[k] = (patch < (Index)patchNeighbours.size()) ? patchNeighbours[patch][k] : -1; }
    }

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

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
