/** ***********************************************************************************************
* @class        CMarkerSuperElementSurfaceParameters
* @brief        Parameter class for CMarkerSuperElementSurface
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-26  15:39:56 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CMARKERSUPERELEMENTSURFACEPARAMETERS__H
#define CMARKERSUPERELEMENTSURFACEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class CObjectSuperElement;
#include <vector>
#include "System/SuperElementMarkerInterface.h"

//! AUTO: Parameters for class CMarkerSuperElementSurfaceParameters
class CMarkerSuperElementSurfaceParameters // AUTO:
{
public: // AUTO:
    Index bodyNumber;                             //!< AUTO: the superelement: ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF or ObjectGenericODE2
    MatrixI faces;                                //!< AUTO: one triangle per row, the mesh node numbers: 3 columns for flat triangles, or 6 for curved ones - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2 and 2-0, as FEMinterface.GetSurfaceTriangles() and GetSurfaceTriangles6() give them
    //! AUTO: default constructor with parameter initialization
    CMarkerSuperElementSurfaceParameters()
    {
        bodyNumber = EXUstd::InvalidIndex;
        faces = MatrixI();
    };
};


/** ***********************************************************************************************
* @class        CMarkerSuperElementSurface
* @brief        A surface of triangles on the mesh nodes of a superelement (ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF, ObjectGenericODE2): each triangle is a patch, flat between 3 mesh nodes or curved between 6 - the faces of the tetrahedra (Tet4, Tet10), continuous across their edges -, which deforms with the body. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, on the coordinates of the mesh nodes of the triangle where the mesh nodes are nodes (ObjectSolidFEM), else on all coordinates of the superelement. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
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

//! AUTO: CMarkerSuperElementSurface
class CMarkerSuperElementSurface: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerSuperElementSurfaceParameters parameters; //! AUTO: contains all parameters for CMarkerSuperElementSurface

public: // AUTO:
    mutable std::vector<SuperElementMarkerInterface> faceCoordinates;    //!< per face the coordinates of its mesh nodes (frame, then the mesh nodes); no subset: all coordinates of the superelement
    mutable std::vector<SuperElementMarkerInterface> meshNodeInterfaces;    //!< per mesh node of the faces the interface of the node alone, as MarkerSuperElementPosition, after Assemble
    mutable ArrayIndex meshNodeIndex;    //!< per mesh node of the superelement the index in meshNodeInterfaces, -1 if not on a face
    mutable bool coordinatesDependOnPatch = false;    //!< a face has its own coordinates
    //! the number of nodes per face, 3 or 6
    Index NodesPerFace() const { return parameters.faces.NumberOfColumns(); }

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerSuperElementSurfaceParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerSuperElementSurfaceParameters& GetParameters() const { return parameters; }

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

    //! AUTO:  operations done after Assemble(), after those of the objects (#3450)
    virtual void PostAssemble(const CSystemData& cSystemData) override;

    //! AUTO:  the surface of a surface marker at patch and (u, v): position and its derivatives, normal and its derivatives, velocities, and with computeJacobian the Jacobians (current configuration only)
    virtual void ComputeSurfaceData(const CSystemData& cSystemData, Index patch, Real u, Real v, bool computeJacobian, SurfaceMarkerData& surfaceData, ConfigurationType configuration) const override;

    //! AUTO:  the closest point of a surface marker to the global point x, on patch started at (u, v), or with allPatches over the patches whose boxes are closer than searchDistance; false if the iteration did not converge
    virtual bool ClosestSurfacePoint(const CSystemData& cSystemData, const Vector3D& x, Index& patch, Real& u, Real& v, bool allPatches, Real searchDistance, ConfigurationType configuration) const override;

    //! AUTO:  the number of patches of a surface marker
    virtual Index NumberOfSurfacePatches() const override
    {
        return parameters.faces.NumberOfRows();
    }

    //! AUTO:  appends the ODE2 coordinates on which the surface of a surface marker at patch depends, in the order of the columns of its Jacobians; patch = -1: all coordinates of the surface
    virtual void GetSurfaceODE2Coordinates(const CSystemData& cSystemData, Index patch, ArrayIndex& ltgODE2) const override;

    //! AUTO:  true if the coordinates of a surface marker depend on the patch
    virtual bool SurfaceCoordinatesDependOnPatch() const override
    {
        return coordinatesDependOnPatch;
    }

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
