/** ***********************************************************************************************
* @class        CMarkerSuperElementSurfaceParameters
* @brief        Parameter class for CMarkerSuperElementSurface
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-09  16:34:20 (last modified)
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
#include <array>
#include "System/SuperElementMarkerInterface.h"

//! AUTO: Parameters for class CMarkerSuperElementSurfaceParameters
class CMarkerSuperElementSurfaceParameters // AUTO:
{
public: // AUTO:
    Index bodyNumber;                             //!< AUTO: the superelement: ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF or ObjectGenericODE2
    MatrixI faces;                                //!< AUTO: one face per row, the mesh node numbers: 3 columns for flat triangles, or 6 for curved ones - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2 and 2-0, as FEMmodel.GetSurfaceTriangles() and GetSurfaceTriangles6() give them; for LoadSurfacePressure only also 4 or 8 columns for quadrilaterals, the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, 2-3 and 3-0, as FEMmodel.GetSolidElementFaceNodes gives them
    Index patchType;                              //!< AUTO: must be >= 0; 0: the triangles of the mesh nodes, flat or curved; 1: smooth triangles over the corners, tangent plane continuous across the edges, with the angle-weighted normals of the faces at a mesh node (see below)
    bool twoSided;                                //!< AUTO: False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet
    Real thickness;                               //!< AUTO: must be >= 0; the thickness of the layer of a two-sided surface, a sheet of triangles in a mesh, whose mid-surface the triangles are; must be > 0 with twoSided = True [SI:m]
    //! AUTO: default constructor with parameter initialization
    CMarkerSuperElementSurfaceParameters()
    {
        bodyNumber = EXUstd::InvalidIndex;
        faces = MatrixI();
        patchType = 0;
        twoSided = false;
        thickness = 0.;
    };
};


/** ***********************************************************************************************
* @class        CMarkerSuperElementSurface
* @brief        A surface of triangles on the mesh nodes of a superelement (ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF, ObjectGenericODE2): each triangle is a patch, flat between 3 mesh nodes or curved between 6 - the faces of the tetrahedra (Tet4, Tet10), continuous across their edges -, or with patchType = 1 a smooth triangle over its corners, tangent plane continuous across the edges, which deforms with the body; faces of 4 or 8 mesh nodes, the quadrilaterals of the hexahedra, wedges and pyramids, give the faces of LoadSurfacePressure only, no patches for the contacts. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, on the coordinates of the mesh nodes the triangle depends on where the mesh nodes are nodes (ObjectSolidFEM, ObjectGenericODE2), else on all coordinates of the superelement. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces and LoadSurfacePressure, a pressure on its faces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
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
    mutable std::vector<std::array<Index, 4>> patchNeighbours;    //!< per face the faces across its edges u = 0 (corners 0-2), u = 1 (1-2), v = 0 (0-1) and v = 1 (none, corner 2), -1: none; at Assemble
    mutable std::vector<ArrayIndex> faceRing;    //!< patchType 1: per face the mesh nodes it depends on, its corners first, then the other nodes of the faces at its corners
    mutable std::vector<ArrayIndex> faceRingTriangles;    //!< patchType 1: per face, per face at one of its corners, [corner 0..2, the 3 corners of that face as indices into faceRing]
    mutable std::vector<SuperElementMarkerInterface> pressureNodeInterfaces;    //!< per mesh node of the faces (meshNodeIndex) the interface of the node alone with the coordinates it depends on, for the pressure; after Assemble
    mutable std::vector<ArrayIndex> pressureNodeColumns;    //!< per mesh node of the faces the coordinates of the superelement of the columns of its Jacobian, empty: all coordinates in their order; after Assemble
    //! the mesh nodes of the faces a patch depends on: its own (3 or 6), or its 1-ring for smooth triangles
    const ArrayIndex& PatchMeshNodes(Index patch) const;
    //! patchType 1: the control points of the Gregory triangle of a patch from the positions of the mesh nodes of faceRing[patch]
    void SmoothControlPoints(Index patch, const Vector3D* x, Vector3D* controlPoints) const;
    //! the number of nodes per face, 3 or 6 (triangles), 4 or 8 (quadrilaterals, for the pressure only)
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

    //! AUTO:  the patches of a surface marker across the four edges u = 0, u = 1, v = 0, v = 1 of patch, -1 where there is none
    virtual void SurfacePatchNeighbours(Index patch, Index neighbours[4]) const override
    {
        for (Index k = 0; k < 4; k++) { neighbours[k] = (patch < (Index)patchNeighbours.size()) ? patchNeighbours[patch][k] : -1; }
    }

    //! AUTO:  appends the ODE2 coordinates on which the surface of a surface marker at patch depends, in the order of the columns of its Jacobians; patch = -1: all coordinates of the surface
    virtual void GetSurfaceODE2Coordinates(const CSystemData& cSystemData, Index patch, ArrayIndex& ltgODE2) const override;

    //! AUTO:  true if the coordinates of a surface marker depend on the patch
    virtual bool SurfaceCoordinatesDependOnPatch() const override
    {
        return coordinatesDependOnPatch;
    }

    //! AUTO:  true if a surface marker gives the forces of a pressure on its faces in the mode; false with the reason in errorString
    virtual bool GivesSurfacePressure(const CSystemData& cSystemData, PressureMode mode, STDstring& errorString) const override;

    //! AUTO:  the generalized forces of a pressure on the faces of a surface marker on the coordinates of GetSurfaceODE2Coordinates(-1), into generalizedLoad if not nullptr; with jacobian, factor times their derivative by these coordinates appended with the global indices ltg
    virtual void ComputeSurfacePressure(const CSystemData& cSystemData, Real pressure, PressureMode mode, Vector* generalizedLoad, SparseTripletVector* jacobian, const ArrayIndex* ltg, Real factor) const override;

    //! AUTO:  the positions of the nodes of a face of a surface marker in the configuration, the displacements of the Visualization configuration scaled by deformationScaleFactor; returns the number of nodes of the face
    virtual Index GetSurfaceFacePositions(const CSystemData& cSystemData, Index face, ConfigurationType configuration, Real deformationScaleFactor, Vector3D* positions) const override;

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
