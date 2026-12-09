/** ***********************************************************************************************
* @class        CMarkerNodesSurfaceParameters
* @brief        Parameter class for CMarkerNodesSurface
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

#ifndef CMARKERNODESSURFACEPARAMETERS__H
#define CMARKERNODESSURFACEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CMarkerNodesSurfaceParameters
class CMarkerNodesSurfaceParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: the nodes of the faces, NodePoint or another node of 3 position coordinates; the faces refer to them by their index in this list
    MatrixI faces;                                //!< AUTO: one face per row, indices into nodeNumbers: 3 columns for flat triangles, 6 for curved ones, 4 or 8 for quadrilaterals - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ..., as FEMmodel.GetSolidElementFaceNodes gives them
    //! AUTO: default constructor with parameter initialization
    CMarkerNodesSurfaceParameters()
    {
        nodeNumbers = ArrayIndex();
        faces = MatrixI();
    };
};


/** ***********************************************************************************************
* @class        CMarkerNodesSurface
* @brief        The faces of 3, 4, 6 or 8 point nodes (NodePoint), for LoadSurfacePressure, a pressure on them: the nodes of single solid elements (ObjectSolidTetrahedron, ObjectSolidElement) or any other point nodes. Each face is a triangle, flat between 3 nodes or curved between 6, or a quadrilateral, between 4 nodes (bilinear) or 8 (serendipity), as the faces of the hexahedra, wedges and pyramids; all faces of a marker have the same number of nodes. The marker has no position of its own and no surface for the contacts, which take MarkerSuperElementSurface.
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

//! AUTO: CMarkerNodesSurface
class CMarkerNodesSurface: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerNodesSurfaceParameters parameters; //! AUTO: contains all parameters for CMarkerNodesSurface

public: // AUTO:
    //! the number of nodes per face, 3, 4, 6 or 8
    Index NodesPerFace() const { return parameters.faces.NumberOfColumns(); }

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerNodesSurfaceParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerNodesSurfaceParameters& GetParameters() const { return parameters; }

    //! AUTO:  appends the ODE2 coordinates on which the surface of a surface marker at patch depends, in the order of the columns of its Jacobians; patch = -1: all coordinates of the surface
    virtual void GetSurfaceODE2Coordinates(const CSystemData& cSystemData, Index patch, ArrayIndex& ltgODE2) const override;

    //! AUTO:  the number of patches of a surface marker
    virtual Index NumberOfSurfacePatches() const override;

    //! AUTO:  the surface of a surface marker at patch and (u, v): position and its derivatives, normal and its derivatives, velocities, and with computeJacobian the Jacobians (current configuration only)
    virtual void ComputeSurfaceData(const CSystemData& cSystemData, Index patch, Real u, Real v, bool computeJacobian, SurfaceMarkerData& surfaceData, ConfigurationType configuration) const override;

    //! AUTO:  the closest point of a surface marker to the global point x, on patch started at (u, v), or with allPatches over the patches whose boxes are closer than searchDistance; false if the iteration did not converge
    virtual bool ClosestSurfacePoint(const CSystemData& cSystemData, const Vector3D& x, Index& patch, Real& u, Real& v, bool allPatches, Real searchDistance, ConfigurationType configuration) const override;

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
