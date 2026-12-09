/** ***********************************************************************************************
* @class        VisualizationMarkerSuperElementSurface
* @brief        A surface of triangles on the mesh nodes of a superelement (ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF, ObjectGenericODE2): each triangle is a patch, flat between 3 mesh nodes or curved between 6 - the faces of the tetrahedra (Tet4, Tet10), continuous across their edges -, or with patchType = 1 a smooth triangle over its corners, tangent plane continuous across the edges, which deforms with the body; faces of 4 or 8 mesh nodes, the quadrilaterals of the hexahedra, wedges and pyramids, give the faces of LoadSurfacePressure only, no patches for the contacts. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, on the coordinates of the mesh nodes the triangle depends on where the mesh nodes are nodes (ObjectSolidFEM, ObjectGenericODE2), else on all coordinates of the superelement. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces and LoadSurfacePressure, a pressure on its faces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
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

#ifndef VISUALIZATIONMARKERSUPERELEMENTSURFACE__H
#define VISUALIZATIONMARKERSUPERELEMENTSURFACE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerSuperElementSurface: public VisualizationMarker // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color of the drawn mesh nodes; R=-1.f means, that the default color of the markers is used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerSuperElementSurface()
    {
        show = true;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
    };

    // AUTO: access functions
    //! AUTO:  Write (Reference) access to:RGBA color of the drawn mesh nodes; R=-1.f means, that the default color of the markers is used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the drawn mesh nodes; R=-1.f means, that the default color of the markers is used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the drawn mesh nodes; R=-1.f means, that the default color of the markers is used
    Float4& GetColor() { return color; }

    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
