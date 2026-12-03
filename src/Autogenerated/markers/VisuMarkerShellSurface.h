/** ***********************************************************************************************
* @class        VisualizationMarkerShellSurface
* @brief        A surface on elements of ObjectANCFThinPlate, a plate or shell: each element is a patch, its midsurface - the shape of the element, cubic and continuous with the tangent across the elements - or a surface parallel to it at a distance along the normal; two-sided by default, so that a contact acts on both faces of the plate, at half its thickness. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, which act on the coordinates of the element of the patch. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces, which take the coordinates of their patch. From Python, mbs.GetMarkerSurfaceOutput evaluates it.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-03  09:32:18 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONMARKERSHELLSURFACE__H
#define VISUALIZATIONMARKERSHELLSURFACE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerShellSurface: public VisualizationMarker // AUTO:
{
protected: // AUTO:
    Index pointsPerPatch;                         //!< AUTO: must be > 0; has no effect; the contact items draw the surface, with visualizationSettings.contact.show.surfaces, subdivided by its curvature and at least contact.surfaceMinTiling
    Float4 color;                                 //!< AUTO: RGBA color of the surface; R=-1.f means, that the default color of the markers is used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerShellSurface()
    {
        show = true;
        pointsPerPatch = 4;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
    };

    // AUTO: access functions
    //! AUTO:  Write (Reference) access to:has no effect; the contact items draw the surface, with visualizationSettings.contact.show.surfaces, subdivided by its curvature and at least contact.surfaceMinTiling
    void SetPointsPerPatch(const Index& value) { pointsPerPatch = value; }
    //! AUTO:  Read (Reference) access to:has no effect; the contact items draw the surface, with visualizationSettings.contact.show.surfaces, subdivided by its curvature and at least contact.surfaceMinTiling
    const Index& GetPointsPerPatch() const { return pointsPerPatch; }
    //! AUTO:  Read (Reference) access to:has no effect; the contact items draw the surface, with visualizationSettings.contact.show.surfaces, subdivided by its curvature and at least contact.surfaceMinTiling
    Index& GetPointsPerPatch() { return pointsPerPatch; }

    //! AUTO:  Write (Reference) access to:RGBA color of the surface; R=-1.f means, that the default color of the markers is used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the surface; R=-1.f means, that the default color of the markers is used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the surface; R=-1.f means, that the default color of the markers is used
    Float4& GetColor() { return color; }

    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
