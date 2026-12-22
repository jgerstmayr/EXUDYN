/** ***********************************************************************************************
* @class        VisualizationObjectContactSurfaceSurface
* @brief        A penalty contact between two surface markers: the Gauss points of the patches of surface 0 (marker 0; all patches or a list) each against the closest point of surface 1 (marker 1), with its own active patch, node to surface in one direction; the contact pressure integrated over surface 0. A body resting, rolling or sliding on a surface; a symmetric contact is a second item with the markers swapped. Contact law and friction per point as for ObjectContactSphereSurface.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-22  11:23:11 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTCONTACTSURFACESURFACE__H
#define VISUALIZATIONOBJECTCONTACTSURFACESURFACE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectContactSurfaceSurface: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color of the item number; if R==-1, connectors.defaultColor is used; the surfaces are drawn in contact.color.surfaces

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectContactSurfaceSurface()
    {
        show = true;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
    };

    // AUTO: access functions
    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

    //! AUTO:  this function is needed to distinguish connector objects from body objects
    virtual bool IsConnector() const override
    {
        return true;
    }

    //! AUTO:  Write (Reference) access to:RGBA color of the item number; if R==-1, connectors.defaultColor is used; the surfaces are drawn in contact.color.surfaces
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the item number; if R==-1, connectors.defaultColor is used; the surfaces are drawn in contact.color.surfaces
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the item number; if R==-1, connectors.defaultColor is used; the surfaces are drawn in contact.color.surfaces
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
