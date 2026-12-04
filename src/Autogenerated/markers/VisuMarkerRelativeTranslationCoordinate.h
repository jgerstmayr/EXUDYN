/** ***********************************************************************************************
* @class        VisualizationMarkerRelativeTranslationCoordinate
* @brief        A coordinate marker of two rigid markers which gives the translation of marker 1 relative to marker 0 along an axis of the frame of marker 0, for coordinate connectors and constraints, e.g. as the joint coordinate of a prismatic joint between markers of a rigid body, a node or a superelement. It assumes that the markers move relative to each other only along this axis, e.g. held by a prismatic joint.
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

#ifndef VISUALIZATIONMARKERRELATIVETRANSLATIONCOORDINATE__H
#define VISUALIZATIONMARKERRELATIVETRANSLATIONCOORDINATE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerRelativeTranslationCoordinate: public VisualizationMarker // AUTO:
{
protected: // AUTO:

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerRelativeTranslationCoordinate()
    {
        show = true;
    };

    // AUTO: access functions
    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
