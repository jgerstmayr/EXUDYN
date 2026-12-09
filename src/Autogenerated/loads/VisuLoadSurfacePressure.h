/** ***********************************************************************************************
* @class        VisualizationLoadSurfacePressure
* @brief        Load of a pressure on the faces of a surface marker, MarkerSuperElementSurface on ObjectSolidFEM or ObjectGenericODE2, or MarkerNodesSurface on point nodes such as those of ObjectSolidTetrahedron and ObjectSolidElement: on the faces of the reference configuration, a constant load, or on the current faces, a follower load with its stiffness.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-09  08:26:42 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONLOADSURFACEPRESSURE__H
#define VISUALIZATIONLOADSURFACEPRESSURE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationLoadSurfacePressure: public VisualizationLoad // AUTO:
{
protected: // AUTO:

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationLoadSurfacePressure()
    {
        show = true;
    };

    // AUTO: access functions
    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
