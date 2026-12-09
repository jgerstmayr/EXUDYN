/** ***********************************************************************************************
* @class        VisualizationMarkerNodesSurface
* @brief        The faces of 3, 4, 6 or 8 point nodes (NodePoint), for LoadSurfacePressure, a pressure on them: the nodes of single solid elements (ObjectSolidTetrahedron, ObjectSolidElement) or any other point nodes. Each face is a triangle, flat between 3 nodes or curved between 6, or a quadrilateral, between 4 nodes (bilinear) or 8 (serendipity), as the faces of the hexahedra, wedges and pyramids; all faces of a marker have the same number of nodes. The marker has no position of its own and no surface for the contacts, which take MarkerSuperElementSurface.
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

#ifndef VISUALIZATIONMARKERNODESSURFACE__H
#define VISUALIZATIONMARKERNODESSURFACE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerNodesSurface: public VisualizationMarker // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color of the drawn nodes; R=-1.f means, that the default color of the markers is used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerNodesSurface()
    {
        show = true;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
    };

    // AUTO: access functions
    //! AUTO:  Write (Reference) access to:RGBA color of the drawn nodes; R=-1.f means, that the default color of the markers is used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the drawn nodes; R=-1.f means, that the default color of the markers is used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the drawn nodes; R=-1.f means, that the default color of the markers is used
    Float4& GetColor() { return color; }

    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
