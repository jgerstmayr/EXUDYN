/** ***********************************************************************************************
* @class        VisualizationObjectSolidElement
* @brief        A solid finite element of the types beyond the tetrahedra, total Lagrangian, geometrically nonlinear, of a material item, on nodes of type NodePoint in the node order of Abaqus: the hexahedra with 8 and 20 nodes (Hex8, Hex20; C3D8, C3D20), the wedges with 6 and 15 nodes (Wedge6, Wedge15; C3D6, C3D15) and the pyramid with 5 nodes (Pyramid5, C3D5).
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-13  21:31:23 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTSOLIDELEMENT__H
#define VISUALIZATIONOBJECTSOLIDELEMENT__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectSolidElement: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color of the object; if R==-1, use default color

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectSolidElement()
    {
        show = true;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
    };

    // AUTO: access functions
    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

    //! AUTO:  Write (Reference) access to:RGBA color of the object; if R==-1, use default color
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the object; if R==-1, use default color
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the object; if R==-1, use default color
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
