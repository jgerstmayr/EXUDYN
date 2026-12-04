/** ***********************************************************************************************
* @class        VisualizationObjectContactCurveCircles
* @brief        A contact between a planar curve of straight or polynomial segments and a set of circles: the penetration, radial to each circle, is integrated along the curve, or taken at the deepest point of each contact region. The curve moves with marker 0 and defines the plane of action of the circles.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-04  00:54:03 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTCONTACTCURVECIRCLES__H
#define VISUALIZATIONOBJECTCONTACTCURVECIRCLES__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectContactCurveCircles: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color of the curve, the points and the circles; if R==-1, contact.color.curves is used for the curve and connectors.defaultColor for the rest

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectContactCurveCircles()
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

    //! AUTO:  Write (Reference) access to:RGBA color of the curve, the points and the circles; if R==-1, contact.color.curves is used for the curve and connectors.defaultColor for the rest
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the curve, the points and the circles; if R==-1, contact.color.curves is used for the curve and connectors.defaultColor for the rest
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the curve, the points and the circles; if R==-1, contact.color.curves is used for the curve and connectors.defaultColor for the rest
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
