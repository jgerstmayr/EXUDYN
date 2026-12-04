/** ***********************************************************************************************
* @class        VisualizationObjectContactCurveSurface
* @brief        A penalty contact between a tube, a curve marker (marker 0) with a radius, and a surface marker (marker 1): a rope over a sheave, a cable on a drum, a shaft in a bore. The tube touches the surface along its length, so the contact is a line load, integrated by 4 Gauss points per segment of the curve, each against the closest point of the surface with its own active patch; contact law and friction per point as for ObjectContactCurveTriangle.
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

#ifndef VISUALIZATIONOBJECTCONTACTCURVESURFACE__H
#define VISUALIZATIONOBJECTCONTACTCURVESURFACE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectContactCurveSurface: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Index pointsPerSegment;                       //!< AUTO: must be > 0; the number of cylinders per segment of the drawn tube
    Float4 color;                                 //!< AUTO: RGBA color of the tube and the curve; if R==-1, the colors of contact.color are used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectContactCurveSurface()
    {
        show = true;
        pointsPerSegment = 8;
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

    //! AUTO:  Write (Reference) access to:the number of cylinders per segment of the drawn tube
    void SetPointsPerSegment(const Index& value) { pointsPerSegment = value; }
    //! AUTO:  Read (Reference) access to:the number of cylinders per segment of the drawn tube
    const Index& GetPointsPerSegment() const { return pointsPerSegment; }
    //! AUTO:  Read (Reference) access to:the number of cylinders per segment of the drawn tube
    Index& GetPointsPerSegment() { return pointsPerSegment; }

    //! AUTO:  Write (Reference) access to:RGBA color of the tube and the curve; if R==-1, the colors of contact.color are used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the tube and the curve; if R==-1, the colors of contact.color are used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the tube and the curve; if R==-1, the colors of contact.color are used
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
