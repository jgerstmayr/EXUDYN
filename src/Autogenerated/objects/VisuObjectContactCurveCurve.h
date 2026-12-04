/** ***********************************************************************************************
* @class        VisualizationObjectContactCurveCurve
* @brief        A penalty contact between two tubes, two curve markers with a radius each: point contact at the closest points of the two curves where they cross at a large angle, line contact along a part of curve 0 where they are nearly parallel, blended in between; the closest points found by a local Newton iteration in both curve parameters; rigid and deformable curves. Contact law, impact models and friction as for ObjectContactSphereCurve, or a contact force user function.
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

#ifndef VISUALIZATIONOBJECTCONTACTCURVECURVE__H
#define VISUALIZATIONOBJECTCONTACTCURVECURVE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectContactCurveCurve: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Index pointsPerSegment;                       //!< AUTO: must be > 0; the number of cylinders per segment of the drawn tubes
    Float4 color;                                 //!< AUTO: RGBA color of the tubes and the curves; if R==-1, contact.color.cylinders and contact.color.curves are used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectContactCurveCurve()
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

    //! AUTO:  Write (Reference) access to:the number of cylinders per segment of the drawn tubes
    void SetPointsPerSegment(const Index& value) { pointsPerSegment = value; }
    //! AUTO:  Read (Reference) access to:the number of cylinders per segment of the drawn tubes
    const Index& GetPointsPerSegment() const { return pointsPerSegment; }
    //! AUTO:  Read (Reference) access to:the number of cylinders per segment of the drawn tubes
    Index& GetPointsPerSegment() { return pointsPerSegment; }

    //! AUTO:  Write (Reference) access to:RGBA color of the tubes and the curves; if R==-1, contact.color.cylinders and contact.color.curves are used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the tubes and the curves; if R==-1, contact.color.cylinders and contact.color.curves are used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the tubes and the curves; if R==-1, contact.color.cylinders and contact.color.curves are used
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
