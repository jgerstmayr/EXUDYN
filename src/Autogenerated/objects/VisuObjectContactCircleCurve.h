/** ***********************************************************************************************
* @class        VisualizationObjectContactCircleCurve
* @brief        A penalty contact between a circle of a rigid marker (marker 0) - a wheel, a roller, a pulley, with a sharp or a round rim - and a tube, a curve marker (marker 1) with a radius: the point of the curve closest to the circle, found by a local Newton iteration, and the point of the circle closest to it; rigid and deformable curves. Contact law, friction and user function as for ObjectContactSphereCurve. With both markers on planar bodies (ObjectRigidBody2D, MarkerBeamCurve on ObjectANCFCable2D or ObjectBeamGeometricallyExact2D) the circle lies in their plane, circleAxis along z; a disc with a sharp rim on a curve in the plane is ObjectContactSphereCurve, as the distance from the rim is unsigned.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-16  19:42:51 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTCONTACTCIRCLECURVE__H
#define VISUALIZATIONOBJECTCONTACTCIRCLECURVE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectContactCircleCurve: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Index pointsPerSegment;                       //!< AUTO: must be > 0; the number of cylinders per segment of the drawn tube
    Float4 color;                                 //!< AUTO: RGBA color of the circle, the tube and the curve; if R==-1, contact.color.cylinders and contact.color.curves are used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectContactCircleCurve()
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

    //! AUTO:  Write (Reference) access to:RGBA color of the circle, the tube and the curve; if R==-1, contact.color.cylinders and contact.color.curves are used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the circle, the tube and the curve; if R==-1, contact.color.cylinders and contact.color.curves are used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the circle, the tube and the curve; if R==-1, contact.color.cylinders and contact.color.curves are used
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
