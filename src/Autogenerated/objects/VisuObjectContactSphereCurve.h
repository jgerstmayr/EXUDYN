/** ***********************************************************************************************
* @class        VisualizationObjectContactSphereCurve
* @brief        A penalty contact between a sphere (marker 0) and a tube, a curve marker (marker 1) with a radius: the sphere touches the tube at the point of the curve closest to its center, found by a local Newton iteration; rigid and deformable curves. Contact law and friction as for ObjectContactSphereCylinder. With the markers of planar bodies - ObjectRigidBody2D, MarkerBeamCurve on ObjectANCFCable2D or ObjectBeamGeometricallyExact2D - it is the contact of a disc in the plane z = 0, with a signed gap.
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

#ifndef VISUALIZATIONOBJECTCONTACTSPHERECURVE__H
#define VISUALIZATIONOBJECTCONTACTSPHERECURVE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectContactSphereCurve: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Index pointsPerSegment;                       //!< AUTO: must be > 0; the number of cylinders per segment of the drawn tube
    Float4 color;                                 //!< AUTO: RGBA color of the sphere, the tube and the curve; if R==-1, the colors of contact.color are used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectContactSphereCurve()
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

    //! AUTO:  Write (Reference) access to:RGBA color of the sphere, the tube and the curve; if R==-1, the colors of contact.color are used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the sphere, the tube and the curve; if R==-1, the colors of contact.color are used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the sphere, the tube and the curve; if R==-1, the colors of contact.color are used
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
