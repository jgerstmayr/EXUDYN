/** ***********************************************************************************************
* @class        VisualizationMarkerRigidCurve
* @brief        A curve in 3D on a rigid marker: the curve, of polynomial and screw segments as exudyn.cUtilities.Curve and the functions of exudyn.curves give it, is fixed in the frame of the marker markerNumber - a rigid body, a rigid node, a link of an ObjectKinematicTree, the frame of a superelement - and moves with it; on a planar body (ObjectRigidBody2D, NodeRigidBody2D) the curve lies in the plane z = 0 of the marker. The marker is evaluated at a curve parameter s and a segment, which its user gives: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, all from the marker underneath. It has no position of its own for connectors and loads of a point; its users are the joints and contacts on curves. From Python, mbs.GetMarkerCurveOutput evaluates it.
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

#ifndef VISUALIZATIONMARKERRIGIDCURVE__H
#define VISUALIZATIONMARKERRIGIDCURVE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerRigidCurve: public VisualizationMarker // AUTO:
{
protected: // AUTO:
    Index pointsPerSegment;                       //!< AUTO: must be > 0; the number of points per segment of the drawn curve
    Float4 color;                                 //!< AUTO: RGBA color of the curve; R=-1.f means, that the default color of the markers is used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerRigidCurve()
    {
        show = true;
        pointsPerSegment = 16;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
    };

    // AUTO: access functions
    //! AUTO:  Write (Reference) access to:the number of points per segment of the drawn curve
    void SetPointsPerSegment(const Index& value) { pointsPerSegment = value; }
    //! AUTO:  Read (Reference) access to:the number of points per segment of the drawn curve
    const Index& GetPointsPerSegment() const { return pointsPerSegment; }
    //! AUTO:  Read (Reference) access to:the number of points per segment of the drawn curve
    Index& GetPointsPerSegment() { return pointsPerSegment; }

    //! AUTO:  Write (Reference) access to:RGBA color of the curve; R=-1.f means, that the default color of the markers is used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the curve; R=-1.f means, that the default color of the markers is used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the curve; R=-1.f means, that the default color of the markers is used
    Float4& GetColor() { return color; }

    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
