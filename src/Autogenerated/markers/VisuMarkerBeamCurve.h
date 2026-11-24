/** ***********************************************************************************************
* @class        VisualizationMarkerBeamCurve
* @brief        A curve along a chain of beam elements - ANCF cables (ObjectANCFCable, ObjectANCFCable2D), ObjectANCFBeam with 2 or 3 nodes, ObjectBeamGeometricallyExact, ObjectBeamGeometricallyExact2D -, curvature continuous across the elements: the cubic B-spline of the positions of the nodes of the chain, which deforms with the beam, or a reference curve plus the B-spline of the displacements of the nodes; on the 3D beams the curve passes a point of the cross section and its frame follows the twist of the cross sections. The marker is evaluated at a curve parameter s and a segment, one segment between two neighboring nodes, as MarkerRigidCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians; a segment depends on the coordinates of the 6 nodes nearest to it, which are the coordinates of a joint on it. Its users are ObjectJointCurve and the tube contacts; mbs.GetMarkerCurveOutput evaluates it.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-24  20:59:23 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONMARKERBEAMCURVE__H
#define VISUALIZATIONMARKERBEAMCURVE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerBeamCurve: public VisualizationMarker // AUTO:
{
protected: // AUTO:
    Index pointsPerSegment;                       //!< AUTO: must be > 0; the number of points per segment of the drawn curve
    Float4 color;                                 //!< AUTO: RGBA color of the curve; R=-1.f means, that the default color of the markers is used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerBeamCurve()
    {
        show = true;
        pointsPerSegment = 8;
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
