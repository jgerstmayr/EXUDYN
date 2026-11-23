/** ***********************************************************************************************
* @class        VisualizationMarkerSuperElementCurve
* @brief        A curve through sample points embedded in a superelement (ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM, ObjectGenericODE2), curvature continuous: the cubic B-spline of the positions of the samples, each a weighted mean of mesh nodes as in MarkerSuperElementPosition, which deforms with the body, or a reference curve in the body frame plus the B-spline of the displacements of the samples. The marker is evaluated at a curve parameter s and a segment, one segment between two samples, as MarkerBeamCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, on the coordinates of the samples of the segment where the mesh nodes are nodes. Its user is ObjectJointCurve; mbs.GetMarkerCurveOutput evaluates it; FEMinterface.CurveSamples computes the samples of a curve.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-23  10:40:49 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONMARKERSUPERELEMENTCURVE__H
#define VISUALIZATIONMARKERSUPERELEMENTCURVE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerSuperElementCurve: public VisualizationMarker // AUTO:
{
protected: // AUTO:
    Index pointsPerSegment;                       //!< AUTO: must be > 0; the number of points per segment of the drawn curve
    Float4 color;                                 //!< AUTO: RGBA color of the curve; R=-1.f means, that the default color of the markers is used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerSuperElementCurve()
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
