/** ***********************************************************************************************
* @class        CMarkerRigidCurveParameters
* @brief        Parameter class for CMarkerRigidCurve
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

#ifndef CMARKERRIGIDCURVEPARAMETERS__H
#define CMARKERRIGIDCURVEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Linalg/GeometryCurve.h" //the curve of the marker

//! AUTO: Parameters for class CMarkerRigidCurveParameters
class CMarkerRigidCurveParameters // AUTO:
{
public: // AUTO:
    Index markerNumber;                           //!< AUTO: the rigid marker (position and orientation) whose frame carries the curve
    Matrix segments;                              //!< AUTO: the segments of the curve in the frame of the marker markerNumber, one row per segment, as exudyn.cUtilities.Curve takes them and the functions of exudyn.curves write them
    //! AUTO: default constructor with parameter initialization
    CMarkerRigidCurveParameters()
    {
        markerNumber = EXUstd::InvalidIndex;
        segments = Matrix();
    };
};


/** ***********************************************************************************************
* @class        CMarkerRigidCurve
* @brief        A curve in 3D on a rigid marker: the curve, of polynomial and screw segments as exudyn.cUtilities.Curve and the functions of exudyn.curves give it, is fixed in the frame of the marker markerNumber - a rigid body, a rigid node, a link of an ObjectKinematicTree, the frame of a superelement - and moves with it; on a planar body (ObjectRigidBody2D, NodeRigidBody2D) the curve lies in the plane z = 0 of the marker. The marker is evaluated at a curve parameter s and a segment, which its user gives: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, all from the marker underneath. It has no position of its own for connectors and loads of a point; its users are the joints and contacts on curves. From Python, mbs.GetMarkerCurveOutput evaluates it.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

//! AUTO: CMarkerRigidCurve
class CMarkerRigidCurve: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerRigidCurveParameters parameters; //! AUTO: contains all parameters for CMarkerRigidCurve
    mutable EGeometry::Curve curve;               //!< AUTO: the curve of the segments, built when the parameters change

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CMarkerRigidCurve()
    {
        curve = EGeometry::Curve();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerRigidCurveParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerRigidCurveParameters& GetParameters() const { return parameters; }

    //! AUTO:  Write (Reference) access to:the curve of the segments, built when the parameters change
    void SetCurve(const EGeometry::Curve& value) { curve = value; }
    //! AUTO:  Read (Reference) access to:the curve of the segments, built when the parameters change
    const EGeometry::Curve& GetCurve() const { return curve; }
    //! AUTO:  Read (Reference) access to:the curve of the segments, built when the parameters change
    EGeometry::Curve& GetCurve() { return curve; }

    //! AUTO:  a parameter of the marker was changed, so what it computed at Assemble is computed again (#3450)
    virtual void ParametersHaveChanged() override;

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

    //! AUTO:  the curve of a curve marker at segment and s: position and its derivatives by s, frame, curvature vector, velocities, and with computeJacobian the Jacobians (current configuration only)
    virtual void ComputeCurveData(const CSystemData& cSystemData, Index segment, Real s, bool computeJacobian, CurveMarkerData& curveData, ConfigurationType configuration) const override;

    //! AUTO:  the segment of the curve of a curve marker that contains s
    virtual Index FindCurveSegment(Real s) const override
    {
        return curve.FindSegment(s);
    }

    //! AUTO:  the active segment of a curve marker after a converged step: the segment that contains s if s has left segment by more than hysteresis, else segment; jumps is the number of segments passed
    virtual Index SwitchCurveSegment(Index segment, Real s, Real hysteresis, Index& jumps) const override
    {
        return curve.SwitchSegment(segment, s, hysteresis, jumps);
    }

    //! AUTO:  the marker whose coordinates and frame this marker uses, or invalid: a curve marker on a rigid marker
    virtual Index GetCarrierMarkerNumber() const override
    {
        return parameters.markerNumber;
    }

    //! AUTO:  the range of the curve parameter of a curve marker and its number of segments; periodic: a closed curve, of the period sEnd - sStart
    virtual void GetCurveRange(Real& sStart, Real& sEnd, Index& numberOfSegments, bool& periodic) const override
    {
        sStart = curve.SegmentStart(0); sEnd = curve.Length(); numberOfSegments = curve.NumberOfSegments(); periodic = false;
    }

    //! AUTO:  the range of the curve parameter of a segment of a curve marker (#3699)
    virtual void GetCurveSegmentRange(Index segment, Real& sStart, Real& sEnd) const override
    {
        sStart = curve.SegmentStart(segment); sEnd = (segment + 1 < curve.NumberOfSegments()) ? curve.SegmentStart(segment + 1) : curve.Length();
    }

    //! AUTO:  appends the ODE2 coordinates on which the curve of a curve marker at segment depends, in the order of the columns of its Jacobians; segment = -1: all coordinates of the curve
    virtual void GetCurveODE2Coordinates(const CSystemData& cSystemData, Index segment, ArrayIndex& ltgODE2) const override;

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  return marker type
    virtual Marker::Type GetType() const override
    {
        return Marker::Curve;
    }

    //! AUTO:  return dimension of connector, which an attached connector would have; for coordinate markers, it gives the number of coordinates used by the marker
    virtual Index GetDimension(const CSystemData& cSystemData) const override
    {
        return 3;
    }

};



#endif //#ifdef include once...
