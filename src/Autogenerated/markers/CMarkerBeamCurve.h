/** ***********************************************************************************************
* @class        CMarkerBeamCurveParameters
* @brief        Parameter class for CMarkerBeamCurve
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

#ifndef CMARKERBEAMCURVEPARAMETERS__H
#define CMARKERBEAMCURVEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Linalg/GeometryCurve.h" //the reference curve of the marker
class CNodeODE2;

//! AUTO: Parameters for class CMarkerBeamCurveParameters
class CMarkerBeamCurveParameters // AUTO:
{
public: // AUTO:
    ArrayIndex bodyNumbers;                       //!< AUTO: the elements of the chain, in their order along it, all of one type: ObjectANCFCable, ObjectANCFCable2D, ObjectANCFBeam (2 or 3 nodes), ObjectBeamGeometricallyExact or ObjectBeamGeometricallyExact2D (2 or 3 nodes)
    bool closed;                                  //!< AUTO: true for a closed chain (a belt), whose last element ends at the first node
    bool elementShape;                            //!< AUTO: false: the curvature continuous B-spline of the nodes; true: the curve of each segment is the shape of its element - on the cables their cubic Hermite polynomial, continuous with the tangent at the nodes, on the other beams the polynomial through the points of the nodes of the element -, so that a load on the curve acts on the nodes of its element only
    Vector3D director;                            //!< AUTO: on the cables and on ObjectBeamGeometricallyExact2D, a global vector whose part normal to the tangent is the normal of the frame; for a curve in a plane its normal, along z on ObjectANCFCable2D and ObjectBeamGeometricallyExact2D; not used on the 3D beams, whose frame follows the cross sections
    Vector2D sectionOffset;                       //!< AUTO: on ObjectANCFBeam and ObjectBeamGeometricallyExact, the point \f$[y,\, z]\f$ of the cross section the curve passes, in the local coordinates of the section; zero for the axis, and on the cables and on ObjectBeamGeometricallyExact2D
    Matrix referenceSegments;                     //!< AUTO: the segments of a reference curve, as exudyn.curves writes them, through the reference positions of the nodes at their curve parameters (the cumulated reference lengths of the elements); the curve is then this reference curve plus the B-spline of the nodal displacements; empty for the B-spline of the nodal positions
    //! AUTO: default constructor with parameter initialization
    CMarkerBeamCurveParameters()
    {
        bodyNumbers = ArrayIndex();
        closed = false;
        elementShape = false;
        director = Vector3D({0.,0.,1.});
        sectionOffset = Vector2D({0.,0.});
        referenceSegments = Matrix();
    };
};


/** ***********************************************************************************************
* @class        CMarkerBeamCurve
* @brief        A curve along a chain of beam elements - ANCF cables (ObjectANCFCable, ObjectANCFCable2D), ObjectANCFBeam with 2 or 3 nodes, ObjectBeamGeometricallyExact, ObjectBeamGeometricallyExact2D -, curvature continuous across the elements: the cubic B-spline of the positions of the nodes of the chain, which deforms with the beam, or a reference curve plus the B-spline of the displacements of the nodes; on the 3D beams the curve passes a point of the cross section and its frame follows the twist of the cross sections. The marker is evaluated at a curve parameter s and a segment, one segment between two neighboring nodes, as MarkerRigidCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians; a segment depends on the coordinates of the 6 nodes nearest to it, which are the coordinates of a joint on it. Its users are ObjectJointCurve and the tube contacts; mbs.GetMarkerCurveOutput evaluates it.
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

//! AUTO: CMarkerBeamCurve
class CMarkerBeamCurve: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerBeamCurveParameters parameters; //! AUTO: contains all parameters for CMarkerBeamCurve
    mutable EGeometry::Curve referenceCurve;      //!< AUTO: the curve of referenceSegments, built at Assemble

public: // AUTO:
    static constexpr Index carrierCable = 0;       //!< ObjectANCFCable or ObjectANCFCable2D: the constant director
    static constexpr Index carrierBeam = 1;        //!< ObjectANCFBeam: the cross section of the slopes
    static constexpr Index carrierRigidNodes = 2;  //!< ObjectBeamGeometricallyExact: the cross section of the rigid-body nodes
    static constexpr Index carrierRigidNodes2D = 3; //!< ObjectBeamGeometricallyExact2D: the positions of the nodes, the constant director
    mutable ArrayIndex chainNodes;    //!< the nodes of the chain, built at Assemble
    mutable ResizableVector nodeParameters; //!< the curve parameters of the nodes, the cumulated reference lengths of the elements
    mutable Index positionDimension = 3; //!< 3, 2 for ObjectANCFCable2D and ObjectBeamGeometricallyExact2D
    mutable Index carrierType = carrierCable; //!< the kind of elements, set at Assemble
    mutable ArrayIndex segmentElementFirst; //!< per segment, the chain index of the first node of its element (elementShape)
    mutable ArrayIndex segmentElementNodes; //!< per segment, the number of nodes of its element (elementShape)
    //! the number of segments, one between two neighboring nodes of the chain
    Index GetNumberOfSegments() const;
    //! on the 3D beams the point of the cross section at sectionOffset of a node and, if director != nullptr, the y-axis of its cross section
    Vector3D ComputeNodeCurvePoint(const CNodeODE2& node, ConfigurationType configuration, Vector3D* director) const;
    //! AUTO: default constructor with parameter initialization
    CMarkerBeamCurve()
    {
        referenceCurve = EGeometry::Curve();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerBeamCurveParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerBeamCurveParameters& GetParameters() const { return parameters; }

    //! AUTO:  Write (Reference) access to:the curve of referenceSegments, built at Assemble
    void SetReferenceCurve(const EGeometry::Curve& value) { referenceCurve = value; }
    //! AUTO:  Read (Reference) access to:the curve of referenceSegments, built at Assemble
    const EGeometry::Curve& GetReferenceCurve() const { return referenceCurve; }
    //! AUTO:  Read (Reference) access to:the curve of referenceSegments, built at Assemble
    EGeometry::Curve& GetReferenceCurve() { return referenceCurve; }

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

    //! AUTO:  the curve of a curve marker at segment and s: position and its derivatives by s, frame, curvature vector, velocities, and with computeJacobian the Jacobians (current configuration only)
    virtual void ComputeCurveData(const CSystemData& cSystemData, Index segment, Real s, bool computeJacobian, CurveMarkerData& curveData, ConfigurationType configuration) const override;

    //! AUTO:  the segment of the curve of a curve marker that contains s
    virtual Index FindCurveSegment(Real s) const override;

    //! AUTO:  the active segment of a curve marker after a converged step: the segment that contains s if s has left segment by more than hysteresis, else segment; jumps is the number of segments passed
    virtual Index SwitchCurveSegment(Index segment, Real s, Real hysteresis, Index& jumps) const override;

    //! AUTO:  appends the ODE2 coordinates on which the curve of a curve marker at segment depends, in the order of the columns of its Jacobians; segment = -1: all coordinates of the curve
    virtual void GetCurveODE2Coordinates(const CSystemData& cSystemData, Index segment, ArrayIndex& ltgODE2) const override;

    //! AUTO:  the change of the curve at fixed segment and s with its coordinates: d(J_pos^T force)/dq and the velocity by the coordinates; zero on the cables and on ObjectANCFBeam, from the rotation of the nodes with sectionOffset on ObjectBeamGeometricallyExact
    virtual bool ComputeCurveJacobianDerivative(const CSystemData& cSystemData, Index segment, Real s, const Vector3D& force, ResizableMatrix& forceJacobian_q, ResizableMatrix& velocity_q) const override;

    //! AUTO:  true if the coordinates of a curve marker depend on the segment
    virtual bool CurveCoordinatesDependOnSegment() const override
    {
        return true;
    }

    //! AUTO:  the range of the curve parameter of a curve marker and its number of segments; periodic: a closed curve, of the period sEnd - sStart
    virtual void GetCurveRange(Real& sStart, Real& sEnd, Index& numberOfSegments, bool& periodic) const override
    {
        numberOfSegments = GetNumberOfSegments(); sStart = nodeParameters[0]; sEnd = nodeParameters[numberOfSegments]; periodic = parameters.closed;
    }

    //! AUTO:  the range of the curve parameter of a segment of a curve marker (#3699)
    virtual void GetCurveSegmentRange(Index segment, Real& sStart, Real& sEnd) const override
    {
        sStart = nodeParameters[segment]; sEnd = nodeParameters[segment + 1];
    }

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
