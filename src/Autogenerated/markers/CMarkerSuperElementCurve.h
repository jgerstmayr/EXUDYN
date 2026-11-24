/** ***********************************************************************************************
* @class        CMarkerSuperElementCurveParameters
* @brief        Parameter class for CMarkerSuperElementCurve
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-24  12:48:03 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CMARKERSUPERELEMENTCURVEPARAMETERS__H
#define CMARKERSUPERELEMENTCURVEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class CObjectSuperElement;
#include <vector>
#include "System/SuperElementMarkerInterface.h"
#include "Linalg/GeometryCurve.h" //the reference curve of the marker

//! AUTO: Parameters for class CMarkerSuperElementCurveParameters
class CMarkerSuperElementCurveParameters // AUTO:
{
public: // AUTO:
    Index bodyNumber;                             //!< AUTO: the superelement: ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM or ObjectGenericODE2
    Vector sampleParameters;                      //!< AUTO: the curve parameters of the samples, increasing; at least 2 samples, 3 for a closed curve
    ArrayIndex meshNodeNumbers;                   //!< AUTO: the mesh nodes of all samples, sample after sample
    ArrayIndex numberOfMeshNodes;                 //!< AUTO: the number of mesh nodes of each sample; empty: 1 for each sample
    Vector weightingFactors;                      //!< AUTO: the weights of the mesh nodes of all samples, as meshNodeNumbers, the weights of a sample summing up to 1; empty: equal weights
    bool closed;                                  //!< AUTO: true for a closed curve, which needs referenceSegments
    Vector3D director;                            //!< AUTO: a vector in the body frame whose part normal to the tangent is the normal of the frame
    Matrix referenceSegments;                     //!< AUTO: the segments of a reference curve in the body frame, as exudyn.curves writes them, through the reference positions of the samples at their parameters; the curve is then this reference curve plus the B-spline of the displacements of the samples; empty for the B-spline of the sample positions
    //! AUTO: default constructor with parameter initialization
    CMarkerSuperElementCurveParameters()
    {
        bodyNumber = EXUstd::InvalidIndex;
        sampleParameters = Vector();
        meshNodeNumbers = ArrayIndex();
        numberOfMeshNodes = ArrayIndex();
        weightingFactors = Vector();
        closed = false;
        director = Vector3D({0.,0.,1.});
        referenceSegments = Matrix();
    };
};


/** ***********************************************************************************************
* @class        CMarkerSuperElementCurve
* @brief        A curve through sample points embedded in a superelement (ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM, ObjectGenericODE2), curvature continuous: the cubic B-spline of the positions of the samples, each a weighted mean of mesh nodes as in MarkerSuperElementPosition, which deforms with the body, or a reference curve in the body frame plus the B-spline of the displacements of the samples. The marker is evaluated at a curve parameter s and a segment, one segment between two samples, as MarkerBeamCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, on the coordinates of the samples of the segment where the mesh nodes are nodes. Its user is ObjectJointCurve; mbs.GetMarkerCurveOutput evaluates it; FEMinterface.CurveSamples computes the samples of a curve.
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

//! AUTO: CMarkerSuperElementCurve
class CMarkerSuperElementCurve: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerSuperElementCurveParameters parameters; //! AUTO: contains all parameters for CMarkerSuperElementCurve
    mutable EGeometry::Curve referenceCurve;      //!< AUTO: the curve of referenceSegments, built at Assemble

public: // AUTO:
    mutable std::vector<ArrayIndex> sampleMeshNodes;    //!< the mesh nodes of each sample, at Assemble
    mutable std::vector<Vector> sampleWeights;    //!< the weights of the mesh nodes of each sample
    mutable std::vector<SuperElementMarkerInterface> sampleInterfaces;    //!< the interface of each sample, as MarkerSuperElementPosition
    mutable std::vector<Vector3D> sampleReferencePositions;    //!< the reference positions of the samples in the body frame
    mutable Real period = 0.;    //!< the period of the curve parameter of a closed curve, the length of the reference curve
    mutable std::vector<SuperElementMarkerInterface> segmentCoordinates;    //!< per segment the coordinates of its samples (frame, then their mesh nodes); no subset: all coordinates of the superelement
    mutable std::vector<std::vector<SuperElementMarkerInterface>> segmentSampleInterfaces;    //!< per segment with a subset, the interface of each sample of its map with the columns of the segment
    mutable bool coordinatesDependOnSegment = false;    //!< a segment has its own coordinates
    //! AUTO: default constructor with parameter initialization
    CMarkerSuperElementCurve()
    {
        referenceCurve = EGeometry::Curve();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerSuperElementCurveParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerSuperElementCurveParameters& GetParameters() const { return parameters; }

    //! AUTO:  Write (Reference) access to:the curve of referenceSegments, built at Assemble
    void SetReferenceCurve(const EGeometry::Curve& value) { referenceCurve = value; }
    //! AUTO:  Read (Reference) access to:the curve of referenceSegments, built at Assemble
    const EGeometry::Curve& GetReferenceCurve() const { return referenceCurve; }
    //! AUTO:  Read (Reference) access to:the curve of referenceSegments, built at Assemble
    EGeometry::Curve& GetReferenceCurve() { return referenceCurve; }

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

    //! AUTO:  operations done after Assemble(), after those of the objects (#3450)
    virtual void PostAssemble(const CSystemData& cSystemData) override;

    //! AUTO:  the curve of a curve marker at segment and s: position and its derivatives by s, frame, curvature vector, velocities, and with computeJacobian the Jacobians (current configuration only)
    virtual void ComputeCurveData(const CSystemData& cSystemData, Index segment, Real s, bool computeJacobian, CurveMarkerData& curveData, ConfigurationType configuration) const override;

    //! AUTO:  the segment of the curve of a curve marker that contains s
    virtual Index FindCurveSegment(Real s) const override;

    //! AUTO:  the active segment of a curve marker after a converged step: the segment that contains s if s has left segment by more than hysteresis, else segment; jumps is the number of segments passed
    virtual Index SwitchCurveSegment(Index segment, Real s, Real hysteresis, Index& jumps) const override;

    //! AUTO:  appends the ODE2 coordinates on which the curve of a curve marker at segment depends, in the order of the columns of its Jacobians; segment = -1: all coordinates of the curve
    virtual void GetCurveODE2Coordinates(const CSystemData& cSystemData, Index segment, ArrayIndex& ltgODE2) const override;

    //! AUTO:  true if the coordinates of a curve marker depend on the segment
    virtual bool CurveCoordinatesDependOnSegment() const override
    {
        return coordinatesDependOnSegment;
    }

    //! AUTO:  the range of the curve parameter of a curve marker and its number of segments; periodic: a closed curve, of the period sEnd - sStart
    virtual void GetCurveRange(Real& sStart, Real& sEnd, Index& numberOfSegments, bool& periodic) const override;

    //! AUTO:  the range of the curve parameter of a segment of a curve marker (#3699)
    virtual void GetCurveSegmentRange(Index segment, Real& sStart, Real& sEnd) const override;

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
