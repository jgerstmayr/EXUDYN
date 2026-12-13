/** ***********************************************************************************************
* @brief        the parts of ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D they share: the gap of
*               the segments of the cable against the circle, and the forces on the two markers (#3695)
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-25
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef CONTACTCIRCLECABLE2D__H
#define CONTACTCIRCLECABLE2D__H

#include "Linalg/Geometry.h"

namespace ContactCircleCable2D
{
	//! the gap of each segment of the cable, given by the points [x0,y0, x1,y1, ...] in vectorValue of marker 1, against
	//! the circle of marker 0 with its radius and offset; gap <= 0 means contact; referenceCoordinate the relative position
	//! [0..1] of the point of the segment closest to the circle center, x/yDirection the direction of the force on the cable
	template<Index maxNumberOfSegments>
	inline void ComputeGap(const MarkerDataStructure& markerData, Index numberOfSegments, Real circleRadius, Real offset,
		ConstSizeVector<maxNumberOfSegments>& gapPerSegment, ConstSizeVector<maxNumberOfSegments>& referenceCoordinatePerSegment,
		ConstSizeVector<maxNumberOfSegments>& xDirectionGap, ConstSizeVector<maxNumberOfSegments>& yDirectionGap)
	{
		const MarkerData& markerData0 = markerData.GetMarkerData(0); //the circle
		const MarkerData& markerData1 = markerData.GetMarkerData(1); //the points of the cable
		Vector2D circleCenter({ markerData0.position[0], markerData0.position[1] });
		Vector2D contactVector; //from the closest point to the circle center; the force on the cable acts against it

		gapPerSegment.SetNumberOfItems(numberOfSegments);
		referenceCoordinatePerSegment.SetNumberOfItems(numberOfSegments);
		xDirectionGap.SetNumberOfItems(numberOfSegments);
		yDirectionGap.SetNumberOfItems(numberOfSegments);
		for (Index i = 0; i < numberOfSegments; i++)
		{
			Vector2D p0({ markerData1.vectorValue[i * 2], markerData1.vectorValue[i * 2 + 1] });
			Vector2D p1({ markerData1.vectorValue[i * 2 + 2], markerData1.vectorValue[i * 2 + 3] });
			Real distance = EGeometry::ShortestDistanceEndPointsRelativePosition(p0, p1, circleCenter, referenceCoordinatePerSegment[i], contactVector);
			if (distance != 0.) { contactVector *= 1. / distance; }

			gapPerSegment[i] = distance - circleRadius - offset;
			xDirectionGap[i] = -contactVector[0];
			yDirectionGap[i] = -contactVector[1];
		}
	}

	//! the forces on the markers into ode2Lhs: forcePerPoint [fx0,fy0, fx1,fy1, ...] on the points of the cable (marker 1),
	//! the negative of forceSum and of torqueSum (about z, with the rotation Jacobian, if given) on the circle (marker 0)
	template<class TVector>
	inline void ApplyForces(const MarkerDataStructure& markerData, const TVector& forcePerPoint, Vector3D forceSum,
		const Vector3D* torqueSum, Vector& ode2Lhs)
	{
		const MarkerData& markerData0 = markerData.GetMarkerData(0);
		const MarkerData& markerData1 = markerData.GetMarkerData(1);
		const Index columns0 = markerData0.positionJacobian.NumberOfColumns();
		const Index columns1 = markerData1.jacobian.NumberOfColumns();
		if (columns1) //a ground has no coordinates
		{
			LinkedDataVector ldv1(ode2Lhs, columns0, columns1);
			EXUmath::MultMatrixTransposedVector(markerData1.jacobian, forcePerPoint, ldv1);
		}
		if (columns0)
		{
			LinkedDataVector ldv0(ode2Lhs, 0, columns0);
			forceSum *= -1;
			EXUmath::MultMatrixTransposedVector(markerData0.positionJacobian, forceSum, ldv0);
			if (torqueSum) { EXUmath::MultMatrixTransposedVectorAdd(markerData0.rotationJacobian, -1. * (*torqueSum), ldv0); }
		}
	}
}

#endif
