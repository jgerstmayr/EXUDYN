/** ***********************************************************************************************
* @brief        the contact of two curves (ObjectContactCurveCurve) and the closest points of curves, for the contacts
*               on curve markers
* @details      Details:
*               - CurveContactPair: the closest points, the gap, the crossing angle and the forces of the point and
*                 the line contact of two tubes
*               - ClosestCurvePoint, ClosestPointsOfCurves: local Newton iterations on the curves of curve markers
*                 (internals/curves.md sections 6, 7)
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-23
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef CURVECONTACT__H
#define CURVECONTACT__H

#include "Main/MarkerData.h"

//! the contact of two tubes at a time: the closest points of the two curves with the curve data there, and the points
//! of the line contact on curve 0 with their projections on curve 1
class CurveContactPair
{
public:
	static constexpr Index maxLinePoints = 32; //!< the largest number of integration points of the line contact

	Index segment[2];			//!< the segments of the closest points
	Real s[2];					//!< the curve parameters of the closest points
	CurveMarkerData curve[2];	//!< the curves at the closest points
	Real distance;				//!< the distance of the closest points
	Real gap;					//!< distance - radius0 - radius1
	Vector3D normal;			//!< from curve 0 to curve 1 at the closest points
	Vector3D contactPoint;		//!< the middle of the gap
	Real angle;					//!< the crossing angle of the tangents, in [0, pi/2]
	Real weightLine;			//!< the weight of the line contact, 1 - that of the point contact
	bool converged;				//!< the iteration of the closest points converged
	Vector3D deltaV;			//!< the velocity of tube 1 relative to tube 0 at the contact point
	Vector3D forcePoint;		//!< the force of the point contact on curve 0, weighted

	Index numberOfLinePoints;	//!< the points of the line contact, 0 if it does not act
	Real lineS0[maxLinePoints];	//!< the curve parameters of the points on curve 0
	Real lineS1[maxLinePoints];	//!< their projections on curve 1
	Vector3D lineForce[maxLinePoints];		//!< the forces on curve 0, weighted, integrated
	Vector3D lineNormal[maxLinePoints];		//!< from curve 0 to curve 1
	Vector3D linePoint[maxLinePoints];		//!< the contact points, the middle of the gaps
	CurveMarkerData lineCurve0[maxLinePoints];	//!< curve 0 at the points
	CurveMarkerData lineCurve1[maxLinePoints];	//!< curve 1 at the projections

	Vector3D force;				//!< the sum of the forces on curve 0
};

#endif
