/** ***********************************************************************************************
* @brief        the closest points of the curves of curve markers by local Newton iterations, for the contacts on
*               curves (ObjectContactSphereCurve, ObjectContactCurveCurve)
* @details      Details:
*               - ClosestCurvePoint: the point of a curve closest to a point
*               - ClosestPointsOfCurves: the closest points of two curves
*               - ClosestCurvePointToCircle: the point of a curve closest to a circle
*               on the given segment (continued beyond its ends), or on the segment that contains the parameter in
*               each iteration (internals/curves.md section 6)
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-23
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef CURVECONTACTFUNCTIONS__H
#define CURVECONTACTFUNCTIONS__H

#include "Main/CSystemData.h"

namespace CurveContact {

	const Index maxIterations = 30; //!< the iterations of the closest points

	//! the tolerance and the smallest step limit of the parameter of a curve marker: relative to its length and to a mean segment
	inline void CurveTolerances(const CMarker& curveMarker, Real& tolerance, Real& minimumLimit, Real& sStart, Real& sEnd, bool& periodic)
	{
		Index numberOfSegments;
		curveMarker.GetCurveRange(sStart, sEnd, numberOfSegments, periodic);
		tolerance = 1e-13 * (sEnd - sStart);
		minimumLimit = 1e-3 * (sEnd - sStart) / (Real)numberOfSegments;
	}

	//! the closest point of the curve of curveMarker to point: a Newton iteration on (r(s) - point) . r'(s) = 0 from s,
	//! on segment, or with switchSegments on the segment that contains s in each iteration; the step limited to the
	//! distance of point from the curve, downhill by that limit where the second derivative of the squared distance is
	//! not positive; s within an open curve; false if it did not converge
	inline bool ClosestCurvePoint(const CSystemData& cSystemData, const CMarker& curveMarker, const Vector3D& point, Index& segment,
		Real& s, bool switchSegments, ConfigurationType configuration)
	{
		Real tolerance, minimumLimit, sStart, sEnd;
		bool periodic;
		CurveTolerances(curveMarker, tolerance, minimumLimit, sStart, sEnd, periodic);
		CurveMarkerData curve;
		for (Index it = 0; it < maxIterations; it++)
		{
			if (switchSegments) { segment = curveMarker.FindCurveSegment(s); }
			curveMarker.ComputeCurveData(cSystemData, segment, s, false, curve, configuration);
			const Vector3D d = curve.position[0] - point;
			const Real g1 = curve.position[1] * d;
			const Real g2 = curve.position[2] * d + curve.position[1] * curve.position[1];
			const Real tangentNorm = curve.position[1].GetL2Norm();
			if (tangentNorm == 0.) { return false; }
			const Real limit = EXUstd::Maximum(d.GetL2Norm(), minimumLimit) / tangentNorm;
			Real step = (g2 > 0.) ? -g1 / g2 : -EXUstd::SignReal(g1) * limit;
			if (fabs(step) > limit) { step = EXUstd::SignReal(step) * limit; }
			Real sNew = s + step;
			if (!periodic) { sNew = EXUstd::Maximum(sStart, EXUstd::Minimum(sEnd, sNew)); }
			const bool converged = fabs(sNew - s) <= tolerance;
			s = sNew;
			if (converged)
			{
				if (switchSegments) { segment = curveMarker.FindCurveSegment(s); }
				return true;
			}
		}
		if (switchSegments) { segment = curveMarker.FindCurveSegment(s); }
		return false;
	}

	//! the closest points of the curves of marker0 and marker1, a Newton iteration on the gradient of the squared
	//! distance from s[0], s[1], on segment[0], segment[1] or with switchSegments on the segments that contain them;
	//! each step limited to the distance of the curves; where the Hessian is not positive definite, s[0] is kept and
	//! s[1] goes to the point of curve 1 closest to curve 0 there (unique = false: parallel curves, a ring about an
	//! axis); the parameters within open curves: a parameter at the end of its curve whose step points outwards stays
	//! there and the other one takes the Newton step of its own (the closest point to an end, #3683); false if it did
	//! not converge
	inline bool ClosestPointsOfCurves(const CSystemData& cSystemData, const CMarker& marker0, const CMarker& marker1,
		Index segment[2], Real s[2], bool switchSegments, ConfigurationType configuration, bool& unique)
	{
		const CMarker* markers[2] = { &marker0, &marker1 };
		Real tolerance[2], minimumLimit[2], sStart[2], sEnd[2];
		bool periodic[2];
		for (Index k = 0; k < 2; k++) { CurveTolerances(*markers[k], tolerance[k], minimumLimit[k], sStart[k], sEnd[k], periodic[k]); }

		CurveMarkerData curve[2];
		unique = true;
		for (Index it = 0; it < maxIterations; it++)
		{
			for (Index k = 0; k < 2; k++)
			{
				if (switchSegments) { segment[k] = markers[k]->FindCurveSegment(s[k]); }
				markers[k]->ComputeCurveData(cSystemData, segment[k], s[k], false, curve[k], configuration);
			}
			const Vector3D d = curve[1].position[0] - curve[0].position[0];
			const Vector3D& t0 = curve[0].position[1];
			const Vector3D& t1 = curve[1].position[1];
			const Real g[2] = { -(d * t0), d * t1 }; //the gradient of |d|^2/2
			const Real h00 = t0 * t0 - d * curve[0].position[2];
			const Real h11 = t1 * t1 + d * curve[1].position[2];
			const Real h01 = -(t0 * t1);
			const Real det = h00 * h11 - h01 * h01;
			Real limit[2];
			for (Index k = 0; k < 2; k++)
			{
				const Real tangentNorm = curve[k].position[1].GetL2Norm();
				if (tangentNorm == 0.) { return false; }
				limit[k] = EXUstd::Maximum(d.GetL2Norm(), minimumLimit[k]) / tangentNorm;
			}

			Real step[2];
			unique = h00 > 0. && h11 > 0. && det > 1e-10 * h00 * h11;
			if (unique)
			{
				step[0] = -(h11 * g[0] - h01 * g[1]) / det;
				step[1] = -(-h01 * g[0] + h00 * g[1]) / det;
			}
			else
			{
				step[0] = 0.;
				step[1] = (h11 > 0.) ? -g[1] / h11 : -EXUstd::SignReal(g[1]) * limit[1];
			}
			//a parameter at the end of an open curve that would leave it: fixed there, the other one by its own Newton step
			const Real hkk[2] = { h00, h11 };
			for (Index k = 0; k < 2; k++)
			{
				const bool atEnd = !periodic[k] && ((s[k] <= sStart[k] && step[k] < 0.) || (s[k] >= sEnd[k] && step[k] > 0.));
				if (atEnd)
				{
					const Index j = 1 - k;
					step[k] = 0.;
					step[j] = (hkk[j] > 0.) ? -g[j] / hkk[j] : -EXUstd::SignReal(g[j]) * limit[j];
					if (!periodic[j] && ((s[j] <= sStart[j] && step[j] < 0.) || (s[j] >= sEnd[j] && step[j] > 0.))) { step[j] = 0.; }
					break;
				}
			}
			bool converged = true;
			for (Index k = 0; k < 2; k++)
			{
				if (fabs(step[k]) > limit[k]) { step[k] = EXUstd::SignReal(step[k]) * limit[k]; }
				Real sNew = s[k] + step[k];
				if (!periodic[k]) { sNew = EXUstd::Maximum(sStart[k], EXUstd::Minimum(sEnd[k], sNew)); }
				if (fabs(sNew - s[k]) > tolerance[k]) { converged = false; }
				s[k] = sNew;
			}
			if (converged)
			{
				if (switchSegments) { for (Index k = 0; k < 2; k++) { segment[k] = markers[k]->FindCurveSegment(s[k]); } }
				return true;
			}
		}
		if (switchSegments) { for (Index k = 0; k < 2; k++) { segment[k] = markers[k]->FindCurveSegment(s[k]); } }
		return false;
	}


	//! the point of the circle with center, unit axis and radius closest to point p, and the derivative of it by p
	//! applied to a vector v: C v = R/|q| (P v - (u . v) u), q = P (p - center), u = q/|q|, P the projection normal to
	//! the axis; false if p is on the axis, where every point of the circle is closest
	inline bool CirclePoint(const Vector3D& center, const Vector3D& axis, Real radius, const Vector3D& p, Vector3D& c, Vector3D& u, Real& qNorm)
	{
		Vector3D q = p - center;
		q -= (q * axis) * axis;
		qNorm = q.GetL2Norm();
		if (!(qNorm > 0.)) { return false; }
		u = (1. / qNorm) * q;
		c = center + radius * u;
		return true;
	}

	//! the point of the curve of curveMarker closest to the circle with center, unit axis and radius: a Newton
	//! iteration on g(s) = (r(s) - c(r(s))) . r'(s) = 0, c(p) the point of the circle closest to p, from s, on segment
	//! or with switchSegments on the segment that contains s in each iteration; g'(s) = (r' - C r') . r' + (r - c) . r'',
	//! C the derivative of c by p; the step limited as in ClosestCurvePoint; false if it did not converge
	inline bool ClosestCurvePointToCircle(const CSystemData& cSystemData, const CMarker& curveMarker, const Vector3D& center,
		const Vector3D& axis, Real radius, Index& segment, Real& s, bool switchSegments, ConfigurationType configuration)
	{
		Real tolerance, minimumLimit, sStart, sEnd;
		bool periodic;
		CurveTolerances(curveMarker, tolerance, minimumLimit, sStart, sEnd, periodic);
		CurveMarkerData curve;
		for (Index it = 0; it < maxIterations; it++)
		{
			if (switchSegments) { segment = curveMarker.FindCurveSegment(s); }
			curveMarker.ComputeCurveData(cSystemData, segment, s, false, curve, configuration);
			const Vector3D& r1 = curve.position[1];
			Vector3D c, u;
			Real qNorm;
			if (!CirclePoint(center, axis, radius, curve.position[0], c, u, qNorm)) { return false; }
			const Vector3D d = curve.position[0] - c;
			const Vector3D Pr1 = r1 - (r1 * axis) * axis;
			const Vector3D Cr1 = (radius / qNorm) * (Pr1 - (u * r1) * u);
			const Real g1 = r1 * d;
			const Real g2 = (r1 - Cr1) * r1 + curve.position[2] * d;
			const Real tangentNorm = r1.GetL2Norm();
			if (tangentNorm == 0.) { return false; }
			const Real limit = EXUstd::Maximum(d.GetL2Norm(), minimumLimit) / tangentNorm;
			Real step = (g2 > 0.) ? -g1 / g2 : -EXUstd::SignReal(g1) * limit;
			if (fabs(step) > limit) { step = EXUstd::SignReal(step) * limit; }
			Real sNew = s + step;
			if (!periodic) { sNew = EXUstd::Maximum(sStart, EXUstd::Minimum(sEnd, sNew)); }
			const bool converged = fabs(sNew - s) <= tolerance;
			s = sNew;
			if (converged)
			{
				if (switchSegments) { segment = curveMarker.FindCurveSegment(s); }
				return true;
			}
		}
		if (switchSegments) { segment = curveMarker.FindCurveSegment(s); }
		return false;
	}

} //namespace CurveContact

#endif
