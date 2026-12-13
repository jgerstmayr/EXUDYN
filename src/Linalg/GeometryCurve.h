/** ***********************************************************************************************
* @brief		A curve in 3D of polynomial and screw segments: position, frame and their derivatives by the curve
*				parameter, boxes, the closest point, the switch of the active segment
* @details		Details:
*				- internals: docs/dev/internals/curves.md, sections 2 and 3
*				- a curve is a sequence of segments, segment i on the parameter range [sStart_i, sStart_i + length_i],
*				  starting at s = 0; given by a matrix with one row per segment, [type, length, data...]:
*				  type 3 or 5: a cubic or quintic polynomial in Bernstein form, the n+1 control points of the position
*				  (3 values each) and then the n+1 control points of the director; type 1: a screw segment, the
*				  position p0 (3), the rotation matrix R0 (9, by rows) of its frame at the start, and the curvature
*				  vector omega (3) in that frame: R(s) = R0 exp(s omega~), the position with the tangent R(s) e_x
*				  (unit speed); a line for omega = 0, a circular arc for omega normal to e_x, a helix otherwise
*				- the frame R = [t, n, b]: t the unit tangent, n the unit part of the director normal to t, b = t x n;
*				  the curvature vector kappa with R' = kappa~ R and its derivative by s; for a screw segment the frame
*				  is R(s) and kappa = R(s) omega is constant
*				- a segment is evaluated at any s, also beyond its ends: the polynomial and the screw are continued;
*				  the director must not be parallel to the tangent
*				- the user (a joint, a contact) keeps the segment as a state and switches it after the Newton iteration
*				  with SwitchSegment, never inside it (internals/curves.md section 5)
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-11-22
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef GEOMETRYCURVE__H
#define GEOMETRYCURVE__H

#include <vector>
#include "Linalg/BasicLinalg.h"
#include "Linalg/RigidBodyMath.h"

namespace EGeometry {

	enum class CurveSegmentType { Screw = 1, Cubic = 3, Quintic = 5 };

	//! the curve at one parameter s
	class CurvePoint
	{
	public:
		Vector3D position[4];	//!< r and its derivatives r', r'', r''' by s
		Matrix3D frame;			//!< the columns t, n, b
		Vector3D frame_s[3];	//!< the derivatives of t, n, b by s
		Vector3D curvature;		//!< kappa, with R' = kappa~ R
		Vector3D curvature_s;	//!< the derivative of kappa by s
	};

	//! one segment of a curve
	class CurveSegment
	{
	public:
		CurveSegmentType type = CurveSegmentType::Cubic;
		Real sStart = 0.;			//!< the curve parameter at the start
		Real length = 0.;			//!< the range of the curve parameter
		Index degree = 3;			//!< of a polynomial segment
		Vector3D controlPoints[6];	//!< the Bernstein control points of the position (polynomial)
		Vector3D position[6];		//!< the coefficients of the position in powers of u = (s - sStart)/length (polynomial)
		Vector3D director[6];		//!< the coefficients of the director in powers of u (polynomial)
		Vector3D p0;				//!< screw: the position at the start
		Matrix3D R0;				//!< screw: the frame at the start
		Vector3D omega;				//!< screw: the curvature vector in the frame
	};

	class Curve
	{
	protected:
		std::vector<CurveSegment> segments;

	public:

		//! a unit vector u = a/|a| and its derivatives u', u'' from a, a', a''
		static void Normalize(const Vector3D& a, const Vector3D& a1, const Vector3D& a2, Vector3D& u, Vector3D& u1, Vector3D& u2)
		{
			Real rho = a.GetL2Norm();
			u = (1. / rho) * a;
			Real rho1 = u * a1;
			u1 = (1. / rho) * (a1 - rho1 * u);
			Real rho2 = u1 * a1 + u * a2;
			u2 = (1. / rho) * (a2 - (2. * rho1) * u1 - rho2 * u);
		}

		//! the polynomial with the coefficients c in powers of u and its derivatives by u up to the third
		static void EvaluatePolynomial(const Vector3D* c, Index degree, Real u, Vector3D* values, Index numberOfDerivatives)
		{
			for (Index m = 0; m <= numberOfDerivatives; m++)
			{
				Vector3D v({ 0., 0., 0. });
				for (Index k = degree; k >= m; k--) //Horner
				{
					Real factor = 1.;
					for (Index i = 0; i < m; i++) { factor *= (Real)(k - i); }
					v = u * v + factor * c[k];
				}
				values[m] = v;
			}
		}

		//! the integral of exp(sigma omega~) e_x over [0, s], the position of a screw segment in its frame
		static Vector3D ScrewPosition(const Vector3D& omega, Real s)
		{
			const Vector3D ex({ 1., 0., 0. });
			Real w2 = omega * omega;
			Real theta2 = w2 * s * s;
			Real c1, c2; //(1 - cos(theta))/|omega|^2, (s - sin(theta)/|omega|)/|omega|^2
			if (theta2 < 1e-6) //series, to the rounding for theta < 1e-3
			{
				c1 = s * s * (0.5 - theta2 / 24. + theta2 * theta2 / 720.);
				c2 = s * s * s * (1. / 6. - theta2 / 120. + theta2 * theta2 / 5040.);
			}
			else
			{
				Real w = sqrt(w2);
				Real theta = w * s;
				c1 = (1. - EM::Cos(theta)) / w2;
				c2 = (s - EM::Sin(theta) / w) / w2;
			}
			Vector3D wx = omega.CrossProduct(ex);
			return s * ex + c1 * wx + c2 * omega.CrossProduct(wx);
		}

	public:
		//! the curve of a matrix with one row per segment (see the file header); returns an empty string or the reason
		//! why the data is refused
		template<class TMatrix>
		STDstring Initialize(const TMatrix& data)
		{
			segments.clear();
			Real sStart = 0.;
			for (Index i = 0; i < data.NumberOfRows(); i++)
			{
				const STDstring row = "segment " + EXUstd::ToString(i) + ": ";
				CurveSegment segment;
				Index type = (Index)data(i, 0);
				if ((Real)type != data(i, 0) || (type != 1 && type != 3 && type != 5))
				{
					return row + "the type (column 0) must be 1 (screw), 3 (cubic) or 5 (quintic), not " + EXUstd::ToString(data(i, 0));
				}
				segment.type = (CurveSegmentType)type;
				segment.sStart = sStart;
				segment.length = data(i, 1);
				if (!(segment.length > 0.)) { return row + "the length (column 1) must be positive"; }
				Index needed = (type == 1) ? 2 + 15 : 2 + 6 * (type + 1);
				if (data.NumberOfColumns() < needed)
				{
					return row + "needs " + EXUstd::ToString(needed) + " columns, the matrix has " + EXUstd::ToString(data.NumberOfColumns());
				}
				for (Index j = needed; j < data.NumberOfColumns(); j++)
				{
					if (data(i, j) != 0.) { return row + "the columns after " + EXUstd::ToString(needed - 1) + " must be 0"; }
				}
				if (type == 1)
				{
					for (Index k = 0; k < 3; k++)
					{
						segment.p0[k] = data(i, 2 + k);
						segment.omega[k] = data(i, 14 + k);
						for (Index l = 0; l < 3; l++) { segment.R0(k, l) = data(i, 5 + 3 * k + l); }
					}
					Matrix3D error = segment.R0.GetTransposed() * segment.R0 - EXUmath::unitMatrix3D;
					Real maxError = 0.;
					for (Index k = 0; k < 9; k++) { maxError = EXUstd::Maximum(maxError, fabs(error.GetDataPointer()[k])); }
					if (maxError > 1e-10 || segment.R0.GetDeterminant() < 0.)
					{
						return row + "the frame R0 (columns 5 to 13) must be a rotation matrix";
					}
				}
				else
				{
					Index n = type;
					Vector3D controlPoints[6], directorPoints[6];
					for (Index j = 0; j <= n; j++)
					{
						for (Index k = 0; k < 3; k++)
						{
							controlPoints[j][k] = data(i, 2 + 3 * j + k);
							directorPoints[j][k] = data(i, 2 + 3 * (n + 1) + 3 * j + k);
						}
					}
					segment = PolynomialSegment(controlPoints, directorPoints, n, sStart, segment.length);
				}
				segments.push_back(segment);
				sStart += segment.length;
			}
			if (segments.size() == 0) { return "the curve needs at least one segment"; }
			return "";
		}

		static Real Binomial(Index n, Index k)
		{
			Real value = 1.;
			for (Index i = 1; i <= k; i++) { value = value * (Real)(n - k + i) / (Real)i; }
			return value;
		}

		Index NumberOfSegments() const { return (Index)segments.size(); }
		const CurveSegment& GetSegment(Index segment) const { return segments[segment]; }
		//! the curve parameter at the start and at the end of a segment
		Real SegmentStart(Index segment) const { return segments[segment].sStart; }
		Real SegmentEnd(Index segment) const { return segments[segment].sStart + segments[segment].length; }
		//! the parameter at the end of the curve
		Real Length() const { return SegmentEnd(NumberOfSegments() - 1); }

		//! the segment that contains s; the first or the last for s outside the curve
		Index FindSegment(Real s) const
		{
			Index low = 0, high = NumberOfSegments() - 1;
			while (low < high)
			{
				Index mid = (low + high + 1) / 2;
				if (s >= segments[mid].sStart) { low = mid; }
				else { high = mid - 1; }
			}
			return low;
		}

		//! the active segment after a converged step: the segment that contains s, if s has left the segment
		//! current by more than hysteresis, else current; jumps is the number of segments passed
		Index SwitchSegment(Index current, Real s, Real hysteresis, Index& jumps) const
		{
			jumps = 0;
			bool atStart = current == 0, atEnd = current == NumberOfSegments() - 1;
			if ((s < SegmentStart(current) - hysteresis && !atStart) || (s > SegmentEnd(current) + hysteresis && !atEnd))
			{
				Index next = FindSegment(s);
				jumps = abs(next - current);
				return next;
			}
			return current;
		}

		//! the position, the frame and their derivatives of segment at s, also beyond the ends of the segment;
		//! false where the director is parallel to the tangent: then the frame is any basis with the tangent and
		//! the curvature is 0
		bool Evaluate(Index segmentIndex, Real s, CurvePoint& point) const
		{
			return EvaluateSegment(segments[segmentIndex], s, point);
		}

		//! the weights of the points i-2, ..., i+3 in the 4 Bernstein control points of segment i of the cubic B-spline
		//! with the knots at the parameters of the points, whose control points are the local quasi-interpolant
		//! c_m = a p_(m-1) + (1-a-g) p_m + g p_(m+1), a = -h_m^2/(3 h_(m-1) (h_(m-1)+h_m)), g = -h_(m-1)^2/(3 h_m (h_(m-1)+h_m)),
		//! which reproduces cubic polynomials; the Bernstein points from the control points by knot insertion;
		//! parameters: the 8 parameters of the points i-3, ..., i+4, increasing
		static void BSplineSegmentWeights(const Real* parameters, Real weights[4][6])
		{
			auto T = [&](Index a) { return parameters[a + 1]; }; //a = 0 for the point i-2
			Real D[5]; //the spacings of the points i-2+j and i-1+j; D[2] is the segment
			for (Index j = 0; j < 5; j++) { D[j] = T(j + 1) - T(j); }
			//the Bernstein points by the control points c_(i-1), ..., c_(i+2)
			Real K[4][4];
			Real S = D[1] + D[2] + D[3];
			Real P1[4] = { 0., (D[2] + D[3]) / S, D[1] / S, 0. };
			Real P2[4] = { 0., D[3] / S, (D[1] + D[2]) / S, 0. };
			Real Q2[4] = { D[2] / (D[0] + D[1] + D[2]), (D[0] + D[1]) / (D[0] + D[1] + D[2]), 0., 0. };
			Real Q1[4] = { 0., 0., (D[3] + D[4]) / (D[2] + D[3] + D[4]), D[2] / (D[2] + D[3] + D[4]) };
			for (Index m = 0; m < 4; m++)
			{
				K[0][m] = (D[2] * Q2[m] + D[1] * P1[m]) / (D[1] + D[2]);
				K[1][m] = P1[m];
				K[2][m] = P2[m];
				K[3][m] = (D[3] * P2[m] + D[2] * Q1[m]) / (D[2] + D[3]);
			}
			for (Index l = 0; l < 4; l++) { for (Index a = 0; a < 6; a++) { weights[l][a] = 0.; } }
			for (Index m = 0; m < 4; m++) //the control point c_(i-1+m), of the points a = m, m+1, m+2
			{
				Real ha = T(m + 1) - T(m), hb = T(m + 2) - T(m + 1);
				Real a = -hb * hb / (3. * ha * (ha + hb));
				Real g = -ha * ha / (3. * hb * (ha + hb));
				for (Index l = 0; l < 4; l++)
				{
					weights[l][m] += K[l][m] * a;
					weights[l][m + 1] += K[l][m] * (1. - a - g);
					weights[l][m + 2] += K[l][m] * g;
				}
			}
		}

		//! a polynomial segment of degree 3 or 5 from the Bernstein control points of the position and of the director
		static CurveSegment PolynomialSegment(const Vector3D* controlPoints, const Vector3D* directorPoints, Index degree, Real sStart, Real length)
		{
			CurveSegment segment;
			segment.type = (degree == 5) ? CurveSegmentType::Quintic : CurveSegmentType::Cubic;
			segment.degree = degree;
			segment.sStart = sStart;
			segment.length = length;
			for (Index j = 0; j <= degree; j++) { segment.controlPoints[j] = controlPoints[j]; }
			//the power basis: a_k = C(n,k) sum_j (-1)^(k-j) C(k,j) P_j
			for (Index k = 0; k <= degree; k++)
			{
				Vector3D a({ 0., 0., 0. }), d({ 0., 0., 0. });
				for (Index j = 0; j <= k; j++)
				{
					Real factor = Binomial(k, j) * (((k - j) % 2 == 0) ? 1. : -1.);
					a += factor * controlPoints[j];
					d += factor * directorPoints[j];
				}
				segment.position[k] = Binomial(degree, k) * a;
				segment.director[k] = Binomial(degree, k) * d;
			}
			return segment;
		}

		//! the frame [t, n, b] of the tangent and the part of the director normal to it, its derivatives by s, the
		//! curvature vector and its derivative, from the derivatives r, r', r'', r''' in point.position and the director
		//! d, d', d''; false where the director is parallel to the tangent: then any basis with the tangent, curvature 0
		static bool EvaluateFrame(const Vector3D* d, CurvePoint& point)
		{
			const Vector3D* r = point.position;
			Vector3D* e1 = point.frame_s;
			Vector3D t, t1, t2;
			Normalize(r[1], r[2], r[3], t, t1, t2);
			//m = d - (d.t) t, the part of the director normal to the tangent
			Real dt = d[0] * t;
			Real dt1 = d[1] * t + d[0] * t1;
			Real dt2 = d[2] * t + 2. * (d[1] * t1) + d[0] * t2;
			Vector3D m = d[0] - dt * t;
			Vector3D m1 = d[1] - dt1 * t - dt * t1;
			Vector3D m2 = d[2] - dt2 * t - 2. * dt1 * t1 - dt * t2;
			if (!(m.GetL2Norm() > 1e-12 * d[0].GetL2Norm())) //no frame: a basis normal to t, without derivatives
			{
				Vector3D normal1, normal2;
				EXUmath::ComputeOrthogonalBasisVectors(t, normal1, normal2, true);
				point.frame.SetColumnVector(0, t);
				point.frame.SetColumnVector(1, normal1);
				point.frame.SetColumnVector(2, normal2);
				e1[0] = t1; e1[1] = Vector3D({ 0., 0., 0. }); e1[2] = Vector3D({ 0., 0., 0. });
				point.curvature = Vector3D({ 0., 0., 0. });
				point.curvature_s = Vector3D({ 0., 0., 0. });
				return false;
			}
			Vector3D n, n1, n2;
			Normalize(m, m1, m2, n, n1, n2);
			Vector3D b = t.CrossProduct(n);
			Vector3D b1 = t1.CrossProduct(n) + t.CrossProduct(n1);
			Vector3D b2 = t2.CrossProduct(n) + 2. * t1.CrossProduct(n1) + t.CrossProduct(n2);
			point.frame.SetColumnVector(0, t);
			point.frame.SetColumnVector(1, n);
			point.frame.SetColumnVector(2, b);
			e1[0] = t1; e1[1] = n1; e1[2] = b1;
			//kappa = 1/2 sum e_i x e_i', exact for an orthonormal frame; kappa' = 1/2 sum e_i x e_i''
			point.curvature = 0.5 * (t.CrossProduct(t1) + n.CrossProduct(n1) + b.CrossProduct(b1));
			point.curvature_s = 0.5 * (t.CrossProduct(t2) + n.CrossProduct(n2) + b.CrossProduct(b2));
			return true;
		}

		//! the position, the frame and their derivatives of a segment at s, as Evaluate
		static bool EvaluateSegment(const CurveSegment& segment, Real s, CurvePoint& point)
		{
			Vector3D* r = point.position;
			Vector3D* e1 = point.frame_s;
			if (segment.type == CurveSegmentType::Screw)
			{
				Real sLocal = s - segment.sStart;
				Matrix3D R = segment.R0 * EXUlie::ExpSO3(sLocal * segment.omega);
				point.frame = R;
				point.curvature = R * segment.omega;
				point.curvature_s = Vector3D({ 0., 0., 0. });
				const Vector3D& kappa = point.curvature;
				r[0] = segment.p0 + segment.R0 * ScrewPosition(segment.omega, sLocal);
				r[1] = R.GetColumnVector<3>(0);
				r[2] = kappa.CrossProduct(r[1]);
				r[3] = kappa.CrossProduct(r[2]);
				for (Index i = 0; i < 3; i++) { e1[i] = kappa.CrossProduct(R.GetColumnVector<3>(i)); }
				return true;
			}
			Real u = (s - segment.sStart) / segment.length;
			Real scale = 1. / segment.length;
			Vector3D d[3];
			EvaluatePolynomial(segment.position, segment.degree, u, r, 3);
			EvaluatePolynomial(segment.director, segment.degree, u, d, 2);
			r[1] *= scale; r[2] *= scale * scale; r[3] *= scale * scale * scale;
			d[1] *= scale; d[2] *= scale * scale;

			return EvaluateFrame(d, point);
		}

		//! the position of segment at s, without the frame
		Vector3D Position(Index segmentIndex, Real s) const
		{
			const CurveSegment& segment = segments[segmentIndex];
			if (segment.type == CurveSegmentType::Screw)
			{
				return segment.p0 + segment.R0 * ScrewPosition(segment.omega, s - segment.sStart);
			}
			Vector3D r;
			EvaluatePolynomial(segment.position, segment.degree, (s - segment.sStart) / segment.length, &r, 0);
			return r;
		}

		//! an axis-aligned box that contains the segment on its range: the box of the Bernstein control points of a
		//! polynomial (their convex hull contains it), the cube of half size length/2 about the middle of a screw
		//! segment, whose points are not farther from the middle than that along the curve
		void BoundingBox(Index segmentIndex, Vector3D& pMin, Vector3D& pMax) const
		{
			const CurveSegment& segment = segments[segmentIndex];
			if (segment.type == CurveSegmentType::Screw)
			{
				Vector3D center = Position(segmentIndex, segment.sStart + 0.5 * segment.length);
				Vector3D half({ 0.5 * segment.length, 0.5 * segment.length, 0.5 * segment.length });
				pMin = center - half;
				pMax = center + half;
				return;
			}
			pMin = segment.controlPoints[0];
			pMax = segment.controlPoints[0];
			for (Index j = 1; j <= segment.degree; j++)
			{
				for (Index k = 0; k < 3; k++)
				{
					pMin[k] = EXUstd::Minimum(pMin[k], segment.controlPoints[j][k]);
					pMax[k] = EXUstd::Maximum(pMax[k], segment.controlPoints[j][k]);
				}
			}
		}

		//! the largest difference of the derivative of order derivative (0 to 3: position, tangent derivative, ...)
		//! of the position by s at the joint of segment and segment+1, for the check of the continuity
		Real JointJump(Index segmentIndex, Index derivative) const
		{
			CurvePoint end, start;
			Evaluate(segmentIndex, SegmentEnd(segmentIndex), end);
			Evaluate(segmentIndex + 1, SegmentStart(segmentIndex + 1), start);
			return (end.position[derivative] - start.position[derivative]).GetL2Norm();
		}

		//! the closest point of the curve to the point x: started at segment and s (the result of the last step),
		//! a Newton iteration on (r - x).r' = 0 with the step limited to a quarter of the segment, continued into
		//! the neighbouring segment, stopped at the ends of the curve; if the iteration fails - the second
		//! derivative of the squared distance not positive, no convergence in maxIterations - it starts again from
		//! the closest of samplesPerSegment points of the segment and its neighbours; returns the number of
		//! iterations, or -1 if it did not converge
		Index ClosestPoint(const Vector3D& x, Index& segmentIndex, Real& s, Real tolerance = 1e-12, Index maxIterations = 20,
			Index samplesPerSegment = 8) const
		{
			Index iterations = ClosestPointNewton(x, segmentIndex, s, tolerance, maxIterations);
			if (iterations >= 0) { return iterations; }
			//the fallback: the closest sample of the segment and its neighbours
			Index first = EXUstd::Maximum((Index)0, segmentIndex - 1);
			Index last = EXUstd::Minimum(NumberOfSegments() - 1, segmentIndex + 1);
			Real best = EXUstd::MAXREAL;
			for (Index i = first; i <= last; i++)
			{
				for (Index j = 0; j <= samplesPerSegment; j++)
				{
					Real sj = SegmentStart(i) + (Real)j / (Real)samplesPerSegment * segments[i].length;
					Real distance = (Position(i, sj) - x).GetL2NormSquared();
					if (distance < best) { best = distance; segmentIndex = i; s = sj; }
				}
			}
			iterations = ClosestPointNewton(x, segmentIndex, s, tolerance, maxIterations);
			return iterations >= 0 ? iterations + maxIterations : -1;
		}

	protected:
		Index ClosestPointNewton(const Vector3D& x, Index& segmentIndex, Real& s, Real tolerance, Index maxIterations) const
		{
			CurvePoint p;
			for (Index it = 1; it <= maxIterations; it++)
			{
				Evaluate(segmentIndex, s, p);
				Vector3D difference = p.position[0] - x;
				Real g = difference * p.position[1];
				Real h = p.position[1] * p.position[1] + difference * p.position[2];
				if (!(h > 0.)) { return -1; }
				Real step = -g / h;
				Real maxStep = 0.25 * segments[segmentIndex].length;
				step = EXUstd::Minimum(maxStep, EXUstd::Maximum(-maxStep, step));
				s += step;
				//continued in the neighbouring segment, stopped at the ends of the curve
				if (s < SegmentStart(segmentIndex))
				{
					if (segmentIndex == 0) { s = 0.; if (g > 0.) { return it; } }
					else { segmentIndex--; }
				}
				else if (s > SegmentEnd(segmentIndex))
				{
					if (segmentIndex == NumberOfSegments() - 1) { s = Length(); if (g < 0.) { return it; } }
					else { segmentIndex++; }
				}
				if (fabs(step) <= tolerance * segments[segmentIndex].length) { return it; }
			}
			return -1;
		}
	};

} //namespace EGeometry

#endif
