/** ***********************************************************************************************
* @brief		A surface in 3D of rectangular patches: position, its derivatives to the second order, the unit normal
*				and its derivatives, boxes, the closest point
* @details		Details:
*				- design: docs/dev/design/surfaceMarkers.md, sections 4.3 and 5
*				- each patch is a map of (u, v) in [0, 1]^2; a surface is given by a matrix with one row per patch,
*				  [type, data...], padded with zeros:
*				  type 1, plane: the corner p0 (3) and the edges a, b (3 each), r = p0 + u a + v b;
*				  type 2, part of a cylinder: the center c (3), the rotation matrix R0 (9, by rows) with the axis
*				  R0 e_z, the radius, the angles phi0, phi1, the heights z0, z1, the orientation of the normal (+1
*				  outward, -1 inward); r = c + R0 [rho cos(phi), rho sin(phi), z], phi = phi0 + u (phi1 - phi0),
*				  z = z0 + v (z1 - z0);
*				  type 3, part of an ellipsoid: the center c, R0, the semi-axes a, b, c, the longitudes phi0, phi1, the
*				  latitudes theta0, theta1 in [-pi/2, pi/2], the orientation; r = c + R0 [a cos(theta) cos(phi),
*				  b cos(theta) sin(phi), c sin(theta)], phi along u, theta along v; a sphere for a = b = c;
*				  type 4, Bezier: the degrees p, q in u and v (1 to 5), the (p+1)(q+1) control points P_ij, 3 values
*				  each, in the order i (along u) and then j (along v), the index i (q+1) + j
*				- the normal of the plane and of a Bezier patch is r_u x r_v normalized, so the order of u and v
*				  decides its side; of a cylinder and an ellipsoid it is the normalized gradient of the implicit
*				  surface times the orientation, also at the poles, where r_u vanishes
*				- a patch is evaluated at any (u, v), also outside [0, 1]^2, where its map continues; the closest
*				  point is bounded to the patch
*
* @author		Gerstmayr Johannes
* @date			2026-11-26
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef GEOMETRYSURFACE__H
#define GEOMETRYSURFACE__H

#include <vector>
#include "Linalg/BasicLinalg.h"

namespace EGeometry {

	enum class SurfacePatchType { Plane = 1, Cylinder = 2, Ellipsoid = 3, Bezier = 4 };

	//! the surface at one point (u, v) of a patch
	class SurfacePoint
	{
	public:
		Vector3D position;	//!< r
		Vector3D r_u, r_v;	//!< the tangents, the derivatives of r by u and v
		Vector3D r_uu, r_uv, r_vv;	//!< the second derivatives
		Vector3D normal;	//!< the unit normal n
		Vector3D normal_u, normal_v;	//!< the derivatives of n by u and v
	};

	//! the closest point to x of a patch on (u, v) in [0, 1]^2, which Evaluate(u, v, SurfacePoint&) evaluates (position,
	//! first and second derivatives): started at (u, v), a Newton iteration on (r - x).r_u = 0, (r - x).r_v = 0
	//! bounded to [0, 1]^2 - a parameter at a bound whose gradient points outward is kept there -, the step limited to
	//! a quarter of the patch; a parameter on which r does not depend (the pole of an ellipsoid, the collapsed edge of
	//! a triangle) is kept; if the iteration fails - the Hessian of the squared distance not positive, no convergence
	//! in maxIterations - it starts again from the closest of (samples+1)^2 points of the patch; returns the number of
	//! iterations, or -1 if it did not converge
	template<class TEvaluate>
	Index ClosestPointOnPatch(const TEvaluate& Evaluate, const Vector3D& x, Real& u, Real& v, Real tolerance = 1e-12,
		Index maxIterations = 20, Index samples = 8)
	{
		auto Newton = [&](Real& u, Real& v)
		{
			SurfacePoint p;
			for (Index it = 1; it <= maxIterations; it++)
			{
				Evaluate(u, v, p);
				Vector3D d = p.position - x;
				Real g[2] = { d * p.r_u, d * p.r_v };
				Real H[2][2] = { { p.r_u * p.r_u + d * p.r_uu, p.r_u * p.r_v + d * p.r_uv },
								 { 0., p.r_v * p.r_v + d * p.r_vv } };
				H[1][0] = H[0][1];
				const Real parameters[2] = { u, v };
				Real scale = p.r_u * p.r_u + p.r_v * p.r_v;
				bool free[2];
				for (Index k = 0; k < 2; k++)
				{
					const Vector3D& tangent = (k == 0) ? p.r_u : p.r_v;
					free[k] = !((parameters[k] <= 0. && g[k] > 0.) || (parameters[k] >= 1. && g[k] < 0.))
						&& tangent * tangent > 1e-24 * scale; //r does not depend on a parameter at a pole
				}
				Real step[2] = { 0., 0. };
				if (free[0] && free[1])
				{
					Real det = H[0][0] * H[1][1] - H[0][1] * H[1][0];
					if (!(H[0][0] > 0. && det > 0.)) { return (Index)-1; }
					step[0] = -(H[1][1] * g[0] - H[0][1] * g[1]) / det;
					step[1] = -(-H[1][0] * g[0] + H[0][0] * g[1]) / det;
				}
				else
				{
					for (Index k = 0; k < 2; k++)
					{
						if (!free[k]) { continue; }
						if (!(H[k][k] > 0.)) { return (Index)-1; }
						step[k] = -g[k] / H[k][k];
					}
				}
				Real largest = EXUstd::Maximum(fabs(step[0]), fabs(step[1]));
				if (largest > 0.25) { step[0] *= 0.25 / largest; step[1] *= 0.25 / largest; }
				Real uNew = EXUstd::Minimum(1., EXUstd::Maximum(0., u + step[0]));
				Real vNew = EXUstd::Minimum(1., EXUstd::Maximum(0., v + step[1]));
				Real change = EXUstd::Maximum(fabs(uNew - u), fabs(vNew - v));
				u = uNew;
				v = vNew;
				if (change <= tolerance) { return it; }
			}
			return (Index)-1;
		};

		u = EXUstd::Minimum(1., EXUstd::Maximum(0., u));
		v = EXUstd::Minimum(1., EXUstd::Maximum(0., v));
		Index iterations = Newton(u, v);
		if (iterations >= 0) { return iterations; }
		Real best = EXUstd::MAXREAL;
		SurfacePoint p;
		for (Index i = 0; i <= samples; i++)
		{
			for (Index j = 0; j <= samples; j++)
			{
				Real ui = (Real)i / (Real)samples, vj = (Real)j / (Real)samples;
				Evaluate(ui, vj, p);
				Real distance = (p.position - x).GetL2NormSquared();
				if (distance < best) { best = distance; u = ui; v = vj; }
			}
		}
		iterations = Newton(u, v);
		return iterations >= 0 ? iterations + maxIterations : -1;
	}

	//! one patch of a surface
	class SurfacePatch
	{
	public:
		static const Index maxDegree = 5;
		SurfacePatchType type = SurfacePatchType::Plane;
		Vector3D p0;				//!< plane: the corner; cylinder, ellipsoid: the center
		Vector3D edgeU, edgeV;		//!< plane: the edges a, b
		Matrix3D R0;				//!< cylinder, ellipsoid: the rotation matrix of the local frame
		Vector3D radii;				//!< cylinder: the radius in [0]; ellipsoid: the semi-axes a, b, c
		Real range[4] = { 0., 0., 0., 0. };	//!< phi0, phi1 and z0, z1 (cylinder) or theta0, theta1 (ellipsoid)
		Real orientation = 1.;		//!< cylinder, ellipsoid: +1 the normal outward, -1 inward
		Index degreeU = 1, degreeV = 1;	//!< Bezier: the degrees p, q
		Vector3D controlPoints[(maxDegree + 1) * (maxDegree + 1)];	//!< Bezier: P_ij at i (degreeV+1) + j
	};

	class Surface
	{
	protected:
		std::vector<SurfacePatch> patches;

	public:
		//! the surface of a matrix with one row per patch (see the file header); returns an empty string or the reason
		//! why the data is refused
		template<class TMatrix>
		STDstring Initialize(const TMatrix& data)
		{
			patches.clear();
			for (Index i = 0; i < data.NumberOfRows(); i++)
			{
				const STDstring row = "patch " + EXUstd::ToString(i) + ": ";
				SurfacePatch patch;
				Index type = (Index)data(i, 0);
				if ((Real)type != data(i, 0) || type < 1 || type > 4)
				{
					return row + "the type (column 0) must be 1 (plane), 2 (cylinder), 3 (ellipsoid) or 4 (Bezier), not " + EXUstd::ToString(data(i, 0));
				}
				patch.type = (SurfacePatchType)type;
				Index needed = 10;
				if (type == 2) { needed = 19; }
				else if (type == 3) { needed = 21; }
				else if (type == 4)
				{
					if (data.NumberOfColumns() < 3) { return row + "a Bezier patch needs its degrees in columns 1 and 2"; }
					for (Index k = 0; k < 2; k++)
					{
						Real degree = data(i, 1 + k);
						if (degree != (Real)(Index)degree || degree < 1 || degree > SurfacePatch::maxDegree)
						{
							return row + "the degrees (columns 1 and 2) must be integers from 1 to " + EXUstd::ToString(SurfacePatch::maxDegree);
						}
					}
					patch.degreeU = (Index)data(i, 1);
					patch.degreeV = (Index)data(i, 2);
					needed = 3 + 3 * (patch.degreeU + 1) * (patch.degreeV + 1);
				}
				if (data.NumberOfColumns() < needed)
				{
					return row + "needs " + EXUstd::ToString(needed) + " columns, the matrix has " + EXUstd::ToString(data.NumberOfColumns());
				}
				for (Index j = needed; j < data.NumberOfColumns(); j++)
				{
					if (data(i, j) != 0.) { return row + "the columns after " + EXUstd::ToString(needed - 1) + " must be 0"; }
				}
				auto Vector = [&](Index column) { return Vector3D({ data(i, column), data(i, column + 1), data(i, column + 2) }); };
				if (type == 1)
				{
					patch.p0 = Vector(1);
					patch.edgeU = Vector(4);
					patch.edgeV = Vector(7);
					if (!(patch.edgeU.CrossProduct(patch.edgeV).GetL2Norm() > 0.)) { return row + "the edges a and b must not be parallel or zero"; }
				}
				else if (type == 2 || type == 3)
				{
					patch.p0 = Vector(1);
					for (Index k = 0; k < 3; k++) { for (Index l = 0; l < 3; l++) { patch.R0(k, l) = data(i, 4 + 3 * k + l); } }
					if (!IsRotationMatrix(patch.R0)) { return row + "R0 (columns 4 to 12) must be a rotation matrix"; }
					Index column = 13;
					Index numberOfRadii = (type == 2) ? 1 : 3;
					patch.radii = Vector3D({ 0., 0., 0. });
					for (Index k = 0; k < numberOfRadii; k++)
					{
						patch.radii[k] = data(i, column++);
						if (!(patch.radii[k] > 0.)) { return row + ((type == 2) ? "the radius must be positive" : "the semi-axes must be positive"); }
					}
					for (Index k = 0; k < 4; k++) { patch.range[k] = data(i, column++); }
					patch.orientation = data(i, column);
					if (patch.range[0] == patch.range[1] || patch.range[2] == patch.range[3])
					{
						return row + ((type == 2) ? "phi1 must differ from phi0, z1 from z0" : "phi1 must differ from phi0, theta1 from theta0");
					}
					if (type == 3)
					{
						for (Index k = 2; k < 4; k++)
						{
							if (fabs(patch.range[k]) > 0.5 * EXUstd::pi * (1. + 1e-14)) { return row + "the latitudes theta0, theta1 must be in [-pi/2, pi/2]"; }
						}
					}
					if (patch.orientation != 1. && patch.orientation != -1.) { return row + "the orientation (last column) must be 1 or -1"; }
				}
				else //Bezier
				{
					Index n = (patch.degreeU + 1) * (patch.degreeV + 1);
					for (Index k = 0; k < n; k++) { patch.controlPoints[k] = Vector(3 + 3 * k); }
				}
				patches.push_back(patch);
			}
			if (patches.size() == 0) { return "the surface needs at least one patch"; }
			return "";
		}

		static bool IsRotationMatrix(const Matrix3D& R)
		{
			Matrix3D error = R.GetTransposed() * R - EXUmath::unitMatrix3D;
			Real maxError = 0.;
			for (Index k = 0; k < 9; k++) { maxError = EXUstd::Maximum(maxError, fabs(error.GetDataPointer()[k])); }
			return maxError <= 1e-10 && R.GetDeterminant() > 0.;
		}

		Index NumberOfPatches() const { return (Index)patches.size(); }
		const SurfacePatch& GetPatch(Index patch) const { return patches[patch]; }

		//! the Bernstein polynomials B_i^n(t), i = 0..n, and their first and second derivatives by t
		static void BernsteinBasis(Index n, Real t, Real basis[3][SurfacePatch::maxDegree + 1])
		{
			Real levels[SurfacePatch::maxDegree + 1][SurfacePatch::maxDegree + 1]; //levels[d][i] = B_i^d(t)
			levels[0][0] = 1.;
			for (Index d = 1; d <= n; d++)
			{
				for (Index i = 0; i <= d; i++)
				{
					Real left = (i > 0) ? levels[d - 1][i - 1] : 0.;
					Real right = (i < d) ? levels[d - 1][i] : 0.;
					levels[d][i] = t * left + (1. - t) * right;
				}
			}
			auto B = [&](Index d, Index i) { return (d >= 0 && i >= 0 && i <= d) ? levels[d][i] : 0.; };
			for (Index i = 0; i <= n; i++)
			{
				basis[0][i] = levels[n][i];
				basis[1][i] = (Real)n * (B(n - 1, i - 1) - B(n - 1, i));
				basis[2][i] = (Real)(n * (n - 1)) * (B(n - 2, i - 2) - 2. * B(n - 2, i - 1) + B(n - 2, i));
			}
		}

		//! the position, its derivatives, the normal and its derivatives of patch at (u, v), also outside [0, 1]^2;
		//! false where the normal is not defined (r_u x r_v = 0 on a plane or Bezier patch): then the normal is 0
		bool Evaluate(Index patchIndex, Real u, Real v, SurfacePoint& point) const
		{
			return EvaluatePatch(patches[patchIndex], u, v, point);
		}

		static bool EvaluatePatch(const SurfacePatch& patch, Real u, Real v, SurfacePoint& point)
		{
			const Vector3D zero({ 0., 0., 0. });
			if (patch.type == SurfacePatchType::Plane)
			{
				point.position = patch.p0 + u * patch.edgeU + v * patch.edgeV;
				point.r_u = patch.edgeU;
				point.r_v = patch.edgeV;
				point.r_uu = zero; point.r_uv = zero; point.r_vv = zero;
				return NormalOfTangents(point);
			}
			if (patch.type == SurfacePatchType::Bezier)
			{
				Real Bu[3][SurfacePatch::maxDegree + 1], Bv[3][SurfacePatch::maxDegree + 1];
				BernsteinBasis(patch.degreeU, u, Bu);
				BernsteinBasis(patch.degreeV, v, Bv);
				Vector3D* values[6] = { &point.position, &point.r_u, &point.r_v, &point.r_uu, &point.r_uv, &point.r_vv };
				const Index du[6] = { 0, 1, 0, 2, 1, 0 }, dv[6] = { 0, 0, 1, 0, 1, 2 };
				for (Index m = 0; m < 6; m++) { *values[m] = zero; }
				for (Index i = 0; i <= patch.degreeU; i++)
				{
					for (Index j = 0; j <= patch.degreeV; j++)
					{
						const Vector3D& P = patch.controlPoints[i * (patch.degreeV + 1) + j];
						for (Index m = 0; m < 6; m++) { *values[m] += (Bu[du[m]][i] * Bv[dv[m]][j]) * P; }
					}
				}
				return NormalOfTangents(point);
			}
			//cylinder and ellipsoid: q in the local frame, the gradient G of the implicit surface for the normal
			const Real phi0 = patch.range[0], dPhi = patch.range[1] - patch.range[0];
			const Real a1 = patch.range[2], d1 = patch.range[3] - patch.range[2]; //z (cylinder), theta (ellipsoid)
			Real phi = phi0 + u * dPhi;
			Real cp = EM::Cos(phi), sp = EM::Sin(phi);
			Vector3D q, q_u, q_v, q_uu, q_uv, q_vv, G, G_u, G_v;
			if (patch.type == SurfacePatchType::Cylinder)
			{
				Real rho = patch.radii[0];
				q = Vector3D({ rho * cp, rho * sp, a1 + v * d1 });
				q_u = Vector3D({ -rho * dPhi * sp, rho * dPhi * cp, 0. });
				q_v = Vector3D({ 0., 0., d1 });
				q_uu = Vector3D({ -rho * dPhi * dPhi * cp, -rho * dPhi * dPhi * sp, 0. });
				q_uv = zero; q_vv = zero;
				G = Vector3D({ cp, sp, 0. });
				G_u = Vector3D({ -dPhi * sp, dPhi * cp, 0. });
				G_v = zero;
			}
			else
			{
				const Real a = patch.radii[0], b = patch.radii[1], c = patch.radii[2];
				Real theta = a1 + v * d1;
				Real ct = EM::Cos(theta), st = EM::Sin(theta);
				q = Vector3D({ a * ct * cp, b * ct * sp, c * st });
				q_u = dPhi * Vector3D({ -a * ct * sp, b * ct * cp, 0. });
				q_v = d1 * Vector3D({ -a * st * cp, -b * st * sp, c * ct });
				q_uu = (-dPhi * dPhi) * Vector3D({ a * ct * cp, b * ct * sp, 0. });
				q_uv = (dPhi * d1) * Vector3D({ a * st * sp, -b * st * cp, 0. });
				q_vv = (-d1 * d1) * q;
				//the gradient of (x/a)^2 + (y/b)^2 + (z/c)^2, scaled: [ct cp/a, ct sp/b, st/c], defined also at the poles
				G = Vector3D({ ct * cp / a, ct * sp / b, st / c });
				G_u = dPhi * Vector3D({ -ct * sp / a, ct * cp / b, 0. });
				G_v = d1 * Vector3D({ -st * cp / a, -st * sp / b, ct / c });
			}
			const Matrix3D& R = patch.R0;
			point.position = patch.p0 + R * q;
			point.r_u = R * q_u; point.r_v = R * q_v;
			point.r_uu = R * q_uu; point.r_uv = R * q_uv; point.r_vv = R * q_vv;
			Real g = G.GetL2Norm();
			Vector3D n = (1. / g) * G;
			point.normal = patch.orientation * (R * n);
			point.normal_u = (patch.orientation / g) * (R * (G_u - (n * G_u) * n));
			point.normal_v = (patch.orientation / g) * (R * (G_v - (n * G_v) * n));
			return true;
		}

		//! the normal r_u x r_v normalized and its derivatives; false and zero if r_u x r_v = 0
		static bool NormalOfTangents(SurfacePoint& point)
		{
			Vector3D N = point.r_u.CrossProduct(point.r_v);
			Real norm = N.GetL2Norm();
			if (!(norm > 1e-14 * point.r_u.GetL2Norm() * point.r_v.GetL2Norm()))
			{
				point.normal = Vector3D({ 0., 0., 0. });
				point.normal_u = point.normal;
				point.normal_v = point.normal;
				return false;
			}
			Vector3D N_u = point.r_uu.CrossProduct(point.r_v) + point.r_u.CrossProduct(point.r_uv);
			Vector3D N_v = point.r_uv.CrossProduct(point.r_v) + point.r_u.CrossProduct(point.r_vv);
			point.normal = (1. / norm) * N;
			point.normal_u = (1. / norm) * (N_u - (point.normal * N_u) * point.normal);
			point.normal_v = (1. / norm) * (N_v - (point.normal * N_v) * point.normal);
			return true;
		}

		//! the position of patch at (u, v), without the derivatives
		Vector3D Position(Index patchIndex, Real u, Real v) const
		{
			SurfacePoint point;
			EvaluatePatch(patches[patchIndex], u, v, point);
			return point.position;
		}

		//! the range [low, high] of cos(x) for x between x0 and x1
		static void CosineRange(Real x0, Real x1, Real& low, Real& high)
		{
			if (x0 > x1) { Real x = x0; x0 = x1; x1 = x; }
			low = EXUstd::Minimum(EM::Cos(x0), EM::Cos(x1));
			high = EXUstd::Maximum(EM::Cos(x0), EM::Cos(x1));
			const Real twoPi = 2. * EXUstd::pi;
			if (std::ceil(x0 / twoPi) * twoPi <= x1) { high = 1.; }						//a maximum at 2 pi k
			if (std::ceil((x0 - EXUstd::pi) / twoPi) * twoPi + EXUstd::pi <= x1) { low = -1.; }	//a minimum at pi + 2 pi k
		}

		//! the range of the product of two intervals
		static void ProductRange(Real a0, Real a1, Real b0, Real b1, Real& low, Real& high)
		{
			Real p[4] = { a0 * b0, a0 * b1, a1 * b0, a1 * b1 };
			low = p[0]; high = p[0];
			for (Index k = 1; k < 4; k++) { low = EXUstd::Minimum(low, p[k]); high = EXUstd::Maximum(high, p[k]); }
		}

		//! an axis-aligned box that contains the patch on [0, 1]^2: the box of the corners of a plane, of the control
		//! points of a Bezier patch (their convex hull contains it), of the eight corners of the local box of a cylinder
		//! or ellipsoid patch, which contains its angular ranges exactly
		void BoundingBox(Index patchIndex, Vector3D& pMin, Vector3D& pMax) const
		{
			const SurfacePatch& patch = patches[patchIndex];
			std::vector<Vector3D> points;
			if (patch.type == SurfacePatchType::Plane)
			{
				points = { patch.p0, patch.p0 + patch.edgeU, patch.p0 + patch.edgeV, patch.p0 + patch.edgeU + patch.edgeV };
			}
			else if (patch.type == SurfacePatchType::Bezier)
			{
				for (Index k = 0; k < (patch.degreeU + 1) * (patch.degreeV + 1); k++) { points.push_back(patch.controlPoints[k]); }
			}
			else
			{
				Real cosLow, cosHigh, sinLow, sinHigh;
				CosineRange(patch.range[0], patch.range[1], cosLow, cosHigh);
				CosineRange(patch.range[0] - 0.5 * EXUstd::pi, patch.range[1] - 0.5 * EXUstd::pi, sinLow, sinHigh); //sin(x) = cos(x - pi/2)
				Real low[3], high[3];
				if (patch.type == SurfacePatchType::Cylinder)
				{
					Real rho = patch.radii[0];
					low[0] = rho * cosLow; high[0] = rho * cosHigh;
					low[1] = rho * sinLow; high[1] = rho * sinHigh;
					low[2] = EXUstd::Minimum(patch.range[2], patch.range[3]);
					high[2] = EXUstd::Maximum(patch.range[2], patch.range[3]);
				}
				else
				{
					Real ctLow, ctHigh, stLow, stHigh;
					CosineRange(patch.range[2], patch.range[3], ctLow, ctHigh);
					CosineRange(patch.range[2] - 0.5 * EXUstd::pi, patch.range[3] - 0.5 * EXUstd::pi, stLow, stHigh);
					ProductRange(ctLow, ctHigh, cosLow, cosHigh, low[0], high[0]);
					ProductRange(ctLow, ctHigh, sinLow, sinHigh, low[1], high[1]);
					low[2] = stLow; high[2] = stHigh;
					for (Index k = 0; k < 3; k++) { low[k] *= patch.radii[k]; high[k] *= patch.radii[k]; }
				}
				for (Index k = 0; k < 8; k++)
				{
					Vector3D corner({ (k & 1) ? high[0] : low[0], (k & 2) ? high[1] : low[1], (k & 4) ? high[2] : low[2] });
					points.push_back(patch.p0 + patch.R0 * corner);
				}
			}
			pMin = points[0];
			pMax = points[0];
			for (const Vector3D& p : points)
			{
				for (Index k = 0; k < 3; k++)
				{
					pMin[k] = EXUstd::Minimum(pMin[k], p[k]);
					pMax[k] = EXUstd::Maximum(pMax[k], p[k]);
				}
			}
		}

		//! the closest point of the patch to the point x: started at (u, v) (the result of the last step), a Newton
		//! iteration on (r - x).r_u = 0, (r - x).r_v = 0 bounded to [0, 1]^2 - a parameter at a bound whose gradient
		//! points outward is kept there -, the step limited to a quarter of the patch; a parameter on which r does not
		//! depend (the pole of an ellipsoid) is kept; if the iteration fails - the Hessian of the squared distance not
		//! positive, no convergence in maxIterations - it starts again from the closest of (samples+1)^2 points of the
		//! patch; returns the number of iterations, or -1 if it did not converge
		Index ClosestPoint(const Vector3D& x, Index patchIndex, Real& u, Real& v, Real tolerance = 1e-12, Index maxIterations = 20,
			Index samples = 8) const
		{
			return ClosestPointOnPatch([&](Real ui, Real vi, SurfacePoint& p) { Evaluate(patchIndex, ui, vi, p); },
				x, u, v, tolerance, maxIterations, samples);
		}

		//! the distance of x to the box [pMin, pMax], 0 inside
		static Real BoxDistance(const Vector3D& x, const Vector3D& pMin, const Vector3D& pMax)
		{
			Real d2 = 0.;
			for (Index k = 0; k < 3; k++)
			{
				Real d = EXUstd::Maximum(0., EXUstd::Maximum(pMin[k] - x[k], x[k] - pMax[k]));
				d2 += d * d;
			}
			return sqrt(d2);
		}

		//! the closest point of the surface to x among the patches whose boxes are closer to x than searchDistance:
		//! the closest point of each, started in the middle; returns the distance and the patch, u, v of the point,
		//! or -1 and patch -1 if no box is in reach
		Real FindClosestPoint(const Vector3D& x, Real searchDistance, Index& patchIndex, Real& u, Real& v,
			Real tolerance = 1e-12, Index maxIterations = 20) const
		{
			Real best = -1.;
			patchIndex = -1;
			for (Index i = 0; i < NumberOfPatches(); i++)
			{
				Vector3D pMin, pMax;
				BoundingBox(i, pMin, pMax);
				if (BoxDistance(x, pMin, pMax) > searchDistance) { continue; }
				Real ui = 0.5, vi = 0.5;
				ClosestPoint(x, i, ui, vi, tolerance, maxIterations);
				Real distance = (Position(i, ui, vi) - x).GetL2Norm();
				if (best < 0. || distance < best) { best = distance; patchIndex = i; u = ui; v = vi; }
			}
			return best;
		}

	};

} //namespace EGeometry

#endif
