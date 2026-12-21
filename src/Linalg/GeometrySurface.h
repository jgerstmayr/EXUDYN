/** ***********************************************************************************************
* @brief		A surface in 3D of rectangular patches: position, its derivatives to the second order, the unit normal
*				and its derivatives, boxes, the neighbours of the patches across their edges, the closest point
* @details		Details:
*				- internals: docs/dev/internals/surfaces.md, section 2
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
*				  each, in the order i (along u) and then j (along v), the index i (q+1) + j;
*				  type 5, Gregory triangle: the corners p0, p1, p2 (3 each, counterclockwise about the normal) and the
*				  unit normals n0, n1, n2 of the surface there (3 each); a quartic triangle whose 3 interior points
*				  are blended rationally (Walton, Meek 1996): the edges are the cubic curves of the corners and normals
*				  of the edge, the cross-boundary tangents k(t) b(t) + h(t) c'(t) with b(t) from the normals of the
*				  edge only, so that two triangles with the same corners and normals at an edge are G1 there; the
*				  triangle is the collapsed square xi = u (1 - v), eta = v along its edges 0-1 and 0-2, whose edge
*				  v = 1 is the corner 2; with the normal of the face at all corners it is the flat triangle
*				- the normal of the plane and of a Bezier patch is r_u x r_v normalized, so the order of u and v
*				  decides its side; of a Gregory triangle r_xi x r_eta normalized, also at the collapsed corner; of a
*				  cylinder and an ellipsoid it is the normalized gradient of the implicit surface times the
*				  orientation, also at the poles, where r_u vanishes
*				- a patch is evaluated at any (u, v), also outside [0, 1]^2, where its map continues; the closest
*				  point is bounded to the patch
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-11-26
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef GEOMETRYSURFACE__H
#define GEOMETRYSURFACE__H

#include <vector>
#include <array>
#include <algorithm>
#include "Linalg/BasicLinalg.h"

namespace EGeometry {

	enum class SurfacePatchType { Plane = 1, Cylinder = 2, Ellipsoid = 3, Bezier = 4, GregoryTriangle = 5 };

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
	//! a triangle) is kept, except that at the first such point u is taken from the closest of 17 points next to it,
	//! so that v leaves the pole towards x; where the Hessian of the squared distance is not positive (far from the point), the
	//! Gauss-Newton matrix of the tangents replaces it; if the iteration fails - both not positive, no convergence in
	//! maxIterations - it starts again from the closest of (samples+1)^2 points of the patch; returns the number of
	//! iterations, or -1 if it did not converge
	template<class TEvaluate>
	Index ClosestPointOnPatch(const TEvaluate& Evaluate, const Vector3D& x, Real& u, Real& v, Real tolerance = 1e-12,
		Index maxIterations = 20, Index samples = 8)
	{
		auto Newton = [&](Real& u, Real& v)
		{
			SurfacePoint p;
			bool poleSearched = false;
			for (Index it = 1; it <= maxIterations; it++)
			{
				Evaluate(u, v, p);
				Real scale0 = p.r_u * p.r_u + p.r_v * p.r_v;
				if (!poleSearched && p.r_u * p.r_u <= 1e-24 * scale0 && p.r_v * p.r_v > 1e-24 * scale0)
				{
					//at a pole, where r does not depend on u, u decides the direction in which v leaves it: u of the
					//closest of the points next to the pole, else a start on the far side stays at the pole (#3840)
					poleSearched = true;
					const Index nSamples = 16;
					Real vNext = (v < 0.5) ? v + 0.05 : v - 0.05;
					Real best = EXUstd::MAXREAL;
					for (Index i = 0; i <= nSamples; i++)
					{
						Real ui = (Real)i / (Real)nSamples;
						Evaluate(ui, vNext, p);
						Real distance = (p.position - x).GetL2NormSquared();
						if (distance < best) { best = distance; u = ui; }
					}
					v = vNext;
					Evaluate(u, v, p);
				}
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
				Real det = H[0][0] * H[1][1] - H[0][1] * H[1][0];
				if (!(H[0][0] > 0. && det > 0.)) //far from the point: the Gauss-Newton matrix of the tangents
				{
					H[0][0] = p.r_u * p.r_u; H[0][1] = p.r_u * p.r_v; H[1][0] = H[0][1]; H[1][1] = p.r_v * p.r_v;
					det = H[0][0] * H[1][1] - H[0][1] * H[1][0];
				}
				if (free[0] && free[1])
				{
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

	//! the distance of x to the box [pMin, pMax], 0 inside
	inline Real BoxDistance(const Vector3D& x, const Vector3D& pMin, const Vector3D& pMax)
	{
		Real d2 = 0.;
		for (Index k = 0; k < 3; k++)
		{
			Real d = EXUstd::Maximum(0., EXUstd::Maximum(pMin[k] - x[k], x[k] - pMax[k]));
			d2 += d * d;
		}
		return sqrt(d2);
	}

	//! the closest point to x over the patches whose boxes (Box(patch, pMin, pMax)) are closer to x than searchDistance:
	//! nearest box first, the closest point of each patch by OnPatch(patch, u, v) (true if it converged) from its middle,
	//! until a box is farther than the best point; Distance(patch, u, v) is the distance of the point at (u, v) to x;
	//! returns the distance and the patch, u, v of the best point - converged that of its iteration -, or -1 and patch,
	//! u, v unchanged if no box is in reach
	template<class TOnPatch, class TDistance, class TBox>
	Real ClosestPointOverPatches(const TOnPatch& OnPatch, const TDistance& Distance, const TBox& Box, Index numberOfPatches,
		const Vector3D& x, Real searchDistance, Index& patch, Real& u, Real& v, bool& converged)
	{
		Real best = -1.;
		converged = true;
		std::vector<std::pair<Real, Index>> candidates; //the box distance and the patch, nearest first
		for (Index i = 0; i < numberOfPatches; i++)
		{
			Vector3D pMin, pMax;
			Box(i, pMin, pMax);
			const Real boxDistance = BoxDistance(x, pMin, pMax);
			if (boxDistance <= searchDistance) { candidates.push_back({ boxDistance, i }); }
		}
		std::sort(candidates.begin(), candidates.end());
		for (const std::pair<Real, Index>& candidate : candidates)
		{
			if (best >= 0. && candidate.first > best) { break; } //the box, and the patch in it, is farther than the best point
			const Index i = candidate.second;
			Real ui = 0.5, vi = 0.5;
			const bool ok = OnPatch(i, ui, vi);
			const Real distance = Distance(i, ui, vi);
			if (best < 0. || distance < best) { best = distance; patch = i; u = ui; v = vi; converged = ok; }
		}
		return best;
	}

	//! a value with its first and second derivatives by two variables (x, y), for the rational weights of the Gregory
	//! triangle
	struct Jet2
	{
		Real f = 0., x = 0., y = 0., xx = 0., xy = 0., yy = 0.;
		Jet2() {}
		Jet2(Real value, Real dx = 0., Real dy = 0.) : f(value), x(dx), y(dy) {}
		Jet2 operator+(const Jet2& b) const
		{
			Jet2 c; c.f = f + b.f; c.x = x + b.x; c.y = y + b.y; c.xx = xx + b.xx; c.xy = xy + b.xy; c.yy = yy + b.yy; return c;
		}
		Jet2 operator*(Real s) const
		{
			Jet2 c; c.f = s * f; c.x = s * x; c.y = s * y; c.xx = s * xx; c.xy = s * xy; c.yy = s * yy; return c;
		}
		Jet2 operator*(const Jet2& b) const
		{
			Jet2 c;
			c.f = f * b.f; c.x = x * b.f + f * b.x; c.y = y * b.f + f * b.y;
			c.xx = xx * b.f + 2. * x * b.x + f * b.xx;
			c.xy = xy * b.f + x * b.y + y * b.x + f * b.xy;
			c.yy = yy * b.f + 2. * y * b.y + f * b.yy;
			return c;
		}
		//! 1/f, for f != 0
		Jet2 Inverse() const
		{
			Jet2 c;
			const Real i1 = 1. / f, i2 = i1 * i1, i3 = i2 * i1;
			c.f = i1; c.x = -x * i2; c.y = -y * i2;
			c.xx = 2. * x * x * i3 - xx * i2; c.xy = 2. * x * y * i3 - xy * i2; c.yy = 2. * y * y * i3 - yy * i2;
			return c;
		}
	};

	//! the Gregory triangle: the 18 control points - the corners 0, 1, 2, the 3 inner points of the quartic edges 0-1,
	//! 1-2, 2-0 (from the start of each), the two candidates of each of the 3 interior points (2,1,1), (1,2,1),
	//! (1,1,2) of the quartic (indices by the corners), one from each edge next to it: of the edge 0-1 (2,1,1) and
	//! (1,2,1), of 1-2 (1,2,1) and (1,1,2), of 2-0 (1,1,2) and (2,1,1); the patch is sum_k W_k(xi, eta) C_k, linear
	//! in the control points
	namespace GregoryTriangle {
		const Index numberOfControlPoints = 18;

		//! the weights W_k of the control points and their first and second derivatives by the natural coordinates
		//! (xi, eta), the volume coordinates L = (1 - xi - eta, xi, eta): the Bernstein polynomials of degree 4, an
		//! interior point blended from its two candidates by L_Y/(L_X + L_Y) and L_X/(L_X + L_Y), with L_X zero on the
		//! edge of the first and L_Y on that of the second, so that each edge sees only its own candidate
		inline void Weights(Real xi, Real eta, Jet2 W[numberOfControlPoints])
		{
			const Jet2 L[3] = { Jet2(1. - xi - eta, -1., -1.), Jet2(xi, 1., 0.), Jet2(eta, 0., 1.) };
			auto Bernstein = [&](Index i, Index j, Index k)
			{
				static const Real factorial[5] = { 1., 1., 2., 6., 24. };
				Jet2 b(24. / (factorial[i] * factorial[j] * factorial[k]));
				const Index powers[3] = { i, j, k };
				for (Index m = 0; m < 3; m++) { for (Index p = 0; p < powers[m]; p++) { b = b * L[m]; } }
				return b;
			};
			static const Index regular[12][3] = { {4,0,0}, {0,4,0}, {0,0,4}, {3,1,0}, {2,2,0}, {1,3,0},
				{0,3,1}, {0,2,2}, {0,1,3}, {1,0,3}, {2,0,2}, {3,0,1} };
			for (Index k = 0; k < 12; k++) { W[k] = Bernstein(regular[k][0], regular[k][1], regular[k][2]); }
			//the interior point, its candidates a (of the edge where L_X = 0) and b (where L_Y = 0)
			static const Index interior[3][7] = { {2,1,1, 12,17, 2,1}, {1,2,1, 13,14, 2,0}, {1,1,2, 15,16, 0,1} };
			for (Index m = 0; m < 3; m++)
			{
				const Index* d = interior[m];
				const Jet2 B = Bernstein(d[0], d[1], d[2]);
				const Jet2 sum = L[d[5]] + L[d[6]];
				if (fabs(sum.f) > 1e-14)
				{
					const Jet2 s = L[d[6]] * sum.Inverse();
					W[d[3]] = B * s;
					W[d[4]] = B * (Jet2(1.) + s * (-1.));
				}
				else //at the corner where both vanish, as B does
				{
					W[d[3]] = B * 0.5;
					W[d[4]] = B * 0.5;
				}
			}
		}

		//! the control points of the triangle of the corners P and the unit normals N there: the edge a-b the cubic
		//! c1 = Pa + (Pb - Pa - ((Pb - Pa).Na) Na)/3 in the tangent plane of a, elevated to degree 4; the derivative into
		//! the triangle along the edge D(t) = 4 sum_j d_j B_j^3(t), d_j = f_j - (e_j + e_j+1)/2 with the boundary e and
		//! the next row f, is k(t) b(t) + h(t) c'(t) with b linear between the unit vectors Na x c'(0) and Nb x c'(1),
		//! k and h linear from the ends, which the other edges fix; the middle d_1, d_2 give the two candidates of the edge
		inline void ControlPoints(const Vector3D P[3], const Vector3D N[3], Vector3D C[numberOfControlPoints])
		{
			Vector3D boundary[3][5]; //the quartic edges 0-1, 1-2, 2-0
			for (Index e = 0; e < 3; e++)
			{
				const Index a = e, b = (e + 1) % 3;
				const Vector3D d = P[b] - P[a];
				const Vector3D c[4] = { P[a], P[a] + (1. / 3.) * (d - (d * N[a]) * N[a]), P[b] - (1. / 3.) * (d - (d * N[b]) * N[b]), P[b] };
				boundary[e][0] = c[0];
				boundary[e][1] = 0.25 * (c[0] + 3. * c[1]);
				boundary[e][2] = 0.5 * (c[1] + c[2]);
				boundary[e][3] = 0.25 * (3. * c[2] + c[3]);
				boundary[e][4] = c[3];
				C[e] = P[e];
				for (Index j = 0; j < 3; j++) { C[3 + 3 * e + j] = boundary[e][1 + j]; }
			}
			for (Index e = 0; e < 3; e++)
			{
				const Index a = e, b = (e + 1) % 3;
				const Vector3D* E = boundary[e];
				const Vector3D f0 = boundary[(e + 2) % 3][3], f3 = boundary[(e + 1) % 3][1]; //next to the corners a and b
				const Vector3D d0 = f0 - 0.5 * (E[0] + E[1]), d3 = f3 - 0.5 * (E[3] + E[4]);
				//c'(t) of the cubic, quadratic: 3 (c1 - c0), 3 (c2 - c1), 3 (c3 - c2) with c1 - c0 = 4/3 (E1 - E0) ...
				const Vector3D cubic1 = (4. / 3.) * E[1] - (1. / 3.) * E[0], cubic2 = (4. / 3.) * E[3] - (1. / 3.) * E[4];
				const Vector3D C0 = 3. * (cubic1 - E[0]), C1 = 3. * (cubic2 - cubic1), C2 = 3. * (E[4] - cubic2);
				Vector3D b0 = N[a].CrossProduct(C0), b1 = N[b].CrossProduct(C2);
				b0 *= 1. / b0.GetL2Norm();
				b1 *= 1. / b1.GetL2Norm();
				const Real k0 = 4. * (d0 * b0), h0 = 4. * (d0 * C0) / C0.GetL2NormSquared();
				const Real k1 = 4. * (d3 * b1), h1 = 4. * (d3 * C2) / C2.GetL2NormSquared();
				const Vector3D Q0 = k0 * b0, Q1 = (0.5 * k0) * b1 + (0.5 * k1) * b0, Q2 = k1 * b1; //k(t) b(t), quadratic
				const Vector3D q1 = (1. / 3.) * (Q0 + 2. * Q1), q2 = (1. / 3.) * (2. * Q1 + Q2); //elevated to degree 3
				const Vector3D r1 = (1. / 3.) * (2. * h0 * C1 + h1 * C0), r2 = (1. / 3.) * (h0 * C2 + 2. * h1 * C1); //h(t) c'(t)
				C[12 + 2 * e] = 0.25 * (q1 + r1) + 0.5 * (E[1] + E[2]);
				C[13 + 2 * e] = 0.25 * (q2 + r2) + 0.5 * (E[2] + E[3]);
			}
		}

		//! the position and its derivatives by the natural coordinates of the control points C at (xi, eta)
		inline void Evaluate(const Vector3D C[numberOfControlPoints], Real xi, Real eta, Vector3D& r, Vector3D& r_xi, Vector3D& r_eta,
			Vector3D& r_xixi, Vector3D& r_xieta, Vector3D& r_etaeta)
		{
			Jet2 W[numberOfControlPoints];
			Weights(xi, eta, W);
			r = Vector3D(0.); r_xi = r; r_eta = r; r_xixi = r; r_xieta = r; r_etaeta = r;
			for (Index k = 0; k < numberOfControlPoints; k++)
			{
				r += W[k].f * C[k]; r_xi += W[k].x * C[k]; r_eta += W[k].y * C[k];
				r_xixi += W[k].xx * C[k]; r_xieta += W[k].xy * C[k]; r_etaeta += W[k].yy * C[k];
			}
		}
	} //namespace GregoryTriangle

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
		Vector3D controlPoints[(maxDegree + 1) * (maxDegree + 1)];	//!< Bezier: P_ij at i (degreeV+1) + j; Gregory triangle: its 18 control points
	};

	class Surface
	{
	protected:
		std::vector<SurfacePatch> patches;
		std::vector<std::array<Index, 4>> neighbours;	//!< per patch the patches across its edges u = 0, u = 1, v = 0, v = 1, -1: none
		std::vector<std::array<Vector3D, 2>> boxes;		//!< per patch its box, BoundingBox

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
				if ((Real)type != data(i, 0) || type < 1 || type > 5)
				{
					return row + "the type (column 0) must be 1 (plane), 2 (cylinder), 3 (ellipsoid), 4 (Bezier) or 5 (Gregory triangle), not " + EXUstd::ToString(data(i, 0));
				}
				patch.type = (SurfacePatchType)type;
				Index needed = 10;
				if (type == 2 || type == 5) { needed = 19; }
				else if (type == 3) { needed = 21; }
				else if (type == 4)
				{
					if (data.NumberOfColumns() < 3) { return row + "a Bezier patch needs its degrees in columns 1 and 2"; }
					for (Index k = 0; k < 2; k++)
					{
						Real degree = data(i, 1 + k);
						if (degree != (Real)(Index)degree || degree < 1 || degree > SurfacePatch::maxDegree)
						{
							return row + "the degrees (columns 1 and 2) must be integers from 1 to " + EXUstd::ToString((Index)SurfacePatch::maxDegree); //a value, not a reference: the static member has no definition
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
				else if (type == 5)
				{
					Vector3D P[3], N[3];
					for (Index k = 0; k < 3; k++) { P[k] = Vector(1 + 3 * k); N[k] = Vector(10 + 3 * k); }
					Vector3D faceNormal = (P[1] - P[0]).CrossProduct(P[2] - P[0]);
					if (!(faceNormal.GetL2Norm() > 0.)) { return row + "the corners p0, p1, p2 must not lie on a line"; }
					faceNormal *= 1. / faceNormal.GetL2Norm();
					for (Index k = 0; k < 3; k++)
					{
						Real length = N[k].GetL2Norm();
						if (!(length > 0.)) { return row + "the normals must not be zero"; }
						N[k] *= 1. / length;
						if (!(N[k] * faceNormal > 0.))
						{
							return row + "the normal n" + EXUstd::ToString(k) + " must point to the side of (p1 - p0) x (p2 - p0), the corners counterclockwise about the normals";
						}
						for (Index other = 1; other <= 2; other++)
						{
							Vector3D edge = P[(k + other) % 3] - P[k];
							if (!(N[k].CrossProduct(edge).GetL2Norm() > 1e-10 * edge.GetL2Norm()))
							{
								return row + "the normal n" + EXUstd::ToString(k) + " must not be parallel to an edge";
							}
						}
					}
					GregoryTriangle::ControlPoints(P, N, patch.controlPoints);
				}
				else //Bezier
				{
					Index n = (patch.degreeU + 1) * (patch.degreeV + 1);
					for (Index k = 0; k < n; k++) { patch.controlPoints[k] = Vector(3 + 3 * k); }
				}
				patches.push_back(patch);
			}
			if (patches.size() == 0) { return "the surface needs at least one patch"; }
			boxes.resize(patches.size());
			for (Index i = 0; i < NumberOfPatches(); i++) { BoundingBox(i, boxes[i][0], boxes[i][1]); }
			BuildNeighbours();
			return "";
		}

		//! the patches across the four edges u = 0, u = 1, v = 0, v = 1 of patch, -1 where there is none
		const std::array<Index, 4>& Neighbours(Index patchIndex) const { return neighbours[patchIndex]; }

		//! the neighbours of the patches: two edges are shared where their end points and their middle points agree, in
		//! either direction, within 1e-8 of the size of the surface; an edge that is a point (the collapsed edge of a
		//! triangle, the pole of an ellipsoid) and an edge that meets two or more edges along parts of it (a T-junction)
		//! have none, of three or more equal edges the first two are paired; an edge of a patch may be shared with another
		//! edge of the same patch (the seam of a full cylinder)
		void BuildNeighbours()
		{
			const Index n = NumberOfPatches();
			neighbours.assign(n, { -1, -1, -1, -1 });
			Vector3D low = boxes[0][0], high = boxes[0][1];
			for (Index i = 1; i < n; i++)
			{
				for (Index k = 0; k < 3; k++) { low[k] = EXUstd::Minimum(low[k], boxes[i][0][k]); high[k] = EXUstd::Maximum(high[k], boxes[i][1][k]); }
			}
			const Real tolerance = 1e-8 * (high - low).GetL2Norm();
			struct Edge { Index patch, edge; Vector3D p[3]; };
			std::vector<Edge> edges;
			for (Index i = 0; i < n; i++)
			{
				for (Index e = 0; e < 4; e++)
				{
					Edge edge{ i, e };
					for (Index j = 0; j < 3; j++)
					{
						Real u, v;
						EdgeParameters(e, 0.5 * (Real)j, u, v);
						edge.p[j] = Position(i, u, v);
					}
					if ((edge.p[2] - edge.p[0]).GetL2Norm() <= tolerance && (edge.p[1] - edge.p[0]).GetL2Norm() <= tolerance) { continue; }
					edges.push_back(edge);
				}
			}
			std::sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b) { return a.p[1][0] < b.p[1][0]; }); //by the middle point
			auto Near = [&](const Vector3D& a, const Vector3D& b) { return (a - b).GetL2Norm() <= tolerance; };
			for (size_t a = 0; a < edges.size(); a++)
			{
				const Edge& A = edges[a];
				for (size_t b = a + 1; b < edges.size() && edges[b].p[1][0] - A.p[1][0] <= tolerance; b++)
				{
					const Edge& B = edges[b];
					if (!Near(A.p[1], B.p[1])) { continue; }
					if (!((Near(A.p[0], B.p[0]) && Near(A.p[2], B.p[2])) || (Near(A.p[0], B.p[2]) && Near(A.p[2], B.p[0])))) { continue; }
					if (neighbours[A.patch][A.edge] < 0 && neighbours[B.patch][B.edge] < 0)
					{
						neighbours[A.patch][A.edge] = B.patch;
						neighbours[B.patch][B.edge] = A.patch;
					}
				}
			}
		}

		//! the parameters (u, v) of the point at t in [0, 1] along the edge u = 0, u = 1, v = 0 or v = 1 (edge 0 to 3)
		static void EdgeParameters(Index edge, Real t, Real& u, Real& v)
		{
			if (edge < 2) { u = (Real)edge; v = t; }
			else { u = t; v = (Real)(edge - 2); }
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
			if (patch.type == SurfacePatchType::GregoryTriangle)
			{
				//the natural derivatives, mapped by xi = u (1 - v), eta = v; the normal from r_xi x r_eta
				Vector3D r_xi, r_eta, r_xixi, r_xieta, r_etaeta;
				const Real xi_u = 1. - v, xi_v = -u;
				GregoryTriangle::Evaluate(patch.controlPoints, u * (1. - v), v, point.position, r_xi, r_eta, r_xixi, r_xieta, r_etaeta);
				point.r_u = xi_u * r_xi;
				point.r_v = xi_v * r_xi + r_eta;
				point.r_uu = (xi_u * xi_u) * r_xixi;
				point.r_uv = (xi_u * xi_v) * r_xixi + xi_u * r_xieta - r_xi;
				point.r_vv = (xi_v * xi_v) * r_xixi + (2. * xi_v) * r_xieta + r_etaeta;
				const Vector3D a = r_xi.CrossProduct(r_eta);
				const Real length = a.GetL2Norm();
				if (!(length > 1e-14 * (r_xi.GetL2NormSquared() + r_eta.GetL2NormSquared())))
				{
					point.normal = zero; point.normal_u = zero; point.normal_v = zero;
					return false;
				}
				point.normal = (1. / length) * a;
				auto Change = [&](const Vector3D& w) { return (1. / length) * (w - (point.normal * w) * point.normal); };
				const Vector3D n_xi = Change(r_xixi.CrossProduct(r_eta) + r_xi.CrossProduct(r_xieta));
				const Vector3D n_eta = Change(r_xieta.CrossProduct(r_eta) + r_xi.CrossProduct(r_etaeta));
				point.normal_u = xi_u * n_xi;
				point.normal_v = xi_v * n_xi + n_eta;
				return true;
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
		//! points of a Bezier patch or a Gregory triangle (their convex hull contains it), of the eight corners of the local box of a cylinder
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
			else if (patch.type == SurfacePatchType::GregoryTriangle)
			{
				for (Index k = 0; k < GregoryTriangle::numberOfControlPoints; k++) { points.push_back(patch.controlPoints[k]); }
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
		//! depend (the pole of an ellipsoid) is kept; ClosestPointOnPatch; returns the number of iterations, or -1 if it
		//! did not converge
		Index ClosestPoint(const Vector3D& x, Index patchIndex, Real& u, Real& v, Real tolerance = 1e-12, Index maxIterations = 20,
			Index samples = 8) const
		{
			return ClosestPointOnPatch([&](Real ui, Real vi, SurfacePoint& p) { Evaluate(patchIndex, ui, vi, p); },
				x, u, v, tolerance, maxIterations, samples);
		}

		//! the closest point of the surface to x among the patches whose boxes are closer to x than searchDistance
		//! (ClosestPointOverPatches): the closest point of each, started in the middle; returns the distance and the patch,
		//! u, v of the point, converged that of its iteration, or -1 and patch -1 if no box is in reach
		Real FindClosestPoint(const Vector3D& x, Real searchDistance, Index& patchIndex, Real& u, Real& v, bool& converged,
			Real tolerance = 1e-12, Index maxIterations = 20) const
		{
			patchIndex = -1;
			return ClosestPointOverPatches(
				[&](Index i, Real& ui, Real& vi) { return ClosestPoint(x, i, ui, vi, tolerance, maxIterations) >= 0; },
				[&](Index i, Real ui, Real vi) { return (Position(i, ui, vi) - x).GetL2Norm(); },
				[&](Index i, Vector3D& pMin, Vector3D& pMax) { pMin = boxes[i][0]; pMax = boxes[i][1]; },
				NumberOfPatches(), x, searchDistance, patchIndex, u, v, converged);
		}

	};

} //namespace EGeometry

#endif
