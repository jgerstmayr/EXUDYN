/** ***********************************************************************************************
* @brief        The faces of the solid elements: their nodes, shape functions, the face mass matrix and the forces
*               of a pressure with their stiffness (#3559, #3916, #3985); docs/dev/internals/solidTetrahedra.md
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-08 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef SOLIDFACES__H
#define SOLIDFACES__H

#include "Solids/SolidElementTypes.h"

namespace Solids
{
	static constexpr Index maxFaceNodes = typeMaxFaceNodes;	//!< the most nodes of a face, Quad8
	static constexpr Index maxFaceCoordinates = 3 * maxFaceNodes;	//!< 3 per face node

	//! the element nodes of a local face, from the table of the type; the faces S1, S2, ... of Abaqus as 0, 1, ..., e.g.
	//! of C3D4/C3D10: face 0 the corners 0, 1, 2, face 1 0, 1, 3, face 2 1, 2, 3, face 3 0, 2, 3; the corners ordered so
	//! that (x1-x0) x (x2-x0) points out of a positively oriented element, then the mid nodes of the face edges 0-1,
	//! 1-2, ...; returns the number of face nodes
	inline Index FaceNodes(Index nNodes, Index face, Index* faceNodes)
	{
		const SolidElementInfo& info = ElementInfo(nNodes);
		const Index nf = info.faceNumberOfNodes[face];
		for (Index k = 0; k < nf; k++) { faceNodes[k] = info.faces[face][k]; }
		return nf;
	}

	//! the shape functions of a face of nf nodes and their derivatives by (xi, eta): the triangle of 3 or 6 nodes, the
	//! corners at (0,0), (1,0), (0,1), the mid nodes of the edges 0-1, 1-2, 2-0; the quadrilateral of 4 nodes (bilinear)
	//! or 8 nodes (serendipity), the corners at (-1,-1), (1,-1), (1,1), (-1,1), the mid nodes of the edges 0-1, 1-2, 2-3,
	//! 3-0
	inline void FaceShapeFunctions(Index nf, Real xi, Real eta, Real* N, Real* dNxi, Real* dNeta)
	{
		CHECKandTHROW(nf == 3 || nf == 4 || nf == 6 || nf == 8, "solid elements: a face has 3, 4, 6 or 8 nodes");
		if (nf == 4 || nf == 8)
		{
			static const Real cornerXi[4] = { -1., 1., 1., -1. };
			static const Real cornerEta[4] = { -1., -1., 1., 1. };
			for (Index k = 0; k < 4; k++)
			{
				const Real a = 1. + xi * cornerXi[k], b = 1. + eta * cornerEta[k];
				if (nf == 4)
				{
					N[k] = 0.25 * a * b;
					dNxi[k] = 0.25 * cornerXi[k] * b;
					dNeta[k] = 0.25 * a * cornerEta[k];
				}
				else
				{
					const Real c = xi * cornerXi[k] + eta * cornerEta[k] - 1.;
					N[k] = 0.25 * a * b * c;
					dNxi[k] = 0.25 * cornerXi[k] * b * (c + a);
					dNeta[k] = 0.25 * cornerEta[k] * a * (c + b);
				}
			}
			if (nf == 4) { return; }
			for (Index k = 4; k < 8; k += 2) //the mid nodes at (0, -1) and (0, 1)
			{
				const Real e = (k == 4) ? -1. : 1.;
				N[k] = 0.5 * (1. - xi * xi) * (1. + eta * e);
				dNxi[k] = -xi * (1. + eta * e);
				dNeta[k] = 0.5 * e * (1. - xi * xi);
			}
			for (Index k = 5; k < 8; k += 2) //the mid nodes at (1, 0) and (-1, 0)
			{
				const Real e = (k == 5) ? 1. : -1.;
				N[k] = 0.5 * (1. + xi * e) * (1. - eta * eta);
				dNxi[k] = 0.5 * e * (1. - eta * eta);
				dNeta[k] = -eta * (1. + xi * e);
			}
			return;
		}
		const Real L[3] = { 1. - xi - eta, xi, eta };
		const Real dLxi[3] = { -1., 1., 0. };
		const Real dLeta[3] = { -1., 0., 1. };
		if (nf == 3)
		{
			for (Index k = 0; k < 3; k++) { N[k] = L[k]; dNxi[k] = dLxi[k]; dNeta[k] = dLeta[k]; }
			return;
		}
		for (Index k = 0; k < 3; k++)
		{
			N[k] = L[k] * (2. * L[k] - 1.);
			dNxi[k] = (4. * L[k] - 1.) * dLxi[k];
			dNeta[k] = (4. * L[k] - 1.) * dLeta[k];
			const Index l = (k + 1) % 3;
			N[3 + k] = 4. * L[k] * L[l];
			dNxi[3 + k] = 4. * (dLxi[k] * L[l] + L[k] * dLxi[l]);
			dNeta[3 + k] = 4. * (dLeta[k] * L[l] + L[k] * dLeta[l]);
		}
	}

	//! the 6 points of degree 4 of a triangle (Dunavant): the natural coordinates and the weights, summing to 1/2
	static const Real facePointsA1 = 0.445948490915965, faceWeight1 = 0.5 * 0.223381589678011;
	static const Real facePointsA2 = 0.091576213509771, faceWeight2 = 0.5 * 0.109951743655322;
	static const Real facePoints6[6][3] = { {facePointsA1, facePointsA1, faceWeight1}, {1. - 2. * facePointsA1, facePointsA1, faceWeight1},
		{facePointsA1, 1. - 2. * facePointsA1, faceWeight1}, {facePointsA2, facePointsA2, faceWeight2},
		{1. - 2. * facePointsA2, facePointsA2, faceWeight2}, {facePointsA2, 1. - 2. * facePointsA2, faceWeight2} };
	//! the centre of the triangle, degree 1
	static const Real facePoints1[1][3] = { {1. / 3., 1. / 3., 0.5} };
	//! the 2x2 and 3x3 Gauss points of the quadrilateral, degree 3 and 5 in each direction, the weights summing to 4
	static const Real faceGauss2 = 0.577350269189625764509148780502; //1/sqrt(3)
	static const Real faceGauss3 = 0.774596669241483377035853079956; //sqrt(3/5)
	static const Real faceQuadPoints4[4][3] = { {-faceGauss2, -faceGauss2, 1.}, {faceGauss2, -faceGauss2, 1.},
		{faceGauss2, faceGauss2, 1.}, {-faceGauss2, faceGauss2, 1.} };
	static const Real faceQuadPoints9[9][3] = {
		{-faceGauss3, -faceGauss3, 25. / 81.}, {0., -faceGauss3, 40. / 81.}, {faceGauss3, -faceGauss3, 25. / 81.},
		{-faceGauss3, 0., 40. / 81.}, {0., 0., 64. / 81.}, {faceGauss3, 0., 40. / 81.},
		{-faceGauss3, faceGauss3, 25. / 81.}, {0., faceGauss3, 40. / 81.}, {faceGauss3, faceGauss3, 25. / 81.} };

	//! the points of a face of nf nodes for the pressure (degree 1 for the flat triangle, 4 for the curved one, 2x2 and
	//! 3x3 Gauss points for the quadrilaterals of 4 and 8 nodes) or, with massMatrix, for int N_i N_j dA (6 points for
	//! both triangles); returns the number of points
	inline Index FacePoints(Index nf, bool massMatrix, const Real(*&points)[3])
	{
		if (nf == 4) { points = faceQuadPoints4; return 4; }
		if (nf == 8) { points = faceQuadPoints9; return 9; }
		if (nf == 3 && !massMatrix) { points = facePoints1; return 1; }
		points = facePoints6;
		return 6;
	}

	//! the matrix int N_i N_j dA of a face of nf = 3, 4, 6 or 8 nodes at the positions x (3 per face node), nf x nf row
	//! by row, exact for flat triangles and parallelograms; for the convection on the faces (#3916)
	inline void FaceMassMatrix(Index nf, const Real* x, Real* matrix)
	{
		for (Index k = 0; k < nf * nf; k++) { matrix[k] = 0.; }
		const Real(*points)[3];
		const Index nPoints = FacePoints(nf, true, points);
		for (Index g = 0; g < nPoints; g++)
		{
			Real N[maxFaceNodes], dNxi[maxFaceNodes], dNeta[maxFaceNodes];
			FaceShapeFunctions(nf, points[g][0], points[g][1], N, dNxi, dNeta);
			Vector3D xXi(0.), xEta(0.);
			for (Index j = 0; j < nf; j++)
			{
				for (Index a = 0; a < 3; a++) { xXi[a] += dNxi[j] * x[3 * j + a]; xEta[a] += dNeta[j] * x[3 * j + a]; }
			}
			const Real w = points[g][2] * xXi.CrossProduct(xEta).GetL2Norm();
			for (Index i = 0; i < nf; i++) { for (Index j = 0; j < nf; j++) { matrix[i * nf + j] += w * N[i] * N[j]; } }
		}
	}

	//! the nodal forces of a pressure p on a face of nf = 3, 4, 6 or 8 nodes at the positions x (3 per face node),
	//! f_i = -p int N_i (x_xi x x_eta) dxi deta, a positive pressure pushing into the body (the face oriented outward);
	//! exact for the flat faces of 3 nodes and for all faces of 4, 6 and 8 nodes (FacePoints); with stiffness !=
	//! nullptr also df_i/dx_j, 3nf x 3nf row by row, from d(a x b) = -[b]x da + [a]x db
	inline void FacePressureForces(Index nf, const Real* x, Real p, Real* f, Real* stiffness)
	{
		const Real(*points)[3];
		const Index nPoints = FacePoints(nf, false, points);
		const Index n = 3 * nf;
		for (Index k = 0; k < n; k++) { f[k] = 0.; }
		if (stiffness) { for (Index k = 0; k < n * n; k++) { stiffness[k] = 0.; } }
		for (Index g = 0; g < nPoints; g++)
		{
			Real N[maxFaceNodes], dNxi[maxFaceNodes], dNeta[maxFaceNodes];
			FaceShapeFunctions(nf, points[g][0], points[g][1], N, dNxi, dNeta);
			Vector3D xXi(0.), xEta(0.);
			for (Index j = 0; j < nf; j++)
			{
				for (Index a = 0; a < 3; a++) { xXi[a] += dNxi[j] * x[3 * j + a]; xEta[a] += dNeta[j] * x[3 * j + a]; }
			}
			const Vector3D normal = xXi.CrossProduct(xEta); //|normal| dxi deta = dA
			const Real w = -p * points[g][2];
			for (Index i = 0; i < nf; i++)
			{
				for (Index a = 0; a < 3; a++) { f[3 * i + a] += w * N[i] * normal[a]; }
			}
			if (!stiffness) { continue; }
			Matrix3D skewXi, skewEta; //[v]x w = v x w
			skewXi.SetSkewMatrix(xXi);
			skewEta.SetSkewMatrix(xEta);
			for (Index i = 0; i < nf; i++)
			{
				for (Index j = 0; j < nf; j++)
				{
					const Real cEta = w * N[i] * dNeta[j]; //[x_xi]x dx_j N_j,eta
					const Real cXi = -w * N[i] * dNxi[j]; //-[x_eta]x dx_j N_j,xi
					for (Index a = 0; a < 3; a++)
					{
						for (Index b = 0; b < 3; b++)
						{
							stiffness[(3 * i + a) * n + 3 * j + b] += cEta * skewXi(a, b) + cXi * skewEta(a, b);
						}
					}
				}
			}
		}
	}
}

#endif
