/** ***********************************************************************************************
* @brief        The faces of the solid elements: their nodes, shape functions, the face mass matrix and the forces
*               of a pressure with their stiffness (#3559, #3916); docs/dev/internals/solidTetrahedra.md
*
* @author       Gerstmayr Johannes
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

	//! the shape functions of a triangle of 3 or 6 nodes and their derivatives by (xi, eta), the corners at (0,0), (1,0),
	//! (0,1), the mid nodes of the edges 0-1, 1-2, 2-0; the quadrilateral faces raise
	inline void FaceShapeFunctions(Index nf, Real xi, Real eta, Real* N, Real* dNxi, Real* dNeta)
	{
		CHECKandTHROW(nf == 3 || nf == 6, "solid elements: the pressure and the convection on quadrilateral faces are not available yet", ExudynNotImplementedError);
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

	//! the matrix int N_i N_j dA of a face of nf = 3 or 6 nodes at the positions x (3 per face node), nf x nf row by row,
	//! with the 6 points of degree 4, exact for flat faces; for the convection on the faces (#3916)
	inline void FaceMassMatrix(Index nf, const Real* x, Real* matrix)
	{
		for (Index k = 0; k < nf * nf; k++) { matrix[k] = 0.; }
		for (Index g = 0; g < 6; g++)
		{
			Real N[maxFaceNodes], dNxi[maxFaceNodes], dNeta[maxFaceNodes];
			FaceShapeFunctions(nf, facePoints6[g][0], facePoints6[g][1], N, dNxi, dNeta);
			Vector3D xXi(0.), xEta(0.);
			for (Index j = 0; j < nf; j++)
			{
				for (Index a = 0; a < 3; a++) { xXi[a] += dNxi[j] * x[3 * j + a]; xEta[a] += dNeta[j] * x[3 * j + a]; }
			}
			const Real w = facePoints6[g][2] * xXi.CrossProduct(xEta).GetL2Norm();
			for (Index i = 0; i < nf; i++) { for (Index j = 0; j < nf; j++) { matrix[i * nf + j] += w * N[i] * N[j]; } }
		}
	}

	//! the nodal forces of a pressure p on a face of nf = 3 or 6 nodes at the positions x (3 per face node),
	//! f_i = -p int N_i (x_xi x x_eta) dxi deta, a positive pressure pushing into the body (the face oriented outward);
	//! exact for the flat 3-node face (1 point) and the 6-node face (6 points, degree 4); with stiffness != nullptr also
	//! df_i/dx_j, 3nf x 3nf row by row, from d(a x b) = -[b]x da + [a]x db
	inline void FacePressureForces(Index nf, const Real* x, Real p, Real* f, Real* stiffness)
	{
		static const Real points1[1][3] = { {1. / 3., 1. / 3., 0.5} };
		const Index nPoints = (nf == 3) ? 1 : 6;
		const Real(*points)[3] = (nf == 3) ? points1 : facePoints6;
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

	//! subtracts the forces of a pressure p on the local face of an element of nNodes nodes, at the nodal positions x
	//! (3 per node), from lhs (3 per node); with jacobian != nullptr, adds factor times the derivative of -f by x, the
	//! follower stiffness, analytic or, with numerical, by central differences of the face forces (#3559, #3599)
	template<class TMatrix>
	inline void AddFacePressure(Index nNodes, Index face, Real p, const Real* x, Real* lhs, TMatrix* jacobian, Real factor,
		bool numerical = false)
	{
		Index faceNodes[maxFaceNodes];
		Real xFace[maxFaceCoordinates], fFace[maxFaceCoordinates], kFace[maxFaceCoordinates * maxFaceCoordinates];
		const Index nf = FaceNodes(nNodes, face, faceNodes);
		const Index nfc = 3 * nf;
		for (Index i = 0; i < nf; i++) { for (Index a = 0; a < 3; a++) { xFace[3 * i + a] = x[3 * faceNodes[i] + a]; } }
		FacePressureForces(nf, xFace, p, fFace, (jacobian && !numerical) ? kFace : nullptr);
		for (Index i = 0; i < nf; i++) { for (Index a = 0; a < 3; a++) { lhs[3 * faceNodes[i] + a] -= fFace[3 * i + a]; } }
		if (!jacobian) { return; }
		if (numerical) //the derivative of the face forces by the coordinates of the face nodes, a check of the analytic one
		{
			Real fPlus[maxFaceCoordinates], fMinus[maxFaceCoordinates];
			for (Index c = 0; c < nfc; c++)
			{
				const Real xc = xFace[c];
				const Real h = 1e-6 * EXUstd::Maximum(1., fabs(xc));
				xFace[c] = xc + h; FacePressureForces(nf, xFace, p, fPlus, nullptr);
				xFace[c] = xc - h; FacePressureForces(nf, xFace, p, fMinus, nullptr);
				xFace[c] = xc;
				for (Index r = 0; r < nfc; r++) { kFace[r * nfc + c] = (fPlus[r] - fMinus[r]) / (2. * h); }
			}
		}
		for (Index i = 0; i < nf; i++)
		{
			for (Index j = 0; j < nf; j++)
			{
				for (Index a = 0; a < 3; a++)
				{
					for (Index b = 0; b < 3; b++)
					{
						(*jacobian)(3 * faceNodes[i] + a, 3 * faceNodes[j] + b) -= factor * kFace[(3 * i + a) * nfc + 3 * j + b];
					}
				}
			}
		}
	}
}

#endif
