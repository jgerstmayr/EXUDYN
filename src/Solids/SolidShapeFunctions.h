/** ***********************************************************************************************
* @brief        The shape functions of the solid elements, the natural coordinates of their nodes and the shape
*               functions at the integration points; docs/dev/internals/solidElements.md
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
#ifndef SOLIDSHAPEFUNCTIONS__H
#define SOLIDSHAPEFUNCTIONS__H

#include <vector>
#include "Solids/SolidElementTypes.h"
#include "Solids/SolidIntegrationRules.h"

namespace Solids
{
	//! the shape functions N and their derivatives dN/d(xi, eta, zeta) of the tetrahedra at natural coordinates p, for
	//! 4 or 10 nodes; barycentric L1 = xi, L2 = eta, L3 = zeta, L0 = 1 - xi - eta - zeta; TET10 in the order of Abaqus
	//! C3D10: the corners, then the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
	inline void TetrahedronShapeFunctions(Index nNodes, const Vector3D& p, Real* N, Real dN[][3])
	{
		const Real L[4] = { 1. - p[0] - p[1] - p[2], p[0], p[1], p[2] };
		const Real dL[4][3] = { {-1., -1., -1.}, {1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.} };
		if (nNodes == 4)
		{
			for (Index k = 0; k < 4; k++)
			{
				N[k] = L[k];
				for (Index d = 0; d < 3; d++) { dN[k][d] = dL[k][d]; }
			}
			return;
		}
		for (Index k = 0; k < 4; k++)
		{
			N[k] = L[k] * (2. * L[k] - 1.);
			for (Index d = 0; d < 3; d++) { dN[k][d] = (4. * L[k] - 1.) * dL[k][d]; }
		}
		static const Index edges[6][2] = { {0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3} };
		for (Index e = 0; e < 6; e++)
		{
			const Index a = edges[e][0], b = edges[e][1];
			N[4 + e] = 4. * L[a] * L[b];
			for (Index d = 0; d < 3; d++) { dN[4 + e][d] = 4. * (dL[a][d] * L[b] + L[a] * dL[b][d]); }
		}
	}

	//! the trilinear shape functions N_i = (1 + xi_i xi)(1 + eta_i eta)(1 + zeta_i zeta)/8 of HEX8 (Abaqus C3D8) and their
	//! derivatives at natural coordinates p, (xi_i, eta_i, zeta_i) the natural coordinates of node i
	inline void HexahedronShapeFunctions(const Vector3D& p, Real* N, Real dN[][3])
	{
		for (Index i = 0; i < 8; i++)
		{
			const Real* c = hex8Info.nodes[i];
			const Real a = 1. + c[0] * p[0], b = 1. + c[1] * p[1], d = 1. + c[2] * p[2];
			N[i] = 0.125 * a * b * d;
			dN[i][0] = 0.125 * c[0] * b * d;
			dN[i][1] = 0.125 * a * c[1] * d;
			dN[i][2] = 0.125 * a * b * c[2];
		}
	}

	//! the serendipity shape functions of HEX20 (Abaqus C3D20) and their derivatives at natural coordinates p: at a corner
	//! (xi_i, eta_i, zeta_i) N_i = (1 + xi_i xi)(1 + eta_i eta)(1 + zeta_i zeta)(xi_i xi + eta_i eta + zeta_i zeta - 2)/8,
	//! at the mid node of an edge along xi N_i = (1 - xi^2)(1 + eta_i eta)(1 + zeta_i zeta)/4, along eta and zeta alike
	inline void Hexahedron20ShapeFunctions(const Vector3D& p, Real* N, Real dN[][3])
	{
		for (Index i = 0; i < 20; i++)
		{
			const Real* c = hex20Info.nodes[i];
			Real f[3], df[3]; //the factors of the coordinates and their derivatives
			if (i < 8)
			{
				for (Index d = 0; d < 3; d++) { f[d] = 1. + c[d] * p[d]; df[d] = c[d]; }
				const Real s = c[0] * p[0] + c[1] * p[1] + c[2] * p[2] - 2.;
				N[i] = 0.125 * f[0] * f[1] * f[2] * s;
				for (Index d = 0; d < 3; d++) { dN[i][d] = 0.125 * f[(d + 1) % 3] * f[(d + 2) % 3] * df[d] * (s + f[d]); }
				continue;
			}
			for (Index d = 0; d < 3; d++)
			{
				if (c[d] == 0.) { f[d] = 1. - p[d] * p[d]; df[d] = -2. * p[d]; } //the direction of the edge
				else { f[d] = 1. + c[d] * p[d]; df[d] = c[d]; }
			}
			N[i] = 0.25 * f[0] * f[1] * f[2];
			dN[i][0] = 0.25 * df[0] * f[1] * f[2];
			dN[i][1] = 0.25 * f[0] * df[1] * f[2];
			dN[i][2] = 0.25 * f[0] * f[1] * df[2];
		}
	}

	//! the shape functions of the wedges WEDGE6 and WEDGE15 (Abaqus C3D6, C3D15) for nNodes = 6 or 15 and their derivatives
	//! at natural coordinates p, with the triangle L0 = 1 - xi - eta, L1 = xi, L2 = eta and zeta in [-1, 1]: WEDGE6
	//! N = L_k (1 + zeta_k zeta)/2; WEDGE15 at a corner N = L_k (2 L_k - 1)(1 + zeta_k zeta)/2 - L_k (1 - zeta^2)/2, at the
	//! mid node of a triangle edge a-b N = 2 L_a L_b (1 + zeta_k zeta), at the mid node of the edge k-(k+3) N = L_k (1 - zeta^2)
	inline void WedgeShapeFunctions(Index nNodes, const Vector3D& p, Real* N, Real dN[][3])
	{
		const Real L[3] = { 1. - p[0] - p[1], p[0], p[1] };
		const Real dL[3][2] = { {-1., -1.}, {1., 0.}, {0., 1.} };
		const Real z = p[2];
		const Real side[2] = { -1., 1. }; //zeta of the bottom and the top triangle
		if (nNodes == 6)
		{
			for (Index s = 0; s < 2; s++)
			{
				const Real h = 0.5 * (1. + side[s] * z);
				for (Index k = 0; k < 3; k++)
				{
					const Index i = 3 * s + k;
					N[i] = L[k] * h;
					dN[i][0] = dL[k][0] * h;
					dN[i][1] = dL[k][1] * h;
					dN[i][2] = 0.5 * side[s] * L[k];
				}
			}
			return;
		}
		const Real bubble = 1. - z * z; //along zeta
		for (Index s = 0; s < 2; s++)
		{
			const Real h = 1. + side[s] * z;
			for (Index k = 0; k < 3; k++)
			{
				const Index i = 3 * s + k; //the corner
				N[i] = 0.5 * L[k] * ((2. * L[k] - 1.) * h - bubble);
				for (Index d = 0; d < 2; d++) { dN[i][d] = 0.5 * dL[k][d] * ((4. * L[k] - 1.) * h - bubble); }
				dN[i][2] = 0.5 * L[k] * (2. * L[k] - 1.) * side[s] + L[k] * z;
				const Index l = (k + 1) % 3; //the mid node of the triangle edge k-l
				const Index m = 6 + 3 * s + k;
				N[m] = 2. * L[k] * L[l] * h;
				for (Index d = 0; d < 2; d++) { dN[m][d] = 2. * (dL[k][d] * L[l] + L[k] * dL[l][d]) * h; }
				dN[m][2] = 2. * L[k] * L[l] * side[s];
			}
		}
		for (Index k = 0; k < 3; k++) //the mid nodes of the edges along zeta
		{
			const Index m = 12 + k;
			N[m] = L[k] * bubble;
			for (Index d = 0; d < 2; d++) { dN[m][d] = dL[k][d] * bubble; }
			dN[m][2] = -2. * L[k] * z;
		}
	}

	//! the shape functions of PYRAMID5 (Abaqus C3D5) and their derivatives at natural coordinates p = (a, b, c) of the
	//! hexahedron [-1, 1]^3 collapsed to the apex at c = 1: N_i = (1 + a_i a)(1 + b_i b)(1 - c)/8 at the corners of the
	//! base, N_4 = (1 + c)/2 at the apex; linear on the triangles; det J has the factor (1 - c)^2 and is 0 at the apex
	inline void PyramidShapeFunctions(const Vector3D& p, Real* N, Real dN[][3])
	{
		for (Index i = 0; i < 4; i++)
		{
			const Real* c = pyramid5Info.nodes[i];
			const Real a = 1. + c[0] * p[0], b = 1. + c[1] * p[1], d = 1. - p[2];
			N[i] = 0.125 * a * b * d;
			dN[i][0] = 0.125 * c[0] * b * d;
			dN[i][1] = 0.125 * a * c[1] * d;
			dN[i][2] = -0.125 * a * b;
		}
		N[4] = 0.5 * (1. + p[2]);
		dN[4][0] = 0.;
		dN[4][1] = 0.;
		dN[4][2] = 0.5;
	}

	//! true at the apex of PYRAMID5, where the mapping of the collapsed hexahedron is singular, for nNodes = 5 and c = 1
	//! within 1e-12; the strains and stresses there are those of the field of the integration points
	inline bool IsSingularPoint(Index nNodes, const Vector3D& p)
	{
		return nNodes == 5 && p[2] >= 1. - 1e-12;
	}

	//! the shape functions N and their derivatives dN/d(xi, eta, zeta) at natural coordinates p of an element of nNodes
	//! nodes, in the node order of Abaqus; N and dN with at least nNodes rows
	inline void ShapeFunctions(Index nNodes, const Vector3D& p, Real* N, Real dN[][3])
	{
		if (nNodes == 4 || nNodes == 10) { TetrahedronShapeFunctions(nNodes, p, N, dN); return; }
		if (nNodes == 8) { HexahedronShapeFunctions(p, N, dN); return; }
		if (nNodes == 20) { Hexahedron20ShapeFunctions(p, N, dN); return; }
		if (nNodes == 6 || nNodes == 15) { WedgeShapeFunctions(nNodes, p, N, dN); return; }
		if (nNodes == 5) { PyramidShapeFunctions(p, N, dN); return; }
		CHECKandTHROWstring(("solid elements: no shape functions for the element type " + STDstring(ElementInfo(nNodes).name)).c_str(), ExudynNotImplementedError);
	}

	//! the natural coordinates of node i of an element of nNodes nodes, from the table of the type
	inline Vector3D NodeLocalPosition(Index nNodes, Index i)
	{
		const Real* node = ElementInfo(nNodes).nodes[i];
		return Vector3D({ node[0], node[1], node[2] });
	}

	//! the centroid of an element of nNodes nodes with straight edges and parallel opposite faces (a pyramid with a
	//! parallelogram as base), in natural coordinates
	inline Vector3D LocalCentroid(Index nNodes)
	{
		if (nNodes == 4 || nNodes == 10) { return Vector3D({ 0.25, 0.25, 0.25 }); }
		if (nNodes == 6 || nNodes == 15) { return Vector3D({ 1. / 3., 1. / 3., 0. }); }
		if (nNodes == 5) { return Vector3D({ 0., 0., -0.5 }); } //a quarter of the height above the base
		return Vector3D({ 0., 0., 0. });
	}

	//! the depth of natural coordinates p in the element of nNodes nodes: the smallest distance from the faces of the
	//! reference element, in the barycentric coordinates and in the coordinates of [-1, 1] halved, so that it is at most
	//! 1/4 (tetrahedra), 1/3 (wedges) or 1/2 (hexahedra, pyramids); of the pyramid the distances from the triangles
	//! scaled by (1 - c)/2, which vanishes at the apex, where a and b are arbitrary; negative outside, zero on a face
	inline Real LocalDepth(Index nNodes, const Vector3D& p)
	{
		if (nNodes == 4 || nNodes == 10) { return EXUstd::Minimum(EXUstd::Minimum(1. - p[0] - p[1] - p[2], p[0]), EXUstd::Minimum(p[1], p[2])); }
		const Real depthZeta = 0.5 * (1. - std::fabs(p[2]));
		if (nNodes == 6 || nNodes == 15) { return EXUstd::Minimum(EXUstd::Minimum(1. - p[0] - p[1], p[0]), EXUstd::Minimum(p[1], depthZeta)); }
		const Real scale = (nNodes == 5) ? 0.5 * (1. - p[2]) : 1.;
		return EXUstd::Minimum(EXUstd::Minimum(0.5 * scale * (1. - std::fabs(p[0])), 0.5 * scale * (1. - std::fabs(p[1]))), depthZeta);
	}

	//! the shape functions at the integration points of the forces, nPoints x nNodes, computed once per type and allowed
	//! number of points; static tables, whose initialization is thread-safe
	inline const Real* PointShapeFunctions(Index nNodes, Index nPoints)
	{
		typedef std::vector<Real> Table;
		static const std::vector<std::vector<Table>> tables = []()
		{
			std::vector<std::vector<Table>> list(numberOfSolidElementTypes);
			for (Index k = 0; k < numberOfSolidElementTypes; k++)
			{
				const Index nodes = solidElementTypes[k]->numberOfNodes;
				for (Index c = 0; c < solidElementTypes[k]->numberOfPointCounts; c++)
				{
					const Index points = solidElementTypes[k]->pointCounts[c];
					Table table(points * nodes);
					const Rule rule = IntegrationRule(nodes, points);
					Real N[typeMaxNodes], dN[typeMaxNodes][3];
					for (Index g = 0; g < points; g++)
					{
						ShapeFunctions(nodes, rule.points[g], N, dN);
						for (Index i = 0; i < nodes; i++) { table[g * nodes + i] = N[i]; }
					}
					list[k].push_back(table);
				}
			}
			return list;
		}();
		const SolidElementInfo& info = ElementInfo(nNodes); //raises for a number of nodes without a type
		const Index k = TypeIndex(nNodes);
		for (Index c = 0; c < info.numberOfPointCounts; c++) { if (info.pointCounts[c] == nPoints) { return tables[k][c].data(); } }
		CHECKandTHROWstring(("solid elements: " + EXUstd::ToString(nPoints) + " integration points are no rule of the forces of "
			+ STDstring(info.name)).c_str(), ExudynValueError);
		return nullptr;
	}
}

#endif
