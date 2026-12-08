/** ***********************************************************************************************
* @brief        The shape functions of the solid elements, the natural coordinates of their nodes and the shape
*               functions at the integration points; docs/dev/internals/solidTetrahedra.md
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
#ifndef SOLIDSHAPEFUNCTIONS__H
#define SOLIDSHAPEFUNCTIONS__H

#include <vector>
#include "Solids/SolidElementTypes.h"
#include "Solids/SolidIntegrationRules.h"

namespace Solids
{
	//! the shape functions N and their derivatives dN/d(xi, eta, zeta) at natural coordinates p, for 4 or 10 nodes;
	//! barycentric L1 = xi, L2 = eta, L3 = zeta, L0 = 1 - xi - eta - zeta; TET10 in the order of Abaqus C3D10: the
	//! corners, then the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
	inline void ShapeFunctions(Index nNodes, const Vector3D& p, Real* N, Real dN[][3])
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

	//! the natural coordinates of node i of an element of nNodes nodes, from the table of the type
	inline Vector3D NodeLocalPosition(Index nNodes, Index i)
	{
		const Real* node = ElementInfo(nNodes).nodes[i];
		return Vector3D({ node[0], node[1], node[2] });
	}

	//! the shape functions at the integration points of the forces, nPoints x nNodes, computed once per rule; static
	//! tables, whose initialization is thread-safe
	inline const Real* PointShapeFunctions(Index nNodes, Index nPoints)
	{
		auto Table = [](Index nodes, Index points)
		{
			std::vector<Real> table(points * nodes);
			const Rule rule = IntegrationRule(nodes, points);
			Real N[10], dN[10][3];
			for (Index g = 0; g < points; g++)
			{
				ShapeFunctions(nodes, rule.points[g], N, dN);
				for (Index i = 0; i < nodes; i++) { table[g * nodes + i] = N[i]; }
			}
			return table;
		};
		static const std::vector<Real> tables[2][3] = { { Table(4, 1), Table(4, 4), Table(4, 5) },
														 { Table(10, 1), Table(10, 4), Table(10, 5) } };
		const Index column = (nPoints == 1) ? 0 : ((nPoints == 4) ? 1 : 2);
		return tables[nNodes == 4 ? 0 : 1][column].data();
	}
}

#endif
